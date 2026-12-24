/*
 * RedwoodEdgeBackApp.m -- Lightweight in-app companion for EdgeBack root-to-Home detection.
 *
 * Loaded ONLY into foreground .app UIKit/SwiftUI apps (excluded in SpringBoard, PosterBoard,
 * InCallService, Spotlight, Siri, PassbookUIService) via TweakInject Classes=["UIApplication"].
 * ZERO PrivateFrameworks link dependencies, ZERO timers, ZERO background threads, 0% idle overhead.
 */
#import <CoreFoundation/CoreFoundation.h>
#import <Foundation/Foundation.h>
#import <UIKit/UIKit.h>
#import <dispatch/dispatch.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#import <notify.h>
#import <objc/message.h>
#import <objc/runtime.h>
#include <pthread.h>
#include <stdarg.h>
#import <stdbool.h>
#import <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#import <string.h>
#include <time.h>
#import <unistd.h>

#include "rw_edgeback_ui_math.h"
#import "RedwoodEdgeBackPrefsUI.h"

static const char *const kDisableFlag1 = "/var/jb/.edgeback_disabled";
static const char *const kDisableFlag2 = "/var/jb/.tweaks_disabled";
static const char *const kScrollGuardDisableFlag = "/var/jb/.edgeback_scroll_guard_disabled";
static const char *const kHakiosDisableFlag = "/private/var/hakios/.edgeback_disabled";
static const char *const kHakiosScrollGuardDisableFlag = "/private/var/hakios/.edgeback_scroll_guard_disabled";
static const char *const kDebugFlag = "/private/var/hakios/.edgeback_debug";
static const char *const kDebugLogPath = "/private/var/tmp/rw_edgeback_app.log";
static bool g_debugTrace = false;
static const char *const kCommitNotify = "com.redwood.edgeback/commit";
static const char *const kAppAtRootNotify = "com.redwood.edgeback/app_at_root";
static const char *const kAppHandledNotify = "com.redwood.edgeback/app_handled";
static const char *const kGestureStateNotify = "com.redwood.edgeback/gesture_state";

static uint32_t g_watchActive = 0u;
static uint32_t g_checkGen = 0u;
static uint32_t g_navEventSeq = 0u;
static uint32_t g_vcAppearSeq = 0u;
static uint32_t g_vcDisappearSeq = 0u;
static uint32_t g_customPanSeq = 0u;
static int g_commitToken = -1;
static int g_gestureStateToken = -1;
static bool g_scrollGuardDisabled = false;
static const void *g_synthTouchPtr = NULL;
static uint64_t g_synthTouchExpireNs = 0ULL;
static uint32_t g_lastClaimedGid = 0u;
static uint32_t g_commitRecvSeq = 0u;
static uint32_t g_lastClaimedCommitSeq = 0u;
static uint64_t g_commitRecvNs = 0ULL;
static uint32_t g_synthDroppedTouches = 0u;
static uint32_t g_synthSuppressedGR = 0u;
static bool g_synthStartedAtRoot = false;
static uint32_t g_synthDroppedDelayed = 0u;
static uint32_t g_synthDroppedWinEvents = 0u;

static id (*orig_popVC)(id, SEL, BOOL) = NULL;
static id (*orig_popToVC)(id, SEL, id, BOOL) = NULL;
static id (*orig_popToRoot)(id, SEL, BOOL) = NULL;
static void (*orig_dismissVC)(id, SEL, BOOL, id) = NULL;
static void (*orig_viewWillAppear)(id, SEL, BOOL) = NULL;
static void (*orig_viewDidDisappear)(id, SEL, BOOL) = NULL;
static void (*orig_splitShowCol)(id, SEL, NSInteger) = NULL;
static id (*orig_wkGoBack)(id, SEL) = NULL;
static void (*orig_grSetState)(id, SEL, NSInteger) = NULL;
static void (*orig_appSendEvent)(id, SEL, UIEvent *) = NULL;
static void (*orig_winSendEvent)(id, SEL, UIEvent *) = NULL;
static void (*orig_winSendTouchesForEvent)(id, SEL, UIEvent *) = NULL;
static void (*orig_delayedTouchesBegan)(id, SEL, NSSet<UITouch *> *, UIEvent *) = NULL;
static void (*orig_sendDelayedTouches)(id, SEL, NSSet<UITouch *> *) = NULL;
static BOOL (*orig_svGrShouldBegin)(id, SEL, UIGestureRecognizer *) = NULL;

static pthread_mutex_t g_wkGuardLock = PTHREAD_MUTEX_INITIALIZER;
static ptrdiff_t g_wkPageIvarOff = -1;
static void (*orig_wkFrameOrBoundsWillChange)(id, SEL) = NULL;
static void (*orig_wkFrameOrBoundsMayHaveChanged)(id, SEL) = NULL;
static volatile int g_wkInitGuardInstalled = 0;
static volatile int g_wkInAddImageReg = 0;

struct eb_app_targets;
static UIWindow *eb_active_key_window(void);
static void eb_capture_snapshot(UIWindow *win, struct rw_eb_app_snapshot *snap,
    struct eb_app_targets *targets);

static uint64_t
eb_now_ns(void)
{
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
}

static void eb_app_trace(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void
eb_app_trace(const char *fmt, ...)
{
    if (!g_debugTrace) {
        return;
    }
    char buf[320];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if (n >= (int)sizeof(buf)) {
        n = (int)sizeof(buf) - 1;
    }
    int fd = open(kDebugLogPath, O_WRONLY | O_CREAT | O_APPEND | O_NOCTTY, 0666);
    if (fd >= 0) {
        (void)write(fd, buf, (size_t)n);
        close(fd);
    }
}

static BOOL
eb_is_synth_touch_active(void)
{
    if (g_scrollGuardDisabled || g_synthTouchPtr == NULL) {
        return NO;
    }
    if (eb_now_ns() >= g_synthTouchExpireNs) {
        g_synthTouchPtr = NULL;
        g_synthTouchExpireNs = 0ULL;
        g_synthStartedAtRoot = false;
        return NO;
    }
    return YES;
}

static id
hook_popVC(id self, SEL _cmd, BOOL animated)
{
    __atomic_fetch_add(&g_navEventSeq, 1u, __ATOMIC_RELAXED);
    return orig_popVC ? orig_popVC(self, _cmd, animated) : nil;
}

static id
hook_popToVC(id self, SEL _cmd, id vc, BOOL animated)
{
    __atomic_fetch_add(&g_navEventSeq, 1u, __ATOMIC_RELAXED);
    return orig_popToVC ? orig_popToVC(self, _cmd, vc, animated) : nil;
}

static id
hook_popToRoot(id self, SEL _cmd, BOOL animated)
{
    __atomic_fetch_add(&g_navEventSeq, 1u, __ATOMIC_RELAXED);
    return orig_popToRoot ? orig_popToRoot(self, _cmd, animated) : nil;
}

static void
hook_dismissVC(id self, SEL _cmd, BOOL animated, id completion)
{
    __atomic_fetch_add(&g_navEventSeq, 1u, __ATOMIC_RELAXED);
    if (orig_dismissVC) {
        orig_dismissVC(self, _cmd, animated, completion);
    }
}

static void
hook_viewWillAppear(id self, SEL _cmd, BOOL animated)
{
    __atomic_fetch_add(&g_vcAppearSeq, 1u, __ATOMIC_RELAXED);
    if (orig_viewWillAppear) {
        orig_viewWillAppear(self, _cmd, animated);
    }
}

static void
hook_viewDidDisappear(id self, SEL _cmd, BOOL animated)
{
    __atomic_fetch_add(&g_vcDisappearSeq, 1u, __ATOMIC_RELAXED);
    if (orig_viewDidDisappear) {
        orig_viewDidDisappear(self, _cmd, animated);
    }
}

static void
hook_splitShowCol(id self, SEL _cmd, NSInteger column)
{
    __atomic_fetch_add(&g_navEventSeq, 1u, __ATOMIC_RELAXED);
    if (orig_splitShowCol) {
        orig_splitShowCol(self, _cmd, column);
    }
}

static id
hook_wkGoBack(id self, SEL _cmd)
{
    __atomic_fetch_add(&g_navEventSeq, 1u, __ATOMIC_RELAXED);
    return orig_wkGoBack ? orig_wkGoBack(self, _cmd) : nil;
}

static const void *
eb_wk_page_ptr(id self)
{
    ptrdiff_t off = g_wkPageIvarOff;
    if (self == nil || off < 0) {
        return (const void *)1;
    }
    const void *ptr = NULL;
    const uint8_t *base = (const uint8_t *)(__bridge const void *)self;
    memcpy(&ptr, base + off, sizeof(ptr));
    return ptr;
}

static void
hook_wkFrameOrBoundsWillChange(id self, SEL _cmd)
{
    if (rw_eb_wkwebview_should_skip_geometry_update(g_wkPageIvarOff, eb_wk_page_ptr(self))) {
        return;
    }
    void (*orig_fn)(id, SEL) = __atomic_load_n(&orig_wkFrameOrBoundsWillChange, __ATOMIC_ACQUIRE);
    if (orig_fn != NULL) {
        orig_fn(self, _cmd);
    }
}

static void
hook_wkFrameOrBoundsMayHaveChanged(id self, SEL _cmd)
{
    if (rw_eb_wkwebview_should_skip_geometry_update(g_wkPageIvarOff, eb_wk_page_ptr(self))) {
        return;
    }
    void (*orig_fn)(id, SEL) = __atomic_load_n(&orig_wkFrameOrBoundsMayHaveChanged, __ATOMIC_ACQUIRE);
    if (orig_fn != NULL) {
        orig_fn(self, _cmd);
    }
}

static void
eb_install_wkwebview_init_guard(void)
{
    if (__atomic_load_n(&g_wkInitGuardInstalled, __ATOMIC_ACQUIRE) != 0) {
        return;
    }
    pthread_mutex_lock(&g_wkGuardLock);
    if (__atomic_load_n(&g_wkInitGuardInstalled, __ATOMIC_ACQUIRE) != 0) {
        pthread_mutex_unlock(&g_wkGuardLock);
        return;
    }
    Class wkCls = objc_getClass("WKWebView");
    if (wkCls == Nil) {
        pthread_mutex_unlock(&g_wkGuardLock);
        return;
    }
    Ivar pageIvar = class_getInstanceVariable(wkCls, "_page");
    if (pageIvar == NULL) {
        pthread_mutex_unlock(&g_wkGuardLock);
        return;
    }
    ptrdiff_t off = ivar_getOffset(pageIvar);
    if (off <= 0 || off > 65536) {
        pthread_mutex_unlock(&g_wkGuardLock);
        return;
    }
    g_wkPageIvarOff = off;

    Method mWill = class_getInstanceMethod(wkCls, sel_registerName("_frameOrBoundsWillChange"));
    if (mWill != NULL) {
        IMP prev = method_getImplementation(mWill);
        __atomic_store_n(&orig_wkFrameOrBoundsWillChange, (void (*)(id, SEL))prev, __ATOMIC_RELEASE);
        (void)method_setImplementation(mWill, (IMP)hook_wkFrameOrBoundsWillChange);
    }
    Method mMay = class_getInstanceMethod(wkCls, sel_registerName("_frameOrBoundsMayHaveChanged"));
    if (mMay != NULL) {
        IMP prev = method_getImplementation(mMay);
        __atomic_store_n(&orig_wkFrameOrBoundsMayHaveChanged, (void (*)(id, SEL))prev, __ATOMIC_RELEASE);
        (void)method_setImplementation(mMay, (IMP)hook_wkFrameOrBoundsMayHaveChanged);
        __atomic_store_n(&g_wkInitGuardInstalled, 1, __ATOMIC_RELEASE);
        if (g_debugTrace) {
            eb_app_trace("[edgeback-app] WKWebView _page guard armed (off=0x%lx)\n", (unsigned long)off);
        }
    }
    pthread_mutex_unlock(&g_wkGuardLock);
}

static void
eb_wk_image_added(const struct mach_header *hdr, intptr_t slide)
{
    (void)hdr;
    (void)slide;
    if (__atomic_load_n(&g_wkInAddImageReg, __ATOMIC_ACQUIRE) != 0 ||
        __atomic_load_n(&g_wkInitGuardInstalled, __ATOMIC_ACQUIRE) != 0) {
        return;
    }
    eb_install_wkwebview_init_guard();
}

static void
hook_appSendEvent(id self, SEL _cmd, UIEvent *event)
{
    if (g_scrollGuardDisabled || event == nil || event.type != UIEventTypeTouches) {
        if (orig_appSendEvent != NULL) {
            orig_appSendEvent(self, _cmd, event);
        }
        return;
    }

    uint64_t nowNs = eb_now_ns();
    if (g_synthTouchPtr != NULL && nowNs >= g_synthTouchExpireNs) {
        g_synthTouchPtr = NULL;
        g_synthTouchExpireNs = 0ULL;
        g_synthStartedAtRoot = false;
    }

    if (g_synthTouchPtr == NULL) {
        NSSet<UITouch *> *touches = [event allTouches];
        if (touches != nil) {
            UIWindow *fallbackWin = nil;
            uint64_t gstate = 0ULL;
            uint32_t gst = 0u;
            bool gstateLoaded = false;
            uint32_t nowMs = (uint32_t)(nowNs / 1000000ULL);
            uint32_t cseq = __atomic_load_n(&g_commitRecvSeq, __ATOMIC_RELAXED);
            uint64_t cns = __atomic_load_n(&g_commitRecvNs, __ATOMIC_RELAXED);
            for (UITouch *t in touches) {
                if (t.phase != UITouchPhaseBegan) {
                    continue;
                }
                UIWindow *w = t.window;
                if (w == nil) {
                    if (fallbackWin == nil) {
                        fallbackWin = eb_active_key_window();
                    }
                    w = fallbackWin;
                }
                if (w == nil) {
                    continue;
                }
                CGPoint p = [t locationInView:w];
                if (p.x >= -4.0 && p.x <= 14.0) {
                    if (!gstateLoaded && g_gestureStateToken != -1) {
                        gst = notify_get_state(g_gestureStateToken, &gstate);
                        gstateLoaded = true;
                    }
                    uint32_t gid = 0u;
                    bool claimGs = (gstateLoaded && gst == NOTIFY_STATUS_OK &&
                                    rw_eb_should_claim_synth_touch(gstate, nowMs, g_lastClaimedGid,
                                                                   (double)p.x, &gid));
                    bool claimCommit = (!claimGs &&
                                        rw_eb_should_claim_synth_touch_by_commit(
                                            cseq, g_lastClaimedCommitSeq, nowNs, cns, (double)p.x));
                    if (claimGs || claimCommit) {
                        UIWindow *snapWin = (w != nil && w.rootViewController != nil &&
                                             w.windowLevel < UIWindowLevelAlert)
                            ? w : eb_active_key_window();
                        if (snapWin != nil && snapWin.rootViewController != nil) {
                            struct rw_eb_app_snapshot startSnap;
                            eb_capture_snapshot(snapWin, &startSnap, NULL);
                            g_synthStartedAtRoot = rw_eb_snapshot_is_at_root(&startSnap);
                        } else {
                            g_synthStartedAtRoot = false;
                        }
                        g_synthTouchPtr = (__bridge const void *)t;
                        g_synthTouchExpireNs = nowNs + 260000000ULL;
                        if (claimGs) {
                            g_lastClaimedGid = gid;
                            if (g_debugTrace) {
                                eb_app_trace("[edgeback-app] claim pid=%d src=gs x=%.1f gid=%u st=%u root=%d\n",
                                             getpid(), (double)p.x, gid, gst, g_synthStartedAtRoot ? 1 : 0);
                            }
                        } else {
                            g_lastClaimedCommitSeq = cseq;
                            if (g_debugTrace) {
                                eb_app_trace("[edgeback-app] claim pid=%d src=commit x=%.1f cseq=%u root=%d\n",
                                             getpid(), (double)p.x, cseq, g_synthStartedAtRoot ? 1 : 0);
                            }
                        }
                        break;
                    }
                }
            }
        }
    }

    if (orig_appSendEvent != NULL) {
        orig_appSendEvent(self, _cmd, event);
    }

    if (g_synthTouchPtr != NULL) {
        NSSet<UITouch *> *postTouches = [event allTouches];
        for (UITouch *t in postTouches) {
            if ((__bridge const void *)t == g_synthTouchPtr) {
                UITouchPhase ph = t.phase;
                if (ph == UITouchPhaseEnded || ph == UITouchPhaseCancelled) {
                    g_synthTouchPtr = NULL;
                    g_synthTouchExpireNs = 0ULL;
                    g_synthStartedAtRoot = false;
                }
                break;
            }
        }
    }
}

static void
hook_winSendEvent(id self, SEL _cmd, UIEvent *event)
{
    if (eb_is_synth_touch_active() && g_synthStartedAtRoot &&
        event != nil && event.type == UIEventTypeTouches) {
        NSSet<UITouch *> *allTouches = [event allTouches];
        NSUInteger cnt = allTouches.count;
        BOOL soleIsSynth = (cnt == 1u) &&
            ((__bridge const void *)[allTouches anyObject] == g_synthTouchPtr);
        if (rw_eb_should_drop_window_event(true, true, (size_t)cnt, soleIsSynth)) {
            __atomic_fetch_add(&g_synthDroppedWinEvents, 1u, __ATOMIC_RELAXED);
            return;
        }
    }
    if (orig_winSendEvent != NULL) {
        orig_winSendEvent(self, _cmd, event);
    }
}

static void
hook_winSendTouchesForEvent(id self, SEL _cmd, UIEvent *event)
{
    if (eb_is_synth_touch_active() && event != nil) {
        NSSet<UITouch *> *allTouches = [event allTouches];
        NSUInteger cnt = allTouches.count;
        BOOL soleIsSynth = (cnt == 1u) &&
            ((__bridge const void *)[allTouches anyObject] == g_synthTouchPtr);
        if (rw_eb_should_drop_responder_touches(true, (size_t)cnt, soleIsSynth)) {
            __atomic_fetch_add(&g_synthDroppedTouches, 1u, __ATOMIC_RELAXED);
            return;
        }
    }
    if (orig_winSendTouchesForEvent != NULL) {
        orig_winSendTouchesForEvent(self, _cmd, event);
    }
}

static void
hook_delayedTouchesBegan(id self, SEL _cmd, NSSet<UITouch *> *touches, UIEvent *event)
{
    if (eb_is_synth_touch_active() && touches != nil) {
        NSUInteger cnt = touches.count;
        BOOL soleIsSynth = (cnt == 1u) &&
            ((__bridge const void *)[touches anyObject] == g_synthTouchPtr);
        if (rw_eb_should_drop_responder_touches(true, (size_t)cnt, soleIsSynth)) {
            __atomic_fetch_add(&g_synthDroppedDelayed, 1u, __ATOMIC_RELAXED);
            SEL ctSel = sel_registerName("clearTimer");
            if ([self respondsToSelector:ctSel]) {
                ((void (*)(id, SEL))objc_msgSend)(self, ctSel);
            }
            if ([self isKindOfClass:[UIGestureRecognizer class]]) {
                ((UIGestureRecognizer *)self).state = UIGestureRecognizerStateFailed;
            }
            return;
        }
    }
    if (orig_delayedTouchesBegan != NULL) {
        orig_delayedTouchesBegan(self, _cmd, touches, event);
    }
}

static void
hook_sendDelayedTouches(id self, SEL _cmd, NSSet<UITouch *> *touches)
{
    if (eb_is_synth_touch_active() && touches != nil) {
        NSUInteger cnt = touches.count;
        BOOL soleIsSynth = (cnt == 1u) &&
            ((__bridge const void *)[touches anyObject] == g_synthTouchPtr);
        if (rw_eb_should_drop_responder_touches(true, (size_t)cnt, soleIsSynth)) {
            __atomic_fetch_add(&g_synthDroppedDelayed, 1u, __ATOMIC_RELAXED);
            return;
        }
    }
    if (orig_sendDelayedTouches != NULL) {
        orig_sendDelayedTouches(self, _cmd, touches);
    }
}

static BOOL
hook_svGrShouldBegin(id self, SEL _cmd, UIGestureRecognizer *gr)
{
    if (eb_is_synth_touch_active() && gr != nil) {
        if (g_synthStartedAtRoot) {
            __atomic_fetch_add(&g_synthSuppressedGR, 1u, __ATOMIC_RELAXED);
            return NO;
        }
        if (![gr isKindOfClass:[UIScreenEdgePanGestureRecognizer class]]) {
            BOOL blockGr = [gr isKindOfClass:[UIPanGestureRecognizer class]] ||
                           [gr isKindOfClass:[UISwipeGestureRecognizer class]] ||
                           [gr isKindOfClass:[UITapGestureRecognizer class]] ||
                           [gr isKindOfClass:[UILongPressGestureRecognizer class]];
            if (!blockGr && [self isKindOfClass:[UIScrollView class]]) {
                blockGr = (gr == ((UIScrollView *)self).panGestureRecognizer);
            }
            if (blockGr) {
                __atomic_fetch_add(&g_synthSuppressedGR, 1u, __ATOMIC_RELAXED);
                return NO;
            }
        }
    }
    return orig_svGrShouldBegin ? orig_svGrShouldBegin(self, _cmd, gr) : YES;
}

static void
hook_grSetState(id self, SEL _cmd, NSInteger state)
{
    UIGestureRecognizer *gr = [self isKindOfClass:[UIGestureRecognizer class]]
        ? (UIGestureRecognizer *)self : nil;
    if (gr != nil && eb_is_synth_touch_active()) {
        bool isEdgePan = [gr isKindOfClass:[UIScreenEdgePanGestureRecognizer class]];
        bool isTapOrLP = [gr isKindOfClass:[UITapGestureRecognizer class]] ||
                         [gr isKindOfClass:[UILongPressGestureRecognizer class]];
        UIView *v = gr.view;
        bool onScrollView = (v != nil && [v isKindOfClass:[UIScrollView class]]);
        bool isScrollPan = onScrollView && [gr isKindOfClass:[UIPanGestureRecognizer class]];
        bool isScrollSwipe = onScrollView && [gr isKindOfClass:[UISwipeGestureRecognizer class]];
        int newState = (int)state;
        if (rw_eb_should_suppress_gr_state(g_synthStartedAtRoot, isEdgePan, isTapOrLP,
                                           isScrollPan, isScrollSwipe,
                                           (int)gr.state, (int)state, &newState)) {
            __atomic_fetch_add(&g_synthSuppressedGR, 1u, __ATOMIC_RELAXED);
            state = (NSInteger)newState;
        }
    }
    if (__builtin_expect(__atomic_load_n(&g_watchActive, __ATOMIC_RELAXED) != 0u, 0)) {
        if (gr != nil && state == UIGestureRecognizerStateEnded &&
            [gr isKindOfClass:[UIPanGestureRecognizer class]] &&
            ![gr.view isKindOfClass:[UIScrollView class]]) {
            NSString *cname = NSStringFromClass([gr class]);
            if (cname != nil &&
                ![cname containsString:@"ScrollView"] &&
                ![cname containsString:@"ParallaxTransition"] &&
                ![cname containsString:@"NavigationInteractive"] &&
                ![cname containsString:@"SwipeAction"]) {
                __atomic_fetch_add(&g_customPanSeq, 1u, __ATOMIC_RELAXED);
            }
        }
    }
    if (orig_grSetState) {
        orig_grSetState(self, _cmd, state);
    }
}

static void
eb_install_app_hooks(void)
{
    Class navCls = [UINavigationController class];
    if (navCls != Nil) {
        Method m1 = class_getInstanceMethod(navCls, sel_registerName("popViewControllerAnimated:"));
        if (m1 != NULL) {
            orig_popVC = (id (*)(id, SEL, BOOL))method_setImplementation(m1, (IMP)hook_popVC);
        }
        Method m2 = class_getInstanceMethod(navCls, sel_registerName("popToViewController:animated:"));
        if (m2 != NULL) {
            orig_popToVC = (id (*)(id, SEL, id, BOOL))method_setImplementation(m2, (IMP)hook_popToVC);
        }
        Method m3 = class_getInstanceMethod(navCls, sel_registerName("popToRootViewControllerAnimated:"));
        if (m3 != NULL) {
            orig_popToRoot = (id (*)(id, SEL, BOOL))method_setImplementation(m3, (IMP)hook_popToRoot);
        }
    }
    Class vcCls = [UIViewController class];
    if (vcCls != Nil) {
        Method m4 = class_getInstanceMethod(vcCls, sel_registerName("dismissViewControllerAnimated:completion:"));
        if (m4 != NULL) {
            orig_dismissVC = (void (*)(id, SEL, BOOL, id))method_setImplementation(m4, (IMP)hook_dismissVC);
        }
        Method m5 = class_getInstanceMethod(vcCls, sel_registerName("viewWillAppear:"));
        if (m5 != NULL) {
            orig_viewWillAppear = (void (*)(id, SEL, BOOL))method_setImplementation(m5, (IMP)hook_viewWillAppear);
        }
        Method m6 = class_getInstanceMethod(vcCls, sel_registerName("viewDidDisappear:"));
        if (m6 != NULL) {
            orig_viewDidDisappear = (void (*)(id, SEL, BOOL))method_setImplementation(m6, (IMP)hook_viewDidDisappear);
        }
    }
    Class splitCls = [UISplitViewController class];
    if (splitCls != Nil) {
        Method m7 = class_getInstanceMethod(splitCls, sel_registerName("showColumn:"));
        if (m7 != NULL) {
            orig_splitShowCol = (void (*)(id, SEL, NSInteger))method_setImplementation(m7, (IMP)hook_splitShowCol);
        }
    }
    Class wkCls = objc_getClass("WKWebView");
    if (wkCls != Nil) {
        Method m8 = class_getInstanceMethod(wkCls, sel_registerName("goBack"));
        if (m8 != NULL) {
            orig_wkGoBack = (id (*)(id, SEL))method_setImplementation(m8, (IMP)hook_wkGoBack);
        }
    }
    Class grCls = [UIGestureRecognizer class];
    if (grCls != Nil) {
        Method m9 = class_getInstanceMethod(grCls, sel_registerName("setState:"));
        if (m9 != NULL) {
            orig_grSetState = (void (*)(id, SEL, NSInteger))method_setImplementation(m9, (IMP)hook_grSetState);
        }
    }
    if (!g_scrollGuardDisabled) {
        Class appCls = [UIApplication class];
        if (appCls != Nil) {
            Method m10 = class_getInstanceMethod(appCls, sel_registerName("sendEvent:"));
            if (m10 != NULL) {
                orig_appSendEvent = (void (*)(id, SEL, UIEvent *))method_setImplementation(
                    m10, (IMP)hook_appSendEvent);
            }
        }
        Class winCls = [UIWindow class];
        if (winCls != Nil) {
            Method m15 = class_getInstanceMethod(winCls, sel_registerName("sendEvent:"));
            if (m15 != NULL) {
                orig_winSendEvent = (void (*)(id, SEL, UIEvent *))method_setImplementation(
                    m15, (IMP)hook_winSendEvent);
            }
            Method m12 = class_getInstanceMethod(winCls, sel_registerName("_sendTouchesForEvent:"));
            if (m12 != NULL) {
                orig_winSendTouchesForEvent = (void (*)(id, SEL, UIEvent *))method_setImplementation(
                    m12, (IMP)hook_winSendTouchesForEvent);
            }
        }
        Class delayCls = objc_getClass("UIScrollViewDelayedTouchesBeganGestureRecognizer");
        if (delayCls != Nil) {
            Method m13 = class_getInstanceMethod(delayCls, sel_registerName("touchesBegan:withEvent:"));
            if (m13 != NULL) {
                orig_delayedTouchesBegan = (void (*)(id, SEL, NSSet<UITouch *> *, UIEvent *))method_setImplementation(
                    m13, (IMP)hook_delayedTouchesBegan);
            }
            Method m14 = class_getInstanceMethod(
                delayCls, sel_registerName("sendTouchesShouldBeginForDelayedTouches:"));
            if (m14 != NULL) {
                orig_sendDelayedTouches = (void (*)(id, SEL, NSSet<UITouch *> *))method_setImplementation(
                    m14, (IMP)hook_sendDelayedTouches);
            }
        }
        Class svCls = [UIScrollView class];
        if (svCls != Nil) {
            SEL grBeginSel = sel_registerName("gestureRecognizerShouldBegin:");
            Method m11 = class_getInstanceMethod(svCls, grBeginSel);
            if (m11 != NULL) {
                IMP prevImp = method_getImplementation(m11);
                const char *types = method_getTypeEncoding(m11);
                if (class_addMethod(svCls, grBeginSel, (IMP)hook_svGrShouldBegin,
                                    types ? types : "B@:@")) {
                    orig_svGrShouldBegin = (BOOL (*)(id, SEL, UIGestureRecognizer *))prevImp;
                } else {
                    orig_svGrShouldBegin = (BOOL (*)(id, SEL, UIGestureRecognizer *))method_setImplementation(
                        m11, (IMP)hook_svGrShouldBegin);
                }
            }
        }
    }
    eb_install_wkwebview_init_guard();
}

static uint64_t
eb_fnv1a_nsstring(NSString *s)
{
    if (s == nil || s.length == 0) {
        return 0ULL;
    }
    const char *p = [s UTF8String];
    if (p == NULL) {
        return 0ULL;
    }
    uint64_t h = 14695981039346656037ULL;
    while (*p != '\0') {
        h ^= (uint8_t)(*p++);
        h *= 1099511628211ULL;
    }
    return h;
}

static BOOL
eb_vc_name_is_engine(UIViewController *vc)
{
    if (vc == nil) {
        return NO;
    }
    NSString *name = NSStringFromClass([vc class]);
    if (name == nil || name.length == 0) {
        return NO;
    }
    return [name containsString:@"Flutter"] ||
           [name containsString:@"Unity"] ||
           [name containsString:@"Godot"] ||
           [name containsString:@"SDL"] ||
           [name containsString:@"MTKViewController"] ||
           [name containsString:@"Game"];
}

static BOOL
eb_vc_visible_in_window(UIViewController *vc, UIWindow *win)
{
    if (vc == nil || win == nil) {
        return NO;
    }
    UIView *v = vc.viewIfLoaded;
    if (v == nil || v.hidden || v.alpha <= 0.01 || v.window != win) {
        return NO;
    }
    CGRect r = [v convertRect:v.bounds toView:win];
    return CGRectIntersectsRect(r, win.bounds) && r.size.width >= 20.0 && r.size.height >= 20.0;
}

static UIWindow *
eb_active_key_window(void)
{
    UIApplication *app = [UIApplication sharedApplication];
    if (app == nil) {
        return nil;
    }
    UIWindow *fallback = nil;
    for (UIScene *sc in app.connectedScenes) {
        if (![sc isKindOfClass:[UIWindowScene class]]) {
            continue;
        }
        UIWindowScene *ws = (UIWindowScene *)sc;
        if (ws.activationState != UISceneActivationStateForegroundActive) {
            continue;
        }
        UIWindow *kw = ws.keyWindow;
        if (kw != nil && !kw.hidden && kw.alpha > 0.01 &&
            kw.windowLevel < UIWindowLevelAlert && kw.rootViewController != nil) {
            return kw;
        }
        for (UIWindow *w in ws.windows) {
            if (!w.hidden && w.alpha > 0.01 &&
                w.windowLevel < UIWindowLevelAlert && w.rootViewController != nil) {
                if (w.isKeyWindow) {
                    return w;
                }
                if (fallback == nil || w.windowLevel >= fallback.windowLevel) {
                    fallback = w;
                }
            }
        }
    }
    return fallback;
}

struct eb_app_targets {
    UISearchController *searchController;
    UIViewController *modalPresenter;
    UINavigationController *poppableNav;
    UISplitViewController *splitVC;
    id webView;
    NSString *topVCName;
};

static void
eb_scan_views_bounded(UIWindow *win, struct rw_eb_app_snapshot *snap, struct eb_app_targets *targets)
{
    if (win == nil) {
        return;
    }
    Class wkCls = objc_getClass("WKWebView");
    NSMutableArray<UIView *> *queue = [NSMutableArray arrayWithCapacity:64];
    [queue addObject:win];
    NSUInteger idx = 0;
    NSUInteger visited = 0;

    while (idx < queue.count && visited < 256u) {
        UIView *v = queue[idx++];
        visited++;
        if (v.hidden || v.alpha <= 0.01) {
            continue;
        }
        if ([v isKindOfClass:[UIScrollView class]]) {
            UIScrollView *sv = (UIScrollView *)v;
            if (sv.scrollEnabled && sv.contentSize.width > sv.bounds.size.width + 20.0) {
                snap->hscroll_sum_pt += (double)sv.contentOffset.x;
            }
        }
        if (wkCls != Nil && [v isKindOfClass:wkCls]) {
            BOOL canBack = NO;
            SEL cbSel = sel_registerName("canGoBack");
            if ([v respondsToSelector:cbSel]) {
                canBack = ((BOOL (*)(id, SEL))objc_msgSend)(v, cbSel);
            }
            SEL urlSel = sel_registerName("URL");
            if ([v respondsToSelector:urlSel]) {
                NSURL *u = ((NSURL *(*)(id, SEL))objc_msgSend)(v, urlSel);
                if (u != nil) {
                    snap->web_url_hash ^= eb_fnv1a_nsstring(u.absoluteString);
                }
            }
            if (canBack && targets != NULL && targets->webView == nil) {
                snap->web_can_go_back = 1u;
                targets->webView = v;
            } else if (canBack) {
                snap->web_can_go_back = 1u;
            }
        }
        NSArray<UIView *> *subs = v.subviews;
        for (UIView *sub in subs) {
            if (queue.count >= 256u) {
                break;
            }
            [queue addObject:sub];
        }
    }
}

static void
eb_capture_snapshot(UIWindow *win, struct rw_eb_app_snapshot *snap, struct eb_app_targets *targets)
{
    memset(snap, 0, sizeof(*snap));
    snap->nav_event_seq = __atomic_load_n(&g_navEventSeq, __ATOMIC_RELAXED);
    snap->appear_seq = __atomic_load_n(&g_vcAppearSeq, __ATOMIC_RELAXED);
    snap->disappear_seq = __atomic_load_n(&g_vcDisappearSeq, __ATOMIC_RELAXED);
    snap->custom_pan_seq = __atomic_load_n(&g_customPanSeq, __ATOMIC_RELAXED);

    if (targets != NULL) {
        targets->searchController = nil;
        targets->modalPresenter = nil;
        targets->poppableNav = nil;
        targets->splitVC = nil;
        targets->webView = nil;
        targets->topVCName = nil;
    }

    if (win == nil || win.rootViewController == nil) {
        return;
    }

    @try {
        const void *visited[16];
        int nvisited = 0;
        UIViewController *cur = win.rootViewController;
        for (int depth = 0; depth < 16 && cur != nil; depth++) {
            const void *curPtr = (__bridge const void *)cur;
            BOOL alreadyVisited = NO;
            for (int vi = 0; vi < nvisited; vi++) {
                if (visited[vi] == curPtr) {
                    alreadyVisited = YES;
                    break;
                }
            }
            if (alreadyVisited) {
                break;
            }
            visited[nvisited++] = curPtr;

            if (eb_vc_name_is_engine(cur)) {
                snap->has_engine_vc = 1u;
            }
            if (cur.transitionCoordinator != nil) {
                snap->in_transition = 1u;
            }
            UISearchController *sc = cur.navigationItem.searchController;
            if (sc != nil && sc.isActive) {
                snap->has_active_search = 1u;
                if (targets != NULL) {
                    targets->searchController = sc;
                }
            }
            if (cur.presentedViewController != nil) {
                UIViewController *pres = cur.presentedViewController;
                if (pres.isBeingDismissed) {
                    snap->in_transition = 1u;
                    break;
                }
                snap->has_poppable_nav = 0u;
                snap->split_on_secondary = 0u;
                snap->has_active_search = 0u;
                if (targets != NULL) {
                    targets->poppableNav = nil;
                    targets->splitVC = nil;
                    targets->searchController = nil;
                }
                snap->modal_depth++;
                if ([pres isKindOfClass:[UISearchController class]]) {
                    snap->has_active_search = 1u;
                    if (targets != NULL) {
                        targets->searchController = (UISearchController *)pres;
                    }
                } else {
                    snap->has_modal = 1u;
                    snap->modal_locked = pres.isModalInPresentation ? 1u : 0u;
                    if (targets != NULL) {
                        targets->modalPresenter = cur;
                    }
                }
                cur = pres;
                continue;
            }
            if ([cur isKindOfClass:[UINavigationController class]]) {
                UINavigationController *nav = (UINavigationController *)cur;
                NSUInteger cnt = nav.viewControllers.count;
                snap->nav_depth_sum += (uint32_t)cnt;
                if (cnt > 1u) {
                    snap->has_poppable_nav = 1u;
                    if (targets != NULL) {
                        targets->poppableNav = nav;
                    }
                }
                if (nav.topViewController != nil && nav.topViewController != cur) {
                    cur = nav.topViewController;
                    continue;
                }
                break;
            }
            if ([cur isKindOfClass:[UITabBarController class]]) {
                UITabBarController *tab = (UITabBarController *)cur;
                if (tab.selectedViewController != nil && tab.selectedViewController != cur) {
                    cur = tab.selectedViewController;
                    continue;
                }
                break;
            }
            if ([cur isKindOfClass:[UISplitViewController class]]) {
                UISplitViewController *split = (UISplitViewController *)cur;
                UIViewController *nextVC = nil;
                if (split.isCollapsed &&
                    [split respondsToSelector:@selector(viewControllerForColumn:)]) {
                    SEL colSel = sel_registerName("viewControllerForColumn:");
                    UIViewController *prim = ((id (*)(id, SEL, NSInteger))objc_msgSend)(split, colSel, 0);
                    UIViewController *sec = ((id (*)(id, SEL, NSInteger))objc_msgSend)(split, colSel, 2);
                    BOOL secVis = (sec != nil && sec != prim && eb_vc_visible_in_window(sec, win));
                    BOOL primVis = (prim != nil && eb_vc_visible_in_window(prim, win));
                    if (secVis && !primVis) {
                        snap->split_on_secondary = 1u;
                        if (targets != NULL) {
                            targets->splitVC = split;
                        }
                        nextVC = sec;
                    }
                }
                if (nextVC == nil) {
                    for (UIViewController *child in split.viewControllers) {
                        if (eb_vc_visible_in_window(child, win)) {
                            nextVC = child;
                        }
                    }
                    if (nextVC == nil && split.viewControllers.count > 0) {
                        nextVC = split.viewControllers.lastObject;
                    }
                }
                if (nextVC != nil && nextVC != cur) {
                    cur = nextVC;
                    continue;
                }
                break;
            }
            NSArray<UIViewController *> *children = cur.childViewControllers;
            UIViewController *bestChild = nil;
            UIViewController *fallbackChild = nil;
            for (NSInteger ci = (NSInteger)children.count - 1; ci >= 0; ci--) {
                UIViewController *child = children[(NSUInteger)ci];
                if (child == nil || child == cur) {
                    continue;
                }
                const void *cptr = (__bridge const void *)child;
                BOOL childSeen = NO;
                for (int vi = 0; vi < nvisited; vi++) {
                    if (visited[vi] == cptr) {
                        childSeen = YES;
                        break;
                    }
                }
                if (childSeen || !eb_vc_visible_in_window(child, win)) {
                    continue;
                }
                UIView *cv = child.viewIfLoaded;
                if (cv != nil && cv.bounds.size.width >= 120.0 && cv.bounds.size.height >= 120.0) {
                    bestChild = child;
                    break;
                }
                if (fallbackChild == nil) {
                    fallbackChild = child;
                }
            }
            UIViewController *nextChild = bestChild ?: fallbackChild;
            if (nextChild != nil) {
                cur = nextChild;
                continue;
            }
            break;
        }
        snap->top_vc_id = (uintptr_t)(__bridge void *)cur;
        if (targets != NULL && g_debugTrace) {
            targets->topVCName = (cur != nil) ? NSStringFromClass([cur class]) : nil;
        }
        eb_scan_views_bounded(win, snap, targets);
    } @catch (NSException *ex) {
        (void)ex;
    }
}

static void
eb_handle_commit_on_main(void)
{
    __atomic_store_n(&g_commitRecvNs, eb_now_ns(), __ATOMIC_RELAXED);
    __atomic_fetch_add(&g_commitRecvSeq, 1u, __ATOMIC_RELAXED);
    UIApplication *app = [UIApplication sharedApplication];
    if (app == nil || app.applicationState != UIApplicationStateActive) {
        return;
    }
    UIWindow *win = eb_active_key_window();
    if (win == nil) {
        return;
    }

    __block struct rw_eb_app_snapshot before;
    eb_capture_snapshot(win, &before, NULL);
    __block uint32_t dropBefore = __atomic_load_n(&g_synthDroppedTouches, __ATOMIC_RELAXED);
    __block uint32_t grBefore = __atomic_load_n(&g_synthSuppressedGR, __ATOMIC_RELAXED);
    __block uint32_t delBefore = __atomic_load_n(&g_synthDroppedDelayed, __ATOMIC_RELAXED);
    __block uint32_t winBefore = __atomic_load_n(&g_synthDroppedWinEvents, __ATOMIC_RELAXED);

    __atomic_store_n(&g_watchActive, 1u, __ATOMIC_RELAXED);
    uint32_t gen = __atomic_add_fetch(&g_checkGen, 1u, __ATOMIC_RELAXED);

    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(115 * NSEC_PER_MSEC)),
                   dispatch_get_main_queue(), ^{
        if (__atomic_load_n(&g_checkGen, __ATOMIC_RELAXED) != gen) {
            return;
        }
        __atomic_store_n(&g_watchActive, 0u, __ATOMIC_RELAXED);

        UIApplication *curApp = [UIApplication sharedApplication];
        if (curApp == nil || curApp.applicationState != UIApplicationStateActive) {
            return;
        }
        UIWindow *curWin = eb_active_key_window();
        if (curWin == nil) {
            return;
        }

        struct rw_eb_app_snapshot after;
        struct eb_app_targets targets;
        eb_capture_snapshot(curWin, &after, &targets);

        enum rw_eb_app_back_action act = rw_eb_decide_root_action(&before, &after);
        if (g_debugTrace) {
            NSString *topCls = targets.topVCName;
            uint32_t dropDelta = __atomic_load_n(&g_synthDroppedTouches, __ATOMIC_RELAXED) - dropBefore;
            uint32_t grDelta = __atomic_load_n(&g_synthSuppressedGR, __ATOMIC_RELAXED) - grBefore;
            uint32_t delDelta = __atomic_load_n(&g_synthDroppedDelayed, __ATOMIC_RELAXED) - delBefore;
            uint32_t winDelta = __atomic_load_n(&g_synthDroppedWinEvents, __ATOMIC_RELAXED) - winBefore;
            eb_app_trace("[edgeback-app] commit pid=%d act=%d topVC=%s nav=%u->%u modal=%u->%u popNav=%u modal=%u(lk=%u) web=%u eng=%u trans=%u winDrop=%u drop=%u delDrop=%u grSupp=%u pan=%u->%u\n",
                         getpid(), (int)act, topCls ? [topCls UTF8String] : "?",
                         before.nav_depth_sum, after.nav_depth_sum,
                         before.modal_depth, after.modal_depth,
                         after.has_poppable_nav, after.has_modal, after.modal_locked,
                         after.web_can_go_back, after.has_engine_vc, after.in_transition,
                         winDelta, dropDelta, delDelta, grDelta,
                         before.custom_pan_seq, after.custom_pan_seq);
        }
        @try {
            switch (act) {
                case RW_EB_APP_ACT_HANDLED:
                case RW_EB_APP_ACT_SKIP_ENGINE:
                    notify_post(kAppHandledNotify);
                    break;
                case RW_EB_APP_ACT_DEACTIVATE_SEARCH:
                    if (targets.searchController != nil) {
                        [targets.searchController setActive:NO];
                    }
                    notify_post(kAppHandledNotify);
                    break;
                case RW_EB_APP_ACT_DISMISS_MODAL:
                    if (targets.modalPresenter != nil) {
                        [targets.modalPresenter dismissViewControllerAnimated:YES completion:nil];
                    }
                    notify_post(kAppHandledNotify);
                    break;
                case RW_EB_APP_ACT_POP_NAV:
                    if (targets.poppableNav != nil) {
                        [targets.poppableNav popViewControllerAnimated:YES];
                    }
                    notify_post(kAppHandledNotify);
                    break;
                case RW_EB_APP_ACT_POP_SPLIT_PRIMARY:
                    if (targets.splitVC != nil &&
                        [targets.splitVC respondsToSelector:@selector(showColumn:)]) {
                        [targets.splitVC showColumn:0];
                    }
                    notify_post(kAppHandledNotify);
                    break;
                case RW_EB_APP_ACT_WEB_GOBACK:
                    if (targets.webView != nil) {
                        SEL gbSel = sel_registerName("goBack");
                        if ([targets.webView respondsToSelector:gbSel]) {
                            ((id (*)(id, SEL))objc_msgSend)(targets.webView, gbSel);
                        }
                    }
                    notify_post(kAppHandledNotify);
                    break;
                case RW_EB_APP_ACT_GO_HOME:
                    notify_post(kAppAtRootNotify);
                    break;
            }
        } @catch (NSException *ex) {
            (void)ex;
            notify_post(kAppHandledNotify);
        }
    });
}

static BOOL
eb_should_skip_bundle(NSString *bid)
{
    if (bid == nil || bid.length == 0) {
        return YES;
    }
    return [bid isEqualToString:@"com.apple.springboard"] ||
           [bid isEqualToString:@"com.apple.PosterBoard"] ||
           [bid isEqualToString:@"com.apple.InCallService"] ||
           [bid isEqualToString:@"com.apple.Spotlight"] ||
           [bid isEqualToString:@"com.apple.Siri"] ||
           [bid isEqualToString:@"com.apple.PassbookUIService"];
}

__attribute__((constructor))
static void
rw_edgeback_app_entry(void)
{
    @autoreleasepool {
        NSBundle *mainBundle = [NSBundle mainBundle];
        NSString *bpath = [mainBundle bundlePath];
        if (bpath == nil || ![bpath hasSuffix:@".app"]) {
            return;
        }
        BOOL isContainerApp =
            [bpath hasPrefix:@"/var/containers/Bundle/Application/"] ||
            [bpath hasPrefix:@"/private/var/containers/Bundle/Application/"];
        if (access(kHakiosDisableFlag, F_OK) == 0 ||
            (!isContainerApp &&
             (access(kDisableFlag1, F_OK) == 0 || access(kDisableFlag2, F_OK) == 0))) {
            return;
        }
        g_scrollGuardDisabled =
            (access(kHakiosScrollGuardDisableFlag, F_OK) == 0) ||
            (!isContainerApp && access(kScrollGuardDisableFlag, F_OK) == 0);
        g_debugTrace = (access(kDebugFlag, F_OK) == 0);
        NSString *bid = [mainBundle bundleIdentifier];
        if (eb_should_skip_bundle(bid)) {
            return;
        }
        eb_install_wkwebview_init_guard();
        if (__atomic_load_n(&g_wkInitGuardInstalled, __ATOMIC_ACQUIRE) == 0) {
            __atomic_store_n(&g_wkInAddImageReg, 1, __ATOMIC_RELEASE);
            _dyld_register_func_for_add_image(eb_wk_image_added);
            __atomic_store_n(&g_wkInAddImageReg, 0, __ATOMIC_RELEASE);
        }
        if (g_debugTrace) {
            eb_app_trace("[edgeback-app] loaded pid=%d bid=%s container=%d\n",
                         getpid(), bid ? [bid UTF8String] : "?", isContainerApp ? 1 : 0);
        }
        dispatch_async(dispatch_get_main_queue(), ^{
            eb_install_app_hooks();
            if (!g_scrollGuardDisabled) {
                notify_register_check(kGestureStateNotify, &g_gestureStateToken);
            }
            if ([bid isEqualToString:@"com.apple.Preferences"]) {
                rw_edgeback_install_preferences_ui();
            }
            notify_register_dispatch(kCommitNotify, &g_commitToken,
                                     dispatch_get_main_queue(), ^(int token) {
                (void)token;
                eb_handle_commit_on_main();
            });
        });
    }
}
