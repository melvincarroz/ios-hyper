/*
 * RedwoodEdgeBack.m -- SpringBoard global edge-back UI & context engine.
 *
 * Architecture:
 *   - Loaded ONLY in SpringBoard (com.apple.springboard) via TweakInject/ElleKit.
 *   - ZERO PrivateFrameworks static link dependencies (otool -L clean).
 *   - ZERO NSTimer / dispatch_source_set_timer / idle CADisplayLink (0% idle CPU/GPU).
 *   - Opens /dev/redwood-edgeback, pushes config + live SpringBoard context (orientation,
 *     screen blank, lockscreen, Control Center/CoverSheet, Home screen, blacklist, keyboard),
 *     and renders 120Hz spring-driven iOS 26 Liquid Glass curved notch (default), HyperOS
 *     classic dark notch, or AOSP Material You pill.
 */
#import <CoreFoundation/CoreFoundation.h>
#import <CoreGraphics/CoreGraphics.h>
#import <Foundation/Foundation.h>
#import <QuartzCore/QuartzCore.h>
#import <UIKit/UIKit.h>
#import <dispatch/dispatch.h>
#import <errno.h>
#import <fcntl.h>
#include <mach/mach_time.h>
#import <notify.h>
#import <objc/message.h>
#import <objc/runtime.h>
#import <pthread.h>
#import <stdarg.h>
#import <stdbool.h>
#import <stdint.h>
#import <stdio.h>
#import <stdlib.h>
#import <string.h>
#import <sys/ioctl.h>
#import <sys/stat.h>
#include <time.h>
#import <unistd.h>

#include "board/redwood_edgeback.h"
#include "board/input.h"
#include "rw_edgeback_ui_math.h"

static NSString *const kPrefsDomain = @"com.redwood.edgeback";
static NSString *const kPrefsPath = @"/var/mobile/Library/Preferences/com.redwood.edgeback.plist";
static const char *const kBlacklistPath = "/private/var/hakios/edgeback_blacklist.txt";
static const char *const kLogPath = "/private/var/tmp/rw_edgeback.log";
static const char *const kDisableFlag1 = "/var/jb/.edgeback_disabled";
static const char *const kDisableFlag2 = "/var/jb/.tweaks_disabled";
static const char *const kDebugFlag = "/private/var/hakios/.edgeback_debug";
static bool g_eb_debug = false;
static const char *const kReloadNotify = "com.redwood.edgeback/reload";
static const char *const kBlankNotify = "com.apple.springboard.hasBlankedScreen";
static const char *const kLockNotify = "com.apple.springboard.lockstate";
static const char *const kCommitNotify = "com.redwood.edgeback/commit";
static const char *const kAppAtRootNotify = "com.redwood.edgeback/app_at_root";
static const char *const kAppHandledNotify = "com.redwood.edgeback/app_handled";
static const char *const kTestArmNotify = "com.redwood.edgeback/test_arm";
static const char *const kTestCommitNotify = "com.redwood.edgeback/test_commit";
static const char *const kTestBackNotify = "com.redwood.edgeback/test_back";
static const char *const kGestureStateNotify = "com.redwood.edgeback/gesture_state";

static uint64_t
eb_now_ns(void)
{
    return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
}

static uint32_t
eb_now_ms32(void)
{
    return (uint32_t)(eb_now_ns() / 1000000ULL);
}

static void
eb_log(const char *fmt, ...)
{
    if (!g_eb_debug) {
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
    int fd = open("/dev/console", O_WRONLY | O_NOCTTY);
    if (fd >= 0) {
        (void)write(fd, buf, (size_t)n);
        close(fd);
    }
    struct stat st;
    int lflags = O_WRONLY | O_CREAT | O_NOCTTY |
        ((stat(kLogPath, &st) == 0 && st.st_size > 65536) ? O_TRUNC : O_APPEND);
    int lfd = open(kLogPath, lflags, 0644);
    if (lfd >= 0) {
        (void)write(lfd, buf, (size_t)n);
        close(lfd);
    }
}

@interface RWEdgeBackOverlayWindow : UIWindow
@end

@implementation RWEdgeBackOverlayWindow

+ (BOOL)_isSecure
{
    return YES;
}

- (BOOL)_shouldCreateContextAsSecure
{
    return YES;
}

- (BOOL)_ignoresHitTest
{
    return YES;
}

- (BOOL)canBecomeKeyWindow
{
    return NO;
}

- (UIView *)hitTest:(CGPoint)point withEvent:(UIEvent *)event
{
    (void)point;
    (void)event;
    return nil;
}

@end

@interface RWEdgeBackRootVC : UIViewController
@end

@implementation RWEdgeBackRootVC

- (BOOL)_canShowWhileLocked
{
    return YES;
}

- (BOOL)shouldAutorotate
{
    return NO;
}

@end

@interface RWEdgeBackManager : NSObject
@property (nonatomic, assign) int devFd;
@property (nonatomic, assign) BOOL readerStarted;
@property (nonatomic, assign) NSInteger attachRetries;

@property (nonatomic, strong) RWEdgeBackOverlayWindow *window;
@property (nonatomic, strong) UIView *canvasView;
@property (nonatomic, strong) CAShapeLayer *bgLayer;
@property (nonatomic, strong) CAShapeLayer *arrowLayer;
@property (nonatomic, strong) UIView *glassShadowView;
@property (nonatomic, strong) UIVisualEffectView *glassView;
@property (nonatomic, strong) UIView *glassMaskView;
@property (nonatomic, strong) CAShapeLayer *glassMaskShapeLayer;
@property (nonatomic, strong) CAGradientLayer *glassSheenLayer;
@property (nonatomic, strong) CAShapeLayer *glassRimShapeLayer;
@property (nonatomic, strong) CAShapeLayer *glassArrowLayer;
@property (nonatomic, strong) UIVisualEffectView *toastGlassView;
@property (nonatomic, strong) UILabel *toastLabel;
@property (nonatomic, strong) CADisplayLink *displayLink;
@property (nonatomic, assign) CFTimeInterval lastTickTs;
@property (nonatomic, assign) NSUInteger toastToken;

/* Preferences */
@property (nonatomic, assign) BOOL prefEnabled;
@property (nonatomic, assign) NSInteger prefEdgeMode;        /* 0=both, 1=right, 2=left */
@property (nonatomic, assign) NSInteger prefVisualStyle;     /* 0=HyperOS dark notch, 1=AOSP pill, 2=Liquid Glass notch */
@property (nonatomic, assign) NSInteger prefSensitivity;     /* 0=narrow, 1=std, 2=wide */
@property (nonatomic, assign) NSInteger prefDragDistance;    /* 0=short, 1=std, 2=long */
@property (nonatomic, assign) NSInteger prefHapticStrength;  /* 0=off, 1=light, 2=med, 3=crisp */
@property (nonatomic, assign) NSInteger prefLandscapeMode;   /* 0=off, 1=double, 2=immediate */
@property (nonatomic, assign) BOOL prefDisableOnHome;
@property (nonatomic, assign) BOOL prefAvoidKeyboard;
@property (nonatomic, assign) BOOL prefBackToHomeAtRoot;
@property (nonatomic, assign) NSInteger prefBottomExclusion; /* 0=std(120), 1=tall(180) */

/* Runtime context */
@property (nonatomic, assign) BOOL ctxScreenOff;
@property (nonatomic, assign) BOOL ctxLocked;
@property (nonatomic, assign) BOOL ctxKeyboardUp;
@property (nonatomic, assign) BOOL ctxControlCenterOpen;
@property (nonatomic, assign) uint32_t lastPushedOrient;
@property (nonatomic, assign) uint32_t lastPushedFlags;

@property (nonatomic, assign) int reloadToken;
@property (nonatomic, assign) int blankToken;
@property (nonatomic, assign) int lockToken;
@property (nonatomic, assign) int commitToken;
@property (nonatomic, assign) int appAtRootToken;
@property (nonatomic, assign) int appHandledToken;
@property (nonatomic, assign) int testArmToken;
@property (nonatomic, assign) int testCommitToken;
@property (nonatomic, assign) int testBackToken;
@property (nonatomic, assign) int gestureStateToken;
@property (nonatomic, assign) uint32_t activeGestureId;
@property (nonatomic, assign) uint64_t commitSeq;
@property (nonatomic, assign) uint64_t pendingCommitSeq;
@property (nonatomic, assign) uint64_t consumedCommitSeq;
@property (nonatomic, assign) uint64_t pendingCommitNs;
@property (nonatomic, copy) NSString *pendingCommitBid;

/* Active visual state & springs */
@property (nonatomic, assign) BOOL gestureActive;
@property (nonatomic, assign) BOOL gestureSideRight;
@property (nonatomic, assign) BOOL gestureArmed;
@property (nonatomic, assign) uint32_t gestureOrient;
@property (nonatomic, assign) double armThresholdPt;

+ (instancetype)sharedManager;
- (void)start;
- (void)syncContextNow;
- (void)scheduleContextSync;
- (void)handleUIEventBatch:(NSData *)data;
- (void)cancelVisualImmediately;
@end

static time_t g_blacklist_mtime_sec = 0;
static long g_blacklist_mtime_nsec = 0;
static off_t g_blacklist_size = -1;
static char g_blacklist_buf[16384];
static BOOL g_blacklist_loaded = NO;

static void
eb_reload_blacklist_if_needed(void)
{
    struct stat st;
    if (stat(kBlacklistPath, &st) != 0) {
        if (g_blacklist_loaded) {
            g_blacklist_buf[0] = '\0';
            g_blacklist_mtime_sec = 0;
            g_blacklist_mtime_nsec = 0;
            g_blacklist_size = -1;
            g_blacklist_loaded = NO;
        }
        return;
    }
    if (g_blacklist_loaded &&
        st.st_mtimespec.tv_sec == g_blacklist_mtime_sec &&
        st.st_mtimespec.tv_nsec == g_blacklist_mtime_nsec &&
        st.st_size == g_blacklist_size) {
        return;
    }
    int fd = open(kBlacklistPath, O_RDONLY);
    if (fd < 0) {
        return;
    }
    ssize_t n = read(fd, g_blacklist_buf, sizeof(g_blacklist_buf) - 1);
    close(fd);
    if (n < 0) {
        n = 0;
    }
    g_blacklist_buf[n] = '\0';
    g_blacklist_mtime_sec = st.st_mtimespec.tv_sec;
    g_blacklist_mtime_nsec = st.st_mtimespec.tv_nsec;
    g_blacklist_size = st.st_size;
    g_blacklist_loaded = YES;
}

static BOOL
eb_objc_bool_query(id obj, SEL sel)
{
    if (obj == nil || ![obj respondsToSelector:sel]) {
        return NO;
    }
    return ((BOOL (*)(id, SEL))objc_msgSend)(obj, sel) ? YES : NO;
}

static id
eb_objc_shared_instance(const char *clsName)
{
    Class cls = objc_getClass(clsName);
    if (cls == Nil) {
        return nil;
    }
    SEL s1 = sel_registerName("sharedInstanceIfExists");
    if ([cls respondsToSelector:s1]) {
        return ((id (*)(Class, SEL))objc_msgSend)(cls, s1);
    }
    SEL s2 = sel_registerName("sharedInstance");
    if ([cls respondsToSelector:s2]) {
        return ((id (*)(Class, SEL))objc_msgSend)(cls, s2);
    }
    return nil;
}

static BOOL g_hook_front_display = NO;
static BOOL g_hook_orient = NO;
static BOOL g_hook_cc_vol_pres = NO;
static BOOL g_hook_cc_vol_dism = NO;

static void (*orig_frontDisplayDidChange)(id, SEL, id) = NULL;
static void (*orig_noteOrientChanged)(id, SEL, long, double, id) = NULL;
static void (*orig_volCCWillPresent)(id, SEL, id, id) = NULL;
static void (*orig_volCCDidDismiss)(id, SEL, id, id) = NULL;

static void
hook_frontDisplayDidChange(id self, SEL _cmd, id display)
{
    if (orig_frontDisplayDidChange != NULL) {
        orig_frontDisplayDidChange(self, _cmd, display);
    }
    dispatch_async(dispatch_get_main_queue(), ^{
        RWEdgeBackManager *m = [RWEdgeBackManager sharedManager];
        m.ctxKeyboardUp = NO;
        m.ctxControlCenterOpen = NO;
        [m syncContextNow];
    });
}

static void
hook_noteOrientChanged(id self, SEL _cmd, long orient, double duration, id msg)
{
    if (orig_noteOrientChanged != NULL) {
        orig_noteOrientChanged(self, _cmd, orient, duration, msg);
    }
    [[RWEdgeBackManager sharedManager] scheduleContextSync];
}

static void
hook_volCCWillPresent(id self, SEL _cmd, id cc, id scene)
{
    if (orig_volCCWillPresent != NULL) {
        orig_volCCWillPresent(self, _cmd, cc, scene);
    }
    if (!g_hook_cc_vol_pres || !g_hook_cc_vol_dism) {
        return;
    }
    dispatch_async(dispatch_get_main_queue(), ^{
        RWEdgeBackManager *m = [RWEdgeBackManager sharedManager];
        m.ctxControlCenterOpen = YES;
        [m syncContextNow];
    });
}

static void
hook_volCCDidDismiss(id self, SEL _cmd, id cc, id scene)
{
    if (orig_volCCDidDismiss != NULL) {
        orig_volCCDidDismiss(self, _cmd, cc, scene);
    }
    if (!g_hook_cc_vol_pres || !g_hook_cc_vol_dism) {
        return;
    }
    dispatch_async(dispatch_get_main_queue(), ^{
        RWEdgeBackManager *m = [RWEdgeBackManager sharedManager];
        m.ctxControlCenterOpen = NO;
        [m syncContextNow];
    });
}

static void
eb_install_defensive_sb_hooks(void)
{
    Class sbCls = objc_getClass("SpringBoard");
    if (sbCls != Nil) {
        Method m = class_getInstanceMethod(sbCls, sel_registerName("frontDisplayDidChange:"));
        if (m != NULL) {
            orig_frontDisplayDidChange = (void (*)(id, SEL, id))method_setImplementation(
                m, (IMP)hook_frontDisplayDidChange);
            g_hook_front_display = YES;
        }
        Method mOri = class_getInstanceMethod(
            sbCls, sel_registerName("noteInterfaceOrientationChanged:duration:logMessage:"));
        if (mOri != NULL) {
            orig_noteOrientChanged = (void (*)(id, SEL, long, double, id))method_setImplementation(
                mOri, (IMP)hook_noteOrientChanged);
            g_hook_orient = YES;
        }
    }
    Class volCls = objc_getClass("SBVolumeControl");
    if (volCls != Nil) {
        Method mPres = class_getInstanceMethod(
            volCls, sel_registerName("controlCenter:willPresentOnWindowScene:"));
        if (mPres != NULL) {
            orig_volCCWillPresent = (void (*)(id, SEL, id, id))method_setImplementation(
                mPres, (IMP)hook_volCCWillPresent);
            g_hook_cc_vol_pres = YES;
        }
        Method mDism = class_getInstanceMethod(
            volCls, sel_registerName("controlCenter:didDismissOnWindowScene:"));
        if (mDism != NULL) {
            orig_volCCDidDismiss = (void (*)(id, SEL, id, id))method_setImplementation(
                mDism, (IMP)hook_volCCDidDismiss);
            g_hook_cc_vol_dism = YES;
        }
    }
    eb_log("[edgeback] hooks: frontDisplay=%d orient=%d volCC=%d/%d\n",
           g_hook_front_display ? 1 : 0, g_hook_orient ? 1 : 0,
           g_hook_cc_vol_pres ? 1 : 0, g_hook_cc_vol_dism ? 1 : 0);
}

static void *
eb_reader_thread_main(void *arg)
{
    RWEdgeBackManager *mgr = (__bridge RWEdgeBackManager *)arg;
    pthread_setname_np("rw-edgeback-ui");
    int initialFd = mgr.devFd;

    struct rw_edgeback_ui_event batch[16];
    for (;;) {
        int fd = mgr.devFd;
        if (fd < 0) {
            break;
        }
        ssize_t n = read(fd, batch, sizeof(batch));
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EWOULDBLOCK || errno == EAGAIN) {
                usleep(10000);
                continue;
            }
            eb_log("[edgeback] reader stopped errno=%d\n", errno);
            break;
        }
        if (n == 0) {
            break;
        }
        size_t count = (size_t)n / sizeof(struct rw_edgeback_ui_event);
        if (count == 0) {
            continue;
        }
        NSData *payload = [NSData dataWithBytes:batch length:count * sizeof(struct rw_edgeback_ui_event)];
        dispatch_async(dispatch_get_main_queue(), ^{
            [mgr handleUIEventBatch:payload];
        });
    }
    dispatch_async(dispatch_get_main_queue(), ^{
        if (mgr.devFd == initialFd && mgr.devFd >= 0) {
            close(mgr.devFd);
            mgr.devFd = -1;
        }
        mgr.readerStarted = NO;
        [mgr cancelVisualImmediately];
    });
    return NULL;
}

@implementation RWEdgeBackManager {
    struct rw_eb_spring _depthSpring;
    struct rw_eb_spring _ySpring;
    struct rw_eb_spring _armSpring;
    uint32_t _gestureSeq;
}

+ (instancetype)sharedManager
{
    static RWEdgeBackManager *shared = nil;
    static dispatch_once_t onceToken;
    dispatch_once(&onceToken, ^{
        shared = [[RWEdgeBackManager alloc] init];
    });
    return shared;
}

- (instancetype)init
{
    self = [super init];
    if (self) {
        _devFd = -1;
        _prefEnabled = YES;
        _prefEdgeMode = 1;
        _prefVisualStyle = 2;
        _prefSensitivity = 1;
        _prefDragDistance = 1;
        _prefHapticStrength = 2;
        _prefLandscapeMode = 1;
        _prefDisableOnHome = YES;
        _prefAvoidKeyboard = YES;
        _prefBackToHomeAtRoot = YES;
        _prefBottomExclusion = 0;
        _reloadToken = -1;
        _blankToken = -1;
        _lockToken = -1;
        _commitToken = -1;
        _appAtRootToken = -1;
        _appHandledToken = -1;
        _testArmToken = -1;
        _testCommitToken = -1;
        _testBackToken = -1;
        _gestureStateToken = -1;
        _activeGestureId = 0u;
        _gestureOrient = RW_EB_ORIENT_PORTRAIT;
        _lastPushedOrient = RW_EB_ORIENT_PORTRAIT;
        _armThresholdPt = 28.0;
        rw_eb_spring_init(&_depthSpring, 0.0, 520.0, 34.0);
        rw_eb_spring_init(&_ySpring, 448.0, 620.0, 42.0);
        rw_eb_spring_init(&_armSpring, 0.0, 560.0, 28.0);
    }
    return self;
}

static id
eb_pref_value(NSString *key, NSDictionary *fileFallback)
{
    id v = CFBridgingRelease(CFPreferencesCopyAppValue((__bridge CFStringRef)key,
                                                       (__bridge CFStringRef)kPrefsDomain));
    if (v != nil) {
        return v;
    }
    if ([fileFallback isKindOfClass:[NSDictionary class]]) {
        return fileFallback[key];
    }
    return nil;
}

- (void)loadPreferences
{
    BOOL enabled = YES;
    NSInteger edgeMode = 1;
    NSInteger visualStyle = 2;
    NSInteger sensitivity = 1;
    NSInteger dragDist = 1;
    NSInteger haptic = 2;
    NSInteger landscape = 1;
    BOOL disableHome = YES;
    BOOL avoidKb = YES;
    BOOL backToHome = YES;
    NSInteger botExcl = 0;

    CFPreferencesAppSynchronize((__bridge CFStringRef)kPrefsDomain);
    NSDictionary *dict = [NSDictionary dictionaryWithContentsOfFile:kPrefsPath];
    id val = nil;
    if ((val = eb_pref_value(@"enabled", dict)) != nil) enabled = [val boolValue];
    if ((val = eb_pref_value(@"edgeMode", dict)) != nil) edgeMode = [val integerValue];
    if ((val = eb_pref_value(@"visualStyle", dict)) != nil) visualStyle = [val integerValue];
    if ((val = eb_pref_value(@"sensitivity", dict)) != nil) sensitivity = [val integerValue];
    if ((val = eb_pref_value(@"dragDistance", dict)) != nil) dragDist = [val integerValue];
    if ((val = eb_pref_value(@"hapticStrength", dict)) != nil) haptic = [val integerValue];
    if ((val = eb_pref_value(@"landscapeMode", dict)) != nil) landscape = [val integerValue];
    if ((val = eb_pref_value(@"disableOnHome", dict)) != nil) disableHome = [val boolValue];
    if ((val = eb_pref_value(@"avoidKeyboard", dict)) != nil) avoidKb = [val boolValue];
    if ((val = eb_pref_value(@"backToHomeAtRoot", dict)) != nil) backToHome = [val boolValue];
    if ((val = eb_pref_value(@"bottomExclusion", dict)) != nil) botExcl = [val integerValue];

    if (edgeMode < 0 || edgeMode > 2) edgeMode = 1;
    if (visualStyle < 0 || visualStyle > 2) visualStyle = 2;
    if (sensitivity < 0 || sensitivity > 2) sensitivity = 1;
    if (dragDist < 0 || dragDist > 2) dragDist = 1;
    if (haptic < 0 || haptic > 3) haptic = 2;
    if (landscape < 0 || landscape > 2) landscape = 1;
    if (botExcl < 0 || botExcl > 2) botExcl = 0;

    self.prefEnabled = enabled;
    self.prefEdgeMode = edgeMode;
    self.prefVisualStyle = visualStyle;
    self.prefSensitivity = sensitivity;
    self.prefDragDistance = dragDist;
    self.prefHapticStrength = haptic;
    self.prefLandscapeMode = landscape;
    self.prefDisableOnHome = disableHome;
    self.prefAvoidKeyboard = avoidKb;
    self.prefBackToHomeAtRoot = backToHome;
    self.prefBottomExclusion = botExcl;
}

- (void)pushConfigToKernel
{
    if (self.devFd < 0) {
        return;
    }
    struct rw_edgeback_config cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.version = RW_EB_ABI_VERSION;

    struct stat st;
    BOOL killed = (stat(kDisableFlag1, &st) == 0) || (stat(kDisableFlag2, &st) == 0);
    cfg.enabled = (self.prefEnabled && !killed) ? 1u : 0u;

    if (self.prefEdgeMode == 1) {
        cfg.edge_mask = RW_EB_EDGE_RIGHT;
    } else if (self.prefEdgeMode == 2) {
        cfg.edge_mask = RW_EB_EDGE_LEFT;
    } else {
        cfg.edge_mask = RW_EB_EDGE_BOTH;
    }

    static const uint32_t kWidthTable[3] = { 22u, 34u, 40u };
    static const uint32_t kArmTable[3] = { 22u, 28u, 38u };
    static const uint32_t kHystTable[3] = { 8u, 10u, 14u };
    static const uint32_t kBotExclTable[3] = { 120u, 220u, 400u };

    NSInteger botIdx = (self.prefBottomExclusion >= 0 && self.prefBottomExclusion <= 2)
        ? self.prefBottomExclusion : 0;

    cfg.edge_width_pt = kWidthTable[self.prefSensitivity];
    cfg.slop_pt = (self.prefSensitivity == 0) ? 10u : 8u;
    cfg.arm_dist_pt = kArmTable[self.prefDragDistance];
    cfg.cancel_hyst_pt = kHystTable[self.prefDragDistance];
    cfg.top_exclude_permille = 100u;
    cfg.bottom_exclude_permille = kBotExclTable[botIdx];
    cfg.kb_bottom_exclude_permille = 420u;
    cfg.avoid_keyboard = self.prefAvoidKeyboard ? 1u : 0u;
    cfg.landscape_mode = (uint32_t)self.prefLandscapeMode;
    cfg.disable_on_home = self.prefDisableOnHome ? 1u : 0u;
    cfg.haptic_strength = (uint32_t)self.prefHapticStrength;
    cfg.pending_timeout_ms = 165u;
    cfg.double_swipe_window_ms = 2000u;
    cfg.accept_synth_input = 0u;

    self.armThresholdPt = (double)cfg.arm_dist_pt;
    (void)ioctl(self.devFd, RW_EB_IOC_SET_CONFIG, &cfg);
}

- (UIWindowScene *)findActiveWindowScene
{
    UIApplication *app = [UIApplication sharedApplication];
    if (!app) {
        return nil;
    }
    UIScreen *mainScreen = UIScreen.mainScreen;
    UIWindowScene *mainFallback = nil;
    UIWindowScene *activeFallback = nil;
    UIWindowScene *anyFallback = nil;
    for (UIScene *scene in app.connectedScenes) {
        if (![scene isKindOfClass:[UIWindowScene class]]) {
            continue;
        }
        UIWindowScene *ws = (UIWindowScene *)scene;
        BOOL isMain = (mainScreen != nil && ws.screen == mainScreen);
        BOOL isActive = (ws.activationState == UISceneActivationStateForegroundActive);
        if (isMain && isActive) {
            return ws;
        }
        if (isMain && !mainFallback) {
            mainFallback = ws;
        } else if (isActive && !activeFallback) {
            activeFallback = ws;
        } else if (!anyFallback) {
            anyFallback = ws;
        }
    }
    return mainFallback ?: (activeFallback ?: anyFallback);
}

- (uint32_t)queryOrientationFromScene:(UIWindowScene *)scene
{
    UIInterfaceOrientation ori = UIInterfaceOrientationUnknown;
    UIApplication *app = [UIApplication sharedApplication];
    SEL actSel = sel_registerName("activeInterfaceOrientation");
    if (app != nil && [app respondsToSelector:actSel]) {
        ori = (UIInterfaceOrientation)((long (*)(id, SEL))objc_msgSend)(app, actSel);
    }
    if (ori == UIInterfaceOrientationUnknown && scene != nil) {
        ori = scene.interfaceOrientation;
    }
    if (ori == UIInterfaceOrientationUnknown) {
        CGRect b = scene ? scene.coordinateSpace.bounds : UIScreen.mainScreen.bounds;
        if (b.size.width > b.size.height) {
            return RW_EB_ORIENT_LANDSCAPE_RIGHT;
        }
        return RW_EB_ORIENT_PORTRAIT;
    }
    switch (ori) {
        case UIInterfaceOrientationPortraitUpsideDown:
            return RW_EB_ORIENT_UPSIDE_DOWN;
        case UIInterfaceOrientationLandscapeRight:
            return RW_EB_ORIENT_LANDSCAPE_RIGHT;
        case UIInterfaceOrientationLandscapeLeft:
            return RW_EB_ORIENT_LANDSCAPE_LEFT;
        case UIInterfaceOrientationPortrait:
        default:
            return RW_EB_ORIENT_PORTRAIT;
    }
}

- (void)applyCanvasLayoutForOrientation:(uint32_t)orient
{
    if (!self.window || !self.canvasView) {
        return;
    }
    UIWindowScene *scene = [self findActiveWindowScene];
    CGRect winB = scene ? scene.coordinateSpace.bounds : UIScreen.mainScreen.bounds;
    if (winB.size.width < 100.0 || winB.size.height < 100.0) {
        winB = self.window.bounds;
    }
    if (winB.size.width >= 100.0 && winB.size.height >= 100.0 &&
        !CGRectEqualToRect(self.window.frame, winB)) {
        self.window.frame = winB;
    }

    uint32_t effOrient = (orient >= RW_EB_ORIENT_PORTRAIT && orient <= RW_EB_ORIENT_LANDSCAPE_LEFT)
        ? orient : RW_EB_ORIENT_PORTRAIT;
    struct rw_eb_canvas_layout lay;
    rw_eb_calc_canvas_layout(winB.size.width, winB.size.height, effOrient, &lay);

    self.canvasView.transform = CGAffineTransformIdentity;
    self.canvasView.bounds = CGRectMake(0.0, 0.0, lay.logical_w, lay.logical_h);
    self.canvasView.center = CGPointMake(winB.size.width * 0.5, winB.size.height * 0.5);
    self.canvasView.transform = CGAffineTransformMakeRotation(lay.angle_rad);
    if (self.bgLayer) {
        self.bgLayer.frame = self.canvasView.bounds;
    }
    if (self.arrowLayer) {
        self.arrowLayer.frame = self.canvasView.bounds;
    }
}

- (void)syncContextNow
{
    if (self.devFd < 0) {
        return;
    }
    UIWindowScene *scene = [self findActiveWindowScene];
    uint32_t orient = [self queryOrientationFromScene:scene];
    uint32_t flags = 0u;

    @try {
        BOOL screenOff = self.ctxScreenOff;
        if (!screenOff) {
            id bl = eb_objc_shared_instance("SBBacklightController");
            SEL scrOnSel = sel_registerName("screenIsOn");
            if (bl != nil && [bl respondsToSelector:scrOnSel]) {
                if (!((BOOL (*)(id, SEL))objc_msgSend)(bl, scrOnSel)) {
                    screenOff = YES;
                }
            }
        }
        if (screenOff) {
            flags |= RW_EB_CTX_SCREEN_OFF;
        }
        if (self.ctxLocked) {
            flags |= RW_EB_CTX_LOCKED;
        } else {
            id lsm = eb_objc_shared_instance("SBLockScreenManager");
            if (eb_objc_bool_query(lsm, sel_registerName("isUILocked")) ||
                eb_objc_bool_query(lsm, sel_registerName("isLockScreenVisible"))) {
                flags |= RW_EB_CTX_LOCKED;
            }
        }

        id cc = eb_objc_shared_instance("SBControlCenterController");
        SEL isVisSel = sel_registerName("isVisible");
        SEL isPresSel = sel_registerName("isPresented");
        BOOL ccQueryable = (cc != nil) &&
            ([cc respondsToSelector:isVisSel] || [cc respondsToSelector:isPresSel]);
        if (ccQueryable) {
            BOOL ccOpen = eb_objc_bool_query(cc, isVisSel) ||
                          eb_objc_bool_query(cc, isPresSel);
            self.ctxControlCenterOpen = ccOpen;
            if (ccOpen) {
                flags |= RW_EB_CTX_OVERLAY_OPEN;
            }
        } else if (self.ctxControlCenterOpen && g_hook_cc_vol_pres && g_hook_cc_vol_dism) {
            flags |= RW_EB_CTX_OVERLAY_OPEN;
        }

        UIApplication *app = [UIApplication sharedApplication];
        SEL frontSel = sel_registerName("_accessibilityFrontMostApplication");
        if (app != nil && [app respondsToSelector:frontSel]) {
            id frontApp = ((id (*)(id, SEL))objc_msgSend)(app, frontSel);
            if (frontApp == nil) {
                if (g_hook_front_display) {
                    flags |= RW_EB_CTX_HOME_SCREEN;
                }
            } else {
                SEL bidSel = sel_registerName("bundleIdentifier");
                if ([frontApp respondsToSelector:bidSel]) {
                    NSString *bid = ((NSString *(*)(id, SEL))objc_msgSend)(frontApp, bidSel);
                    if ([bid isKindOfClass:[NSString class]] && bid.length > 0) {
                        eb_reload_blacklist_if_needed();
                        if (g_blacklist_loaded &&
                            rw_eb_blacklist_contains(g_blacklist_buf, [bid UTF8String])) {
                            flags |= RW_EB_CTX_APP_EXCLUDED;
                        }
                    }
                }
            }
        }
    } @catch (NSException *ex) {
        (void)ex;
    }

    if (self.ctxKeyboardUp) {
        flags |= RW_EB_CTX_KEYBOARD_UP;
    }

    if (orient == self.lastPushedOrient && flags == self.lastPushedFlags) {
        return;
    }
    self.lastPushedOrient = orient;
    self.lastPushedFlags = flags;

    struct rw_edgeback_context ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.version = RW_EB_ABI_VERSION;
    ctx.orientation = orient;
    ctx.flags = flags;
    (void)ioctl(self.devFd, RW_EB_IOC_SET_CONTEXT, &ctx);

    if (self.window != nil) {
        [self applyCanvasLayoutForOrientation:orient];
    }
}

- (void)scheduleContextSync
{
    dispatch_async(dispatch_get_main_queue(), ^{
        [self syncContextNow];
    });
}

- (void)start
{
    [self loadPreferences];

    int fd = open(RW_EB_DEVICE, O_RDWR);
    if (fd < 0) {
        eb_log("[edgeback] %s unavailable (errno=%d); idle zero-overhead exit\n", RW_EB_DEVICE, errno);
        return;
    }
    self.devFd = fd;
    eb_install_defensive_sb_hooks();
    [self pushConfigToKernel];

    __weak typeof(self) weakSelf = self;
    notify_register_dispatch(kReloadNotify, &_reloadToken, dispatch_get_main_queue(), ^(int token) {
        (void)token;
        __strong typeof(self) s = weakSelf;
        if (!s) return;
        [s loadPreferences];
        [s pushConfigToKernel];
        [s syncContextNow];
    });

    notify_register_dispatch(kBlankNotify, &_blankToken, dispatch_get_main_queue(), ^(int token) {
        uint64_t state = 0;
        notify_get_state(token, &state);
        __strong typeof(self) s = weakSelf;
        if (!s) return;
        s.ctxScreenOff = (state != 0);
        if (s.ctxScreenOff) {
            s.ctxControlCenterOpen = NO;
            s.ctxKeyboardUp = NO;
            [s publishGestureStateActive:NO committed:NO];
            [s cancelVisualImmediately];
        }
        [s syncContextNow];
    });

    notify_register_dispatch(kLockNotify, &_lockToken, dispatch_get_main_queue(), ^(int token) {
        uint64_t state = 0;
        notify_get_state(token, &state);
        __strong typeof(self) s = weakSelf;
        if (!s) return;
        s.ctxLocked = (state != 0);
        if (s.ctxLocked) {
            s.ctxControlCenterOpen = NO;
            s.ctxKeyboardUp = NO;
            [s publishGestureStateActive:NO committed:NO];
            [s cancelVisualImmediately];
        }
        [s syncContextNow];
    });

    notify_register_check(kCommitNotify, &_commitToken);
    notify_register_check(kGestureStateNotify, &_gestureStateToken);
    if (_gestureStateToken != -1) {
        notify_set_state(_gestureStateToken, 0ULL);
    }

    if (g_eb_debug) {
        notify_register_dispatch(kTestArmNotify, &_testArmToken, dispatch_get_main_queue(), ^(int token) {
            (void)token;
            __strong typeof(self) s = weakSelf;
            if (!s) return;
            s.activeGestureId = 0u;
            [s publishGestureStateActive:NO committed:YES];
        });

        notify_register_dispatch(kTestCommitNotify, &_testCommitToken, dispatch_get_main_queue(), ^(int token) {
            (void)token;
            __strong typeof(self) s = weakSelf;
            if (!s) return;
            s.activeGestureId = 0u;
            [s publishGestureStateActive:NO committed:YES];
            [s notifyForegroundAppCommit:"test"];
        });

        notify_register_dispatch(kTestBackNotify, &_testBackToken, dispatch_get_main_queue(), ^(int token) {
            (void)token;
            __strong typeof(self) s = weakSelf;
            if (!s || s.devFd < 0) return;
            [s loadPreferences];
            [s pushConfigToKernel];
            [s syncContextNow];
            [s triggerTestVisualPreview];
            s.activeGestureId = 0u;
            [s publishGestureStateActive:NO committed:YES];
            struct rw_edgeback_synth_req req;
            memset(&req, 0, sizeof(req));
            req.orientation = s.lastPushedOrient;
            req.ui_y_permille = 380u;
            (void)ioctl(s.devFd, RW_EB_IOC_TEST_SYNTH, &req);
            [s notifyForegroundAppCommit:"test_back"];
        });
    }

    notify_register_dispatch(kAppHandledNotify, &_appHandledToken, dispatch_get_main_queue(), ^(int token) {
        (void)token;
        __strong typeof(self) s = weakSelf;
        if (!s) return;
        s.consumedCommitSeq = s.pendingCommitSeq;
    });

    notify_register_dispatch(kAppAtRootNotify, &_appAtRootToken, dispatch_get_main_queue(), ^(int token) {
        (void)token;
        __strong typeof(self) s = weakSelf;
        if (!s) return;
        [s syncContextNow];
        if (!s.prefEnabled || !s.prefBackToHomeAtRoot ||
            s.ctxScreenOff || s.ctxLocked || s.ctxControlCenterOpen) {
            return;
        }
        if (s.pendingCommitSeq == 0ULL || s.pendingCommitSeq == s.consumedCommitSeq) {
            return;
        }
        uint64_t dtNs = eb_now_ns() - s.pendingCommitNs;
        if (dtNs > 450000000ULL) {
            return;
        }
        id frontApp = nil;
        UIApplication *app = [UIApplication sharedApplication];
        SEL frontSel = sel_registerName("_accessibilityFrontMostApplication");
        if (app != nil && [app respondsToSelector:frontSel]) {
            frontApp = ((id (*)(id, SEL))objc_msgSend)(app, frontSel);
        }
        if (frontApp == nil) {
            return;
        }
        s.consumedCommitSeq = s.pendingCommitSeq;
        eb_log("[edgeback] root->home bid=%s dt=%llums\n",
               s.pendingCommitBid ? [s.pendingCommitBid UTF8String] : "?",
               (unsigned long long)(dtNs / 1000000ULL));
        [s triggerReturnToHome];
    });

    NSNotificationCenter *nc = [NSNotificationCenter defaultCenter];
    [nc addObserver:self selector:@selector(onContextNote:) name:UIDeviceOrientationDidChangeNotification object:nil];
    [nc addObserver:self selector:@selector(onContextNote:) name:UISceneDidActivateNotification object:nil];
    [nc addObserver:self selector:@selector(onKeyboardShow:) name:UIKeyboardWillShowNotification object:nil];
    [nc addObserver:self selector:@selector(onKeyboardHide:) name:UIKeyboardWillHideNotification object:nil];

    [self syncContextNow];

    if (!self.readerStarted) {
        self.readerStarted = YES;
        pthread_t thr;
        if (pthread_create(&thr, NULL, eb_reader_thread_main, (__bridge void *)self) == 0) {
            pthread_detach(thr);
        }
    }

    [self scheduleAttachOverlay:1.2];
    eb_log("[edgeback] started in SpringBoard style=%ld edge=%ld landscape=%ld\n",
           (long)self.prefVisualStyle, (long)self.prefEdgeMode, (long)self.prefLandscapeMode);
}

- (void)publishGestureStateActive:(BOOL)active committed:(BOOL)committed
{
    if (!active && !committed) {
        self.activeGestureId = 0u;
        if (self.gestureStateToken != -1) {
            notify_set_state(self.gestureStateToken, 0ULL);
        }
        return;
    }
    if (self.activeGestureId == 0u) {
        _gestureSeq = (_gestureSeq >= 0x3FFFFFFFu) ? 1u : (_gestureSeq + 1u);
        self.activeGestureId = _gestureSeq;
    }
    uint32_t gid = self.activeGestureId;
    uint64_t packed = rw_eb_pack_gesture_state(active ? true : false,
                                               committed ? true : false,
                                               gid, eb_now_ms32());
    if (self.gestureStateToken != -1) {
        notify_set_state(self.gestureStateToken, packed);
    }
    if (committed) {
        self.activeGestureId = 0u;
    }
}

- (void)notifyForegroundAppCommit:(const char *)reason
{
    (void)reason;
    if (!self.prefEnabled ||
        self.ctxScreenOff || self.ctxLocked || self.ctxControlCenterOpen) {
        return;
    }
    UIApplication *app = [UIApplication sharedApplication];
    SEL frontSel = sel_registerName("_accessibilityFrontMostApplication");
    if (app == nil || ![app respondsToSelector:frontSel]) {
        return;
    }
    id frontApp = ((id (*)(id, SEL))objc_msgSend)(app, frontSel);
    if (frontApp == nil) {
        return;
    }
    NSString *bid = nil;
    SEL bidSel = sel_registerName("bundleIdentifier");
    if ([frontApp respondsToSelector:bidSel]) {
        id b = ((id (*)(id, SEL))objc_msgSend)(frontApp, bidSel);
        if ([b isKindOfClass:[NSString class]]) {
            bid = (NSString *)b;
        }
    }
    self.commitSeq++;
    self.pendingCommitSeq = self.commitSeq;
    self.pendingCommitNs = eb_now_ns();
    self.pendingCommitBid = bid;
    if (self.commitToken != -1) {
        notify_set_state(self.commitToken, self.commitSeq);
    }
    notify_post(kCommitNotify);
}

- (void)triggerReturnToHome
{
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0), ^{
        BOOL ok = NO;
        int fd = open(HAKIOS_TOUCH_DEVICE, O_WRONLY);
        if (fd >= 0) {
            struct hakios_touch down = {
                .time = mach_absolute_time(),
                .type = HAKIOS_BUTTON_DOWN,
                .finger = HAKIOS_BUTTON_HOME,
                .x = 0,
                .y = 0,
            };
            struct hakios_touch up = {
                .time = 0,
                .type = HAKIOS_BUTTON_UP,
                .finger = HAKIOS_BUTTON_HOME,
                .x = 0,
                .y = 0,
            };
            if (write(fd, &down, sizeof(down)) == (ssize_t)sizeof(down)) {
                usleep(30000);
                up.time = mach_absolute_time();
                if (write(fd, &up, sizeof(up)) == (ssize_t)sizeof(up)) {
                    ok = YES;
                }
            }
            close(fd);
        }
        if (!ok) {
            dispatch_async(dispatch_get_main_queue(), ^{
                id uiCtrl = eb_objc_shared_instance("SBUIController");
                SEL menuSel = sel_registerName("clickedMenuButton");
                if (uiCtrl != nil && [uiCtrl respondsToSelector:menuSel]) {
                    ((void (*)(id, SEL))objc_msgSend)(uiCtrl, menuSel);
                }
            });
        }
    });
}

- (void)onContextNote:(NSNotification *)note
{
    (void)note;
    [self scheduleContextSync];
}

- (void)onKeyboardShow:(NSNotification *)note
{
    (void)note;
    self.ctxKeyboardUp = YES;
    [self scheduleContextSync];
}

- (void)onKeyboardHide:(NSNotification *)note
{
    (void)note;
    self.ctxKeyboardUp = NO;
    [self scheduleContextSync];
}

- (void)scheduleAttachOverlay:(NSTimeInterval)delay
{
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(delay * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        [self ensureOverlayAttached];
    });
}

static UIVisualEffect *
eb_create_liquid_glass_effect(BOOL interactive, BOOL *outNativeGlass)
{
    BOOL nativeGlass = NO;
    UIVisualEffect *eff = nil;
    Class glassCls = objc_getClass("UIGlassEffect");
    if (glassCls != Nil) {
        SEL styleSel = sel_registerName("effectWithStyle:");
        if ([glassCls respondsToSelector:styleSel]) {
            eff = ((id (*)(Class, SEL, NSInteger))objc_msgSend)(glassCls, styleSel, (NSInteger)0);
        }
        if (eff == nil) {
            eff = [[glassCls alloc] init];
        }
        if (eff != nil) {
            nativeGlass = YES;
            SEL interSel = sel_registerName("setInteractive:");
            if ([eff respondsToSelector:interSel]) {
                ((void (*)(id, SEL, BOOL))objc_msgSend)(eff, interSel, interactive);
            }
        }
    }
    if (eff == nil) {
        eff = [UIBlurEffect effectWithStyle:UIBlurEffectStyleSystemChromeMaterial];
    }
    if (outNativeGlass != NULL) {
        *outNativeGlass = nativeGlass;
    }
    return eff;
}

static CGPathRef
eb_create_notch_cgpath(const struct rw_eb_notch_geom *ng, double dx, double dy, bool close_subpath)
{
    if (ng == NULL) {
        return NULL;
    }
    CGMutablePathRef p = CGPathCreateMutable();
    CGPathMoveToPoint(p, NULL, ng->p0.x + dx, ng->p0.y + dy);
    CGPathAddCurveToPoint(p, NULL,
                          ng->c0a.x + dx, ng->c0a.y + dy,
                          ng->c0b.x + dx, ng->c0b.y + dy,
                          ng->p1.x + dx, ng->p1.y + dy);
    CGPathAddCurveToPoint(p, NULL,
                          ng->c1a.x + dx, ng->c1a.y + dy,
                          ng->c1b.x + dx, ng->c1b.y + dy,
                          ng->p2.x + dx, ng->p2.y + dy);
    CGPathAddCurveToPoint(p, NULL,
                          ng->c2a.x + dx, ng->c2a.y + dy,
                          ng->c2b.x + dx, ng->c2b.y + dy,
                          ng->p3.x + dx, ng->p3.y + dy);
    CGPathAddCurveToPoint(p, NULL,
                          ng->c3a.x + dx, ng->c3a.y + dy,
                          ng->c3b.x + dx, ng->c3b.y + dy,
                          ng->p4.x + dx, ng->p4.y + dy);
    if (close_subpath) {
        CGPathCloseSubpath(p);
    }
    return p;
}

- (void)ensureOverlayAttached
{
    if (self.window != nil) {
        return;
    }
    UIWindowScene *scene = [self findActiveWindowScene];
    if (scene == nil && self.attachRetries < 20) {
        self.attachRetries++;
        [self scheduleAttachOverlay:0.6];
        return;
    }

    CGRect bounds = scene ? scene.coordinateSpace.bounds : UIScreen.mainScreen.bounds;
    if (bounds.size.width < 100.0 || bounds.size.height < 100.0) {
        bounds = CGRectMake(0.0, 0.0, 405.33, 896.0);
    }

    RWEdgeBackOverlayWindow *win = scene
        ? [[RWEdgeBackOverlayWindow alloc] initWithWindowScene:scene]
        : [[RWEdgeBackOverlayWindow alloc] initWithFrame:bounds];
    win.frame = bounds;
    win.windowLevel = 1000001.0;
    win.backgroundColor = [UIColor clearColor];
    win.opaque = NO;
    win.userInteractionEnabled = NO;
    win.clipsToBounds = NO;
    win.hidden = YES;

    RWEdgeBackRootVC *vc = [[RWEdgeBackRootVC alloc] init];
    vc.view.backgroundColor = [UIColor clearColor];
    vc.view.userInteractionEnabled = NO;
    win.rootViewController = vc;

    UIView *canvas = [[UIView alloc] initWithFrame:bounds];
    canvas.backgroundColor = [UIColor clearColor];
    canvas.userInteractionEnabled = NO;
    canvas.clipsToBounds = NO;
    [vc.view addSubview:canvas];

    CAShapeLayer *bg = [CAShapeLayer layer];
    bg.fillColor = [UIColor colorWithWhite:0.08 alpha:0.84].CGColor;
    bg.strokeColor = [UIColor colorWithWhite:1.0 alpha:0.20].CGColor;
    bg.lineWidth = 0.65;
    bg.shadowColor = [UIColor blackColor].CGColor;
    bg.shadowOpacity = 0.25f;
    bg.shadowRadius = 6.0;
    bg.shadowOffset = CGSizeZero;
    [canvas.layer addSublayer:bg];

    CAShapeLayer *arrow = [CAShapeLayer layer];
    arrow.fillColor = [UIColor clearColor].CGColor;
    arrow.strokeColor = [UIColor colorWithWhite:0.98 alpha:0.96].CGColor;
    arrow.lineWidth = 2.4;
    arrow.lineCap = kCALineCapRound;
    arrow.lineJoin = kCALineJoinRound;
    [canvas.layer addSublayer:arrow];

    UIView *glassShadow = [[UIView alloc] initWithFrame:CGRectMake(0.0, 0.0, 44.0, 160.0)];
    glassShadow.backgroundColor = [UIColor clearColor];
    glassShadow.userInteractionEnabled = NO;
    glassShadow.opaque = NO;
    glassShadow.alpha = 1.0;
    glassShadow.layer.shadowColor = [UIColor blackColor].CGColor;
    glassShadow.layer.shadowOpacity = 0.22f;
    glassShadow.layer.shadowRadius = 10.0;
    glassShadow.layer.shadowOffset = CGSizeMake(-2.0, 1.5);
    glassShadow.hidden = YES;
    [canvas addSubview:glassShadow];

    UIVisualEffect *notchBlurEffect = [UIBlurEffect effectWithStyle:UIBlurEffectStyleSystemUltraThinMaterial];
    UIVisualEffectView *glassView = [[UIVisualEffectView alloc] initWithEffect:notchBlurEffect];
    glassView.frame = glassShadow.bounds;
    glassView.alpha = 1.0;
    glassView.userInteractionEnabled = NO;
    glassView.clipsToBounds = NO;
    glassView.layer.cornerRadius = 0.0;
    glassView.hidden = YES;
    [glassShadow addSubview:glassView];

    UIView *glassMaskView = [[UIView alloc] initWithFrame:glassView.bounds];
    glassMaskView.backgroundColor = [UIColor clearColor];
    glassMaskView.opaque = NO;
    glassMaskView.userInteractionEnabled = NO;

    CAShapeLayer *glassMaskShape = [CAShapeLayer layer];
    glassMaskShape.frame = glassMaskView.bounds;
    glassMaskShape.fillColor = [UIColor whiteColor].CGColor;
    glassMaskShape.strokeColor = NULL;
    [glassMaskView.layer addSublayer:glassMaskShape];
    glassView.maskView = glassMaskView;

    CAGradientLayer *sheenLayer = [CAGradientLayer layer];
    sheenLayer.frame = glassView.contentView.bounds;
    sheenLayer.type = kCAGradientLayerAxial;
    sheenLayer.startPoint = CGPointMake(0.0, 0.5);
    sheenLayer.endPoint = CGPointMake(1.0, 0.5);
    [glassView.contentView.layer addSublayer:sheenLayer];

    CAShapeLayer *glassRim = [CAShapeLayer layer];
    glassRim.frame = glassShadow.bounds;
    glassRim.fillColor = NULL;
    glassRim.lineCap = kCALineCapRound;
    glassRim.lineJoin = kCALineJoinRound;
    glassRim.lineWidth = 1.15;
    glassRim.strokeColor = [UIColor colorWithWhite:1.0 alpha:0.50].CGColor;
    glassRim.zPosition = 10.0;
    [glassShadow.layer addSublayer:glassRim];

    CAShapeLayer *glassArrow = [CAShapeLayer layer];
    glassArrow.frame = glassShadow.bounds;
    glassArrow.fillColor = NULL;
    glassArrow.lineWidth = 2.4;
    glassArrow.lineCap = kCALineCapRound;
    glassArrow.lineJoin = kCALineJoinRound;
    glassArrow.zPosition = 20.0;
    [glassShadow.layer addSublayer:glassArrow];

    BOOL nativeGlass = NO;
    UIVisualEffectView *toastGlass = [[UIVisualEffectView alloc]
        initWithEffect:eb_create_liquid_glass_effect(NO, &nativeGlass)];
    toastGlass.alpha = 1.0;
    toastGlass.userInteractionEnabled = NO;
    toastGlass.clipsToBounds = YES;
    toastGlass.layer.cornerRadius = 17.0;
    toastGlass.layer.cornerCurve = kCACornerCurveContinuous;
    toastGlass.layer.borderWidth = 0.6;
    toastGlass.layer.borderColor = [UIColor colorWithWhite:1.0 alpha:0.28].CGColor;
    toastGlass.hidden = YES;
    [canvas addSubview:toastGlass];

    UILabel *toast = [[UILabel alloc] initWithFrame:CGRectZero];
    toast.backgroundColor = [UIColor clearColor];
    toast.textColor = [UIColor labelColor];
    toast.font = [UIFont systemFontOfSize:13.5 weight:UIFontWeightMedium];
    toast.textAlignment = NSTextAlignmentCenter;
    toast.alpha = 0.0;
    toast.hidden = YES;
    [toastGlass.contentView addSubview:toast];

    CADisplayLink *link = [CADisplayLink displayLinkWithTarget:self selector:@selector(onDisplayLink:)];
    if (@available(iOS 15.0, *)) {
        NSInteger maxHz = scene ? scene.screen.maximumFramesPerSecond : UIScreen.mainScreen.maximumFramesPerSecond;
        if (maxHz < 60) {
            maxHz = 120;
        }
        link.preferredFrameRateRange = CAFrameRateRangeMake(30.0f, (float)maxHz, (float)maxHz);
    }
    link.paused = YES;
    [link addToRunLoop:[NSRunLoop mainRunLoop] forMode:NSRunLoopCommonModes];

    self.window = win;
    self.canvasView = canvas;
    self.bgLayer = bg;
    self.arrowLayer = arrow;
    self.glassShadowView = glassShadow;
    self.glassView = glassView;
    self.glassMaskView = glassMaskView;
    self.glassMaskShapeLayer = glassMaskShape;
    self.glassSheenLayer = sheenLayer;
    self.glassRimShapeLayer = glassRim;
    self.glassArrowLayer = glassArrow;
    self.toastGlassView = toastGlass;
    self.toastLabel = toast;
    self.displayLink = link;

    eb_log("[edgeback] overlay attached glass_material=%s (notch=ultrathin_maskview)\n",
           nativeGlass ? "native_glass" : "chrome_blur_fallback");

    [self syncContextNow];
}

- (void)hideGlassNotchLayers
{
    if (self.glassMaskShapeLayer) {
        self.glassMaskShapeLayer.path = NULL;
    }
    if (self.glassRimShapeLayer) {
        self.glassRimShapeLayer.path = NULL;
        self.glassRimShapeLayer.opacity = 0.0f;
    }
    if (self.glassArrowLayer) {
        self.glassArrowLayer.path = NULL;
        self.glassArrowLayer.opacity = 0.0f;
    }
    if (self.glassView) {
        self.glassView.hidden = YES;
    }
    if (self.glassShadowView) {
        self.glassShadowView.layer.shadowPath = NULL;
        self.glassShadowView.hidden = YES;
    }
}

- (void)cancelVisualImmediately
{
    self.gestureActive = NO;
    self.gestureArmed = NO;
    [self publishGestureStateActive:NO committed:NO];
    _depthSpring.pos = 0.0;
    _depthSpring.vel = 0.0;
    _depthSpring.target = 0.0;
    _armSpring.pos = 0.0;
    _armSpring.vel = 0.0;
    _armSpring.target = 0.0;
    if (self.displayLink) {
        self.displayLink.paused = YES;
    }
    [CATransaction begin];
    [CATransaction setDisableActions:YES];
    if (self.bgLayer) {
        self.bgLayer.path = NULL;
        self.bgLayer.shadowPath = NULL;
        self.bgLayer.opacity = 0.0f;
    }
    if (self.arrowLayer) {
        self.arrowLayer.path = NULL;
        self.arrowLayer.opacity = 0.0f;
    }
    [self hideGlassNotchLayers];
    [CATransaction commit];
    if (self.window) {
        self.window.hidden = YES;
    }
}

- (void)triggerTestVisualPreview
{
    if (!self.window) {
        [self ensureOverlayAttached];
    }
    if (!self.window || !self.canvasView) {
        return;
    }
    uint32_t effOrient = (self.lastPushedOrient >= RW_EB_ORIENT_PORTRAIT &&
                          self.lastPushedOrient <= RW_EB_ORIENT_LANDSCAPE_LEFT)
        ? self.lastPushedOrient : RW_EB_ORIENT_PORTRAIT;
    self.gestureOrient = effOrient;
    [self applyCanvasLayoutForOrientation:effOrient];

    CGRect bounds = self.canvasView.bounds;
    if (bounds.size.height < 100.0) {
        bounds = CGRectMake(0.0, 0.0, 405.33, 896.0);
    }
    double yPx = 0.38 * bounds.size.height;
    double maxDepth = (self.prefVisualStyle == 1) ? 44.0 : ((self.prefVisualStyle == 2) ? 36.0 : 34.0);
    double depth = rw_eb_rubberband_depth(self.armThresholdPt, self.armThresholdPt, maxDepth);

    self.gestureActive = YES;
    self.gestureSideRight = (self.prefEdgeMode != 2);
    self.gestureArmed = YES;
    _depthSpring.pos = 0.0;
    _depthSpring.vel = 0.0;
    _depthSpring.target = depth;
    _ySpring.pos = yPx;
    _ySpring.vel = 0.0;
    _ySpring.target = yPx;
    _armSpring.pos = 0.0;
    _armSpring.vel = 2.5;
    _armSpring.target = 1.0;
    [self wakeDisplayLink];

    __weak typeof(self) weakSelf = self;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(450 * NSEC_PER_MSEC)),
                   dispatch_get_main_queue(), ^{
        __strong typeof(self) s = weakSelf;
        if (!s) return;
        s.gestureActive = NO;
        s.gestureArmed = NO;
        s->_depthSpring.target = 0.0;
        s->_armSpring.target = 0.0;
        [s wakeDisplayLink];
    });
}

- (void)showLandscapeToast
{
    if (!self.window || !self.canvasView || !self.toastGlassView || !self.toastLabel) {
        return;
    }
    uint32_t effOrient = (self.gestureOrient >= RW_EB_ORIENT_PORTRAIT &&
                          self.gestureOrient <= RW_EB_ORIENT_LANDSCAPE_LEFT)
        ? self.gestureOrient : self.lastPushedOrient;
    [self applyCanvasLayoutForOrientation:effOrient];
    self.window.hidden = NO;

    NSArray<NSString *> *langs = [NSLocale preferredLanguages];
    NSString *first = langs.count > 0 ? langs[0] : @"en";
    BOOL zh = [first hasPrefix:@"zh"];
    NSString *msg = zh ? @"再滑一次返回" : @"Swipe again to go back";

    CGRect b = self.canvasView.bounds;
    CGSize txtSz = [msg sizeWithAttributes:@{ NSFontAttributeName: self.toastLabel.font }];
    CGFloat w = ceil(txtSz.width) + 34.0;
    CGFloat h = 34.0;
    CGRect pillRect = CGRectMake(floor((b.size.width - w) * 0.5),
                                 floor(b.size.height - h - 26.0),
                                 w, h);
    self.toastGlassView.transform = CGAffineTransformIdentity;
    self.toastGlassView.frame = pillRect;
    self.toastGlassView.alpha = 1.0;
    self.toastGlassView.layer.borderColor = (self.window.traitCollection.userInterfaceStyle == UIUserInterfaceStyleDark)
        ? [UIColor colorWithWhite:1.0 alpha:0.26].CGColor
        : [UIColor colorWithWhite:1.0 alpha:0.42].CGColor;
    self.toastGlassView.hidden = NO;

    self.toastLabel.text = msg;
    self.toastLabel.frame = self.toastGlassView.contentView.bounds;
    self.toastLabel.hidden = NO;
    self.toastToken++;
    NSUInteger tok = self.toastToken;

    self.toastGlassView.transform = CGAffineTransformMakeScale(0.92, 0.92);
    self.toastLabel.alpha = 0.0;
    [UIView animateWithDuration:0.18 animations:^{
        self.toastGlassView.transform = CGAffineTransformIdentity;
        self.toastLabel.alpha = 1.0;
    }];

    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1.4 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        if (tok != self.toastToken) {
            return;
        }
        [UIView animateWithDuration:0.22 animations:^{
            self.toastGlassView.transform = CGAffineTransformMakeScale(0.94, 0.94);
            self.toastLabel.alpha = 0.0;
        } completion:^(BOOL finished) {
            (void)finished;
            if (tok != self.toastToken) {
                return;
            }
            self.toastLabel.hidden = YES;
            self.toastGlassView.hidden = YES;
            self.toastGlassView.transform = CGAffineTransformIdentity;
            if (!self.gestureActive && self.displayLink.paused) {
                self.window.hidden = YES;
            }
        }];
    });
}

- (void)wakeDisplayLink
{
    if (!self.window) {
        [self ensureOverlayAttached];
    }
    if (!self.window || !self.displayLink) {
        return;
    }
    uint32_t effOrient = (self.gestureOrient >= RW_EB_ORIENT_PORTRAIT &&
                          self.gestureOrient <= RW_EB_ORIENT_LANDSCAPE_LEFT)
        ? self.gestureOrient : self.lastPushedOrient;
    [self applyCanvasLayoutForOrientation:effOrient];
    self.window.hidden = NO;
    if (self.displayLink.paused) {
        self.lastTickTs = 0.0;
        self.displayLink.paused = NO;
    }
}

- (void)handleUIEventBatch:(NSData *)data
{
    const struct rw_edgeback_ui_event *evts = (const struct rw_edgeback_ui_event *)data.bytes;
    size_t count = data.length / sizeof(struct rw_edgeback_ui_event);
    if (count == 0) {
        return;
    }

    if (!self.window) {
        [self ensureOverlayAttached];
    }

    for (size_t i = 0; i < count; i++) {
        const struct rw_edgeback_ui_event *ev = &evts[i];
        uint32_t evtOrient = (ev->orientation >= RW_EB_ORIENT_PORTRAIT &&
                              ev->orientation <= RW_EB_ORIENT_LANDSCAPE_LEFT)
            ? (uint32_t)ev->orientation : self.lastPushedOrient;
        if (evtOrient == 0u) {
            evtOrient = RW_EB_ORIENT_PORTRAIT;
        }
        if (ev->kind == RW_EB_EVT_START || ev->kind == RW_EB_EVT_LANDSCAPE_HINT ||
            evtOrient != self.gestureOrient) {
            self.gestureOrient = evtOrient;
            [self applyCanvasLayoutForOrientation:evtOrient];
        }

        CGRect bounds = self.canvasView ? self.canvasView.bounds : UIScreen.mainScreen.bounds;
        if (bounds.size.height < 100.0) {
            bounds = CGRectMake(0.0, 0.0, 405.33, 896.0);
        }
        double pullPt = (double)ev->pull_pt_x10 / 10.0;
        double yPx = ((double)ev->ui_y_permille / 1000.0) * bounds.size.height;
        double maxDepth = (self.prefVisualStyle == 1) ? 44.0 : ((self.prefVisualStyle == 2) ? 36.0 : 34.0);
        double depth = rw_eb_rubberband_depth(pullPt, self.armThresholdPt, maxDepth);

        switch (ev->kind) {
            case RW_EB_EVT_START:
                [self syncContextNow];
                self.activeGestureId = 0u;
                [self publishGestureStateActive:YES committed:NO];
                self.gestureActive = YES;
                self.gestureSideRight = (ev->side == RW_EB_EDGE_RIGHT);
                self.gestureArmed = (ev->armed != 0);
                _depthSpring.pos = 0.0;
                _depthSpring.vel = 0.0;
                _depthSpring.target = depth;
                _ySpring.pos = yPx;
                _ySpring.vel = 0.0;
                _ySpring.target = yPx;
                _armSpring.pos = self.gestureArmed ? 1.0 : 0.0;
                _armSpring.vel = 0.0;
                _armSpring.target = self.gestureArmed ? 1.0 : 0.0;
                [self wakeDisplayLink];
                break;

            case RW_EB_EVT_UPDATE:
                if (!self.gestureActive) {
                    self.gestureActive = YES;
                    self.gestureSideRight = (ev->side == RW_EB_EDGE_RIGHT);
                    _ySpring.pos = yPx;
                    [self publishGestureStateActive:YES committed:NO];
                }
                self.gestureArmed = (ev->armed != 0);
                _depthSpring.target = depth;
                _ySpring.target = yPx;
                _armSpring.target = self.gestureArmed ? 1.0 : 0.0;
                [self wakeDisplayLink];
                break;

            case RW_EB_EVT_ARMED:
                self.gestureArmed = YES;
                _depthSpring.target = depth;
                _ySpring.target = yPx;
                _armSpring.target = 1.0;
                if (!UIAccessibilityIsReduceMotionEnabled()) {
                    _armSpring.vel += 4.5;
                }
                [self wakeDisplayLink];
                break;

            case RW_EB_EVT_UNARMED:
                self.gestureArmed = NO;
                _depthSpring.target = depth;
                _ySpring.target = yPx;
                _armSpring.target = 0.0;
                [self wakeDisplayLink];
                break;

            case RW_EB_EVT_COMMIT:
                [self publishGestureStateActive:NO committed:YES];
                [self notifyForegroundAppCommit:"gesture"];
                self.gestureActive = NO;
                self.gestureArmed = NO;
                _depthSpring.target = 0.0;
                _armSpring.target = 0.0;
                [self wakeDisplayLink];
                break;

            case RW_EB_EVT_CANCEL:
                [self publishGestureStateActive:NO committed:NO];
                self.gestureActive = NO;
                self.gestureArmed = NO;
                _depthSpring.target = 0.0;
                _armSpring.target = 0.0;
                [self wakeDisplayLink];
                break;

            case RW_EB_EVT_LANDSCAPE_HINT:
                [self publishGestureStateActive:NO committed:NO];
                self.gestureActive = NO;
                self.gestureArmed = NO;
                _depthSpring.target = 0.0;
                _armSpring.target = 0.0;
                [self wakeDisplayLink];
                [self showLandscapeToast];
                break;

            default:
                break;
        }
    }
}

- (void)renderCurrentFrame
{
    if (!self.window || !self.canvasView || !self.bgLayer || !self.arrowLayer) {
        return;
    }
    CGRect b = self.canvasView.bounds;
    double d = _depthSpring.pos;
    if (d < 0.05) {
        [CATransaction begin];
        [CATransaction setDisableActions:YES];
        self.bgLayer.path = NULL;
        self.bgLayer.shadowPath = NULL;
        self.arrowLayer.path = NULL;
        self.bgLayer.opacity = 0.0f;
        self.arrowLayer.opacity = 0.0f;
        [self hideGlassNotchLayers];
        [CATransaction commit];
        return;
    }

    double pop = _armSpring.pos;
    double progNorm = rw_eb_clamp_d(d / ((self.prefVisualStyle == 1) ? 34.0 : 25.0), 0.0, 1.5);
    BOOL darkMode = (self.window.traitCollection.userInterfaceStyle == UIUserInterfaceStyleDark);
    CGColorRef borderCol = darkMode
        ? [UIColor colorWithWhite:1.0 alpha:0.34].CGColor
        : [UIColor colorWithWhite:1.0 alpha:0.18].CGColor;

    [CATransaction begin];
    [CATransaction setDisableActions:YES];
    self.bgLayer.strokeColor = borderCol;

    if (self.prefVisualStyle == 2 && self.glassShadowView != nil && self.glassView != nil) {
        /* Xiaomi HyperOS / RedMagicOS curved Bezier droplet rendered with iOS 26 Liquid Glass material */
        self.bgLayer.path = NULL;
        self.bgLayer.shadowPath = NULL;
        self.arrowLayer.path = NULL;
        self.bgLayer.opacity = 0.0f;
        self.arrowLayer.opacity = 0.0f;

        struct rw_eb_glass_notch_geom gn;
        rw_eb_glass_notch_calc(b.size.width, b.size.height, self.gestureSideRight,
                               _ySpring.pos, d, progNorm, pop, &gn);

        CGRect localRect = CGRectMake(0.0, 0.0, gn.box_w, gn.box_h);
        CGPathRef closedLocalPath = eb_create_notch_cgpath(&gn.notch, -gn.box_x, -gn.box_y, true);
        CGPathRef openLocalPath = eb_create_notch_cgpath(&gn.notch, -gn.box_x, -gn.box_y, false);

        self.glassShadowView.transform = CGAffineTransformIdentity;
        self.glassShadowView.bounds = localRect;
        self.glassShadowView.center = CGPointMake(gn.box_x + gn.box_w * 0.5, gn.box_y + gn.box_h * 0.5);
        self.glassShadowView.alpha = 1.0;
        self.glassShadowView.layer.shadowColor = [UIColor blackColor].CGColor;
        self.glassShadowView.layer.shadowOpacity = (float)(0.22 * gn.glass_alpha);
        self.glassShadowView.layer.shadowRadius = 10.0;
        self.glassShadowView.layer.shadowOffset = CGSizeMake(self.gestureSideRight ? -2.0 : 2.0, 1.5);
        self.glassShadowView.layer.shadowPath = closedLocalPath;
        self.glassShadowView.hidden = NO;

        self.glassView.frame = localRect;
        self.glassView.alpha = gn.glass_alpha;
        self.glassView.layer.cornerRadius = 0.0;
        self.glassView.clipsToBounds = NO;
        self.glassView.hidden = NO;

        if (self.glassMaskView && self.glassMaskShapeLayer) {
            self.glassMaskView.frame = localRect;
            self.glassMaskShapeLayer.frame = localRect;
            self.glassMaskShapeLayer.path = closedLocalPath;
        }

        if (self.glassSheenLayer) {
            self.glassSheenLayer.frame = localRect;
            self.glassSheenLayer.startPoint = CGPointMake(self.gestureSideRight ? 0.0 : 1.0, 0.5);
            self.glassSheenLayer.endPoint = CGPointMake(self.gestureSideRight ? 1.0 : 0.0, 0.5);
            self.glassSheenLayer.colors = @[
                (__bridge id)[UIColor colorWithWhite:1.0 alpha:gn.sheen_alpha].CGColor,
                (__bridge id)[UIColor colorWithWhite:1.0 alpha:0.04].CGColor
            ];
        }

        if (self.glassRimShapeLayer) {
            double rimA = darkMode ? (gn.rim_alpha * 0.80) : gn.rim_alpha;
            self.glassRimShapeLayer.frame = localRect;
            self.glassRimShapeLayer.path = openLocalPath;
            self.glassRimShapeLayer.fillColor = NULL;
            self.glassRimShapeLayer.lineCap = kCALineCapRound;
            self.glassRimShapeLayer.lineJoin = kCALineJoinRound;
            self.glassRimShapeLayer.lineWidth = 1.15;
            self.glassRimShapeLayer.strokeColor = [UIColor colorWithWhite:1.0 alpha:rimA].CGColor;
            self.glassRimShapeLayer.opacity = (float)gn.glass_alpha;
        }

        if (self.glassArrowLayer) {
            CGMutablePathRef arr = CGPathCreateMutable();
            CGPathMoveToPoint(arr, NULL, gn.notch.arrow_top.x - gn.box_x, gn.notch.arrow_top.y - gn.box_y);
            CGPathAddLineToPoint(arr, NULL, gn.notch.arrow_tip.x - gn.box_x, gn.notch.arrow_tip.y - gn.box_y);
            CGPathAddLineToPoint(arr, NULL, gn.notch.arrow_bot.x - gn.box_x, gn.notch.arrow_bot.y - gn.box_y);
            self.glassArrowLayer.frame = localRect;
            self.glassArrowLayer.path = arr;
            CGPathRelease(arr);
            self.glassArrowLayer.fillColor = NULL;
            self.glassArrowLayer.lineWidth = 2.4;
            self.glassArrowLayer.lineCap = kCALineCapRound;
            self.glassArrowLayer.lineJoin = kCALineJoinRound;
            self.glassArrowLayer.opacity = (float)(gn.notch.arrow_alpha * gn.glass_alpha);
            if (darkMode) {
                self.glassArrowLayer.strokeColor = [UIColor colorWithWhite:0.98 alpha:0.95].CGColor;
                self.glassArrowLayer.shadowColor = [UIColor blackColor].CGColor;
                self.glassArrowLayer.shadowOpacity = 0.28f;
                self.glassArrowLayer.shadowRadius = 2.0;
                self.glassArrowLayer.shadowOffset = CGSizeZero;
            } else {
                self.glassArrowLayer.strokeColor = [UIColor colorWithRed:0.10 green:0.12 blue:0.16 alpha:0.86].CGColor;
                self.glassArrowLayer.shadowColor = [UIColor whiteColor].CGColor;
                self.glassArrowLayer.shadowOpacity = 0.35f;
                self.glassArrowLayer.shadowRadius = 2.0;
                self.glassArrowLayer.shadowOffset = CGSizeZero;
            }
        }

        CGPathRelease(closedLocalPath);
        CGPathRelease(openLocalPath);
    } else if (self.prefVisualStyle == 1) {
        [self hideGlassNotchLayers];
        /* AOSP Material You floating capsule pill */
        struct rw_eb_pill_geom pg;
        rw_eb_pill_calc(b.size.width, b.size.height, self.gestureSideRight,
                        _ySpring.pos, progNorm, pop, &pg);

        CGRect rect = CGRectMake(pg.x, pg.y, pg.w, pg.h);
        CGPathRef pillPath = CGPathCreateWithRoundedRect(rect, pg.corner_radius, pg.corner_radius, NULL);
        self.bgLayer.path = pillPath;
        self.bgLayer.shadowPath = pillPath;
        CGPathRelease(pillPath);

        CGMutablePathRef arr = CGPathCreateMutable();
        CGPathMoveToPoint(arr, NULL, pg.arrow_top.x, pg.arrow_top.y);
        CGPathAddLineToPoint(arr, NULL, pg.arrow_tip.x, pg.arrow_tip.y);
        CGPathAddLineToPoint(arr, NULL, pg.arrow_bot.x, pg.arrow_bot.y);
        self.arrowLayer.path = arr;
        CGPathRelease(arr);

        float alpha = (float)pg.alpha;
        self.bgLayer.opacity = alpha;
        self.arrowLayer.opacity = alpha;
        if (darkMode) {
            self.bgLayer.fillColor = (pop > 0.5)
                ? [UIColor colorWithWhite:0.28 alpha:0.94].CGColor
                : [UIColor colorWithWhite:0.22 alpha:0.86].CGColor;
        } else {
            self.bgLayer.fillColor = (pop > 0.5)
                ? [UIColor colorWithRed:0.12 green:0.12 blue:0.13 alpha:0.92].CGColor
                : [UIColor colorWithWhite:0.08 alpha:0.80].CGColor;
        }
    } else {
        [self hideGlassNotchLayers];
        /* HyperOS / RedMagicOS classic dark curved edge notch */
        struct rw_eb_notch_geom ng;
        rw_eb_notch_bezier(b.size.width, b.size.height, self.gestureSideRight,
                           _ySpring.pos, d, progNorm, pop, &ng);

        CGPathRef p = eb_create_notch_cgpath(&ng, 0.0, 0.0, true);
        self.bgLayer.path = p;
        self.bgLayer.shadowPath = p;
        CGPathRelease(p);

        CGMutablePathRef arr = CGPathCreateMutable();
        CGPathMoveToPoint(arr, NULL, ng.arrow_top.x, ng.arrow_top.y);
        CGPathAddLineToPoint(arr, NULL, ng.arrow_tip.x, ng.arrow_tip.y);
        CGPathAddLineToPoint(arr, NULL, ng.arrow_bot.x, ng.arrow_bot.y);
        self.arrowLayer.path = arr;
        CGPathRelease(arr);

        float bgAlpha = (float)rw_eb_clamp_d(d / 10.0, 0.0, 1.0);
        self.bgLayer.opacity = bgAlpha;
        self.arrowLayer.opacity = (float)ng.arrow_alpha;
        if (darkMode) {
            self.bgLayer.fillColor = (pop > 0.5)
                ? [UIColor colorWithWhite:0.26 alpha:0.92].CGColor
                : [UIColor colorWithWhite:0.20 alpha:0.84].CGColor;
        } else {
            self.bgLayer.fillColor = (pop > 0.5)
                ? [UIColor colorWithWhite:0.06 alpha:0.90].CGColor
                : [UIColor colorWithWhite:0.08 alpha:0.78].CGColor;
        }
    }

    [CATransaction commit];
}

- (void)onDisplayLink:(CADisplayLink *)link
{
    CFTimeInterval now = link.timestamp;
    double dt = (self.lastTickTs > 0.0) ? (now - self.lastTickTs) : (1.0 / 120.0);
    self.lastTickTs = now;

    BOOL s1 = rw_eb_spring_step(&_depthSpring, dt);
    BOOL s2 = rw_eb_spring_step(&_ySpring, dt);
    BOOL s3 = rw_eb_spring_step(&_armSpring, dt);

    [self renderCurrentFrame];

    if (!self.gestureActive && s1 && s2 && s3 && _depthSpring.pos < 0.05) {
        self.displayLink.paused = YES;
        self.lastTickTs = 0.0;
        if (self.toastLabel.hidden) {
            self.window.hidden = YES;
        }
    }
}

@end

__attribute__((constructor))
static void
rw_edgeback_entry(void)
{
    @autoreleasepool {
        NSString *bid = [[NSBundle mainBundle] bundleIdentifier];
        if (![bid isEqualToString:@"com.apple.springboard"]) {
            return;
        }
        g_eb_debug = (access(kDebugFlag, F_OK) == 0);
        dispatch_async(dispatch_get_main_queue(), ^{
            [[RWEdgeBackManager sharedManager] start];
        });
    }
}
