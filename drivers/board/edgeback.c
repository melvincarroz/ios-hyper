/*
 * redwood_edgeback.c -- In-kernel NX789J Android-style global edge-back gesture engine.
 *
 * Exposes /dev/redwood-edgeback (UI event stream + ioctl config/context/stats/test-synth)
 * and intercepts raw touchscreen samples inside redwood_input.c before they hit backboardd.
 *
 * Hard kernel safety guarantees:
 *   - Zero floating-point / NEON instructions (FP_ARITH=0), zero ___udivti3.
 *   - Zero dynamic heap allocations, zero idle polling timers (only on-demand one-shot thread_calls).
 *   - Fail-open: when disabled, screen-off, locked, or UI detached, touches pass straight through.
 *   - Strict unidirectional lock order: eb_lock -> touch_lock (leaf), never inverted.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/board/redwood_edgeback.h>
#include <sys/board/input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>

#include "redwood_edgeback_core.h"

#define RW_EB_UI_RING_CAP       64u

static LCK_GRP_DECLARE(eb_lck_grp, "redwood-edgeback");
static LCK_MTX_DECLARE(eb_lock, &eb_lck_grp);

static struct rw_eb_machine g_eb;
static bool g_eb_ready;

static struct rw_edgeback_ui_event g_eb_ui_ring[RW_EB_UI_RING_CAP];
static uint32_t g_eb_ui_head;
static uint32_t g_eb_ui_tail;

static thread_call_t g_eb_pending_call;
static thread_call_t g_eb_synth_call;

static uint64_t
eb_now_us(void)
{
	uint64_t ns = 0ULL;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_USEC;
}

static uint64_t
eb_mach_to_us(uint64_t t_mach)
{
	uint64_t ns = 0ULL;

	absolutetime_to_nanoseconds(t_mach, &ns);
	return ns / NSEC_PER_USEC;
}

static bool
eb_caller_is_springboard(void)
{
	char pname[32] = "";
	uid_t uid = kauth_cred_getuid(kauth_cred_get());

	if (uid != 0u && uid != 501u) {
		return false;
	}
	proc_selfname(pname, sizeof(pname));
	return strcmp(pname, "SpringBoard") == 0;
}

static bool
eb_caller_allowed(void)
{
	if (suser(kauth_cred_get(), NULL) == 0) {
		return true;
	}
	return eb_caller_is_springboard();
}

/* Must be called with eb_lock held. */
static void
eb_ring_push_locked(const struct rw_edgeback_ui_event *ev)
{
	if (g_eb_ui_tail - g_eb_ui_head == RW_EB_UI_RING_CAP) {
		g_eb_ui_head++;
		g_eb.stats.ui_events_dropped++;
	}
	g_eb_ui_ring[g_eb_ui_tail++ % RW_EB_UI_RING_CAP] = *ev;
}

/* Must be called with eb_lock held. Injects touch records in strict FIFO order and arms/cancels timers. */
static void
eb_inject_actions_locked(const struct rw_eb_actions *act, const struct rw_eb_sample *tail_passthrough)
{
	uint64_t deadline;
	uint32_t i;

	if (act->ui_evt_count > 0u) {
		for (i = 0u; i < act->ui_evt_count; i++) {
			eb_ring_push_locked(&act->ui_evts[i]);
		}
	}
	if (act->emit_synth_abort_up) {
		hakios_touch_inject_stamped(act->synth_abort_up.type,
		    act->synth_abort_up.finger, act->synth_abort_up.x,
		    act->synth_abort_up.y, act->synth_abort_up.time_mach);
	}
	for (i = 0u; i < act->flush_count; i++) {
		hakios_touch_inject_stamped(act->flush_buf[i].type,
		    act->flush_buf[i].finger, act->flush_buf[i].x,
		    act->flush_buf[i].y, act->flush_buf[i].time_mach);
	}
	if (tail_passthrough != NULL) {
		hakios_touch_inject_stamped(tail_passthrough->type,
		    tail_passthrough->finger, tail_passthrough->x,
		    tail_passthrough->y, tail_passthrough->time_mach);
	}
	if (act->has_synth_sample) {
		hakios_touch_inject_stamped(act->synth_sample.type,
		    act->synth_sample.finger, act->synth_sample.x,
		    act->synth_sample.y, act->synth_sample.time_mach);
	}
	if (act->cancel_pending_timer && g_eb_pending_call != NULL) {
		(void)thread_call_cancel(g_eb_pending_call);
	}
	if (act->arm_pending_timer && g_eb_pending_call != NULL) {
		clock_interval_to_deadline(act->pending_timer_ms, NSEC_PER_MSEC, &deadline);
		(void)thread_call_enter1_delayed(g_eb_pending_call,
		    (thread_call_param_t)(uintptr_t)act->pending_timer_gen, deadline);
	}
	if (act->cancel_synth_timer && g_eb_synth_call != NULL) {
		(void)thread_call_cancel(g_eb_synth_call);
	}
	if (act->arm_synth_timer && g_eb_synth_call != NULL) {
		clock_interval_to_deadline(act->synth_timer_ms, NSEC_PER_MSEC, &deadline);
		(void)thread_call_enter1_delayed(g_eb_synth_call,
		    (thread_call_param_t)(uintptr_t)act->synth_timer_gen, deadline);
	}
}

/* Must be called AFTER releasing eb_lock. */
static void
eb_finish_actions_unlocked(const struct rw_eb_actions *act)
{
	(void)act;
	if (act->ui_evt_count > 0u) {
		wakeup(&g_eb_ui_ring);
	}
}

static void
eb_pending_timeout_cb(__unused thread_call_param_t p0, thread_call_param_t p1)
{
	struct rw_eb_actions act;
	uint32_t gen = (uint32_t)(uintptr_t)p1;

	lck_mtx_lock(&eb_lock);
	rw_eb_step_pending_timeout(&g_eb, gen, eb_now_us(), &act);
	eb_inject_actions_locked(&act, NULL);
	lck_mtx_unlock(&eb_lock);
	eb_finish_actions_unlocked(&act);
}

static void
eb_synth_tick_cb(__unused thread_call_param_t p0, thread_call_param_t p1)
{
	struct rw_eb_actions act;
	uint64_t now_mach = mach_absolute_time();
	uint32_t gen = (uint32_t)(uintptr_t)p1;

	lck_mtx_lock(&eb_lock);
	rw_eb_step_synth_tick(&g_eb, gen, now_mach, &act);
	eb_inject_actions_locked(&act, NULL);
	lck_mtx_unlock(&eb_lock);
	eb_finish_actions_unlocked(&act);
}

bool
redwood_edgeback_filter(uint32_t type, uint32_t finger, uint32_t x, uint32_t y,
    uint64_t time_mach, bool from_driver)
{
	struct rw_eb_actions act;
	struct rw_eb_sample incoming;
	bool panel_off = false;
	bool saved_panel_flag;
	bool handled;

	if (!g_eb_ready) {
		return false;
	}
	if (type < REDWOOD_TOUCH_DOWN || type > REDWOOD_TOUCH_UP) {
		return false;
	}

	lck_mtx_lock(&eb_lock);
	saved_panel_flag = ((g_eb.ctx.flags & RW_EB_CTX_SCREEN_OFF) != 0u);
	if (panel_off) {
		g_eb.ctx.flags |= RW_EB_CTX_SCREEN_OFF;
	}

	rw_eb_step_touch(&g_eb, type, finger, x, y, time_mach,
	    eb_mach_to_us(time_mach), from_driver, &act);

	if (panel_off && !saved_panel_flag) {
		g_eb.ctx.flags &= ~RW_EB_CTX_SCREEN_OFF;
	}

	if (!act.consumed && (act.flush_count > 0u || act.emit_synth_abort_up)) {
		/* Preserve strict FIFO ordering between flushed pending events and this sample */
		incoming.time_mach = time_mach;
		incoming.type = type;
		incoming.finger = finger;
		incoming.x = x > 65535u ? 65535u : x;
		incoming.y = y > 65535u ? 65535u : y;
		eb_inject_actions_locked(&act, &incoming);
		handled = true;
	} else {
		eb_inject_actions_locked(&act, NULL);
		handled = act.consumed;
	}
	lck_mtx_unlock(&eb_lock);

	eb_finish_actions_unlocked(&act);
	return handled;
}

static int
eb_open(__unused dev_t dev, int flags, __unused int devtype, __unused struct proc *p)
{
	bool is_sb;

	if (!eb_caller_allowed()) {
		return EPERM;
	}
	is_sb = eb_caller_is_springboard();
	if (is_sb && (flags & FREAD) != 0) {
		lck_mtx_lock(&eb_lock);
		g_eb_ui_head = g_eb_ui_tail;
		g_eb.ui_attached = true;
		lck_mtx_unlock(&eb_lock);
	}
	return 0;
}

static int
eb_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	struct rw_eb_actions act;
	bool detached = false;

	/* XNU calls d_close only on the final open reference to the device: guarantee fail-open detach. */
	lck_mtx_lock(&eb_lock);
	if (g_eb.ui_attached) {
		rw_eb_set_ui_attached(&g_eb, false, eb_now_us(), &act);
		eb_inject_actions_locked(&act, NULL);
		detached = true;
	}
	lck_mtx_unlock(&eb_lock);
	if (detached) {
		eb_finish_actions_unlocked(&act);
	}
	return 0;
}

static int
eb_read(__unused dev_t dev, struct uio *uio, int ioflag)
{
	struct rw_edgeback_ui_event ev;
	int error = 0;
	int moved = 0;

	if (!eb_caller_allowed()) {
		return EPERM;
	}
	if (uio_resid(uio) < (user_ssize_t)sizeof(ev)) {
		return EINVAL;
	}

	lck_mtx_lock(&eb_lock);
	if (!g_eb.ui_attached && eb_caller_is_springboard()) {
		g_eb.ui_attached = true;
	}
	while (g_eb_ui_head == g_eb_ui_tail) {
		if ((ioflag & IO_NDELAY) != 0) {
			lck_mtx_unlock(&eb_lock);
			return EWOULDBLOCK;
		}
		error = msleep(&g_eb_ui_ring, &eb_lock, PZERO | PCATCH, "rw-edgeback", NULL);
		if (error != 0) {
			lck_mtx_unlock(&eb_lock);
			return error;
		}
	}
	while (g_eb_ui_head != g_eb_ui_tail && uio_resid(uio) >= (user_ssize_t)sizeof(ev)) {
		ev = g_eb_ui_ring[g_eb_ui_head++ % RW_EB_UI_RING_CAP];
		lck_mtx_unlock(&eb_lock);
		error = uiomove((caddr_t)&ev, (int)sizeof(ev), uio);
		lck_mtx_lock(&eb_lock);
		if (error != 0) {
			break;
		}
		moved++;
	}
	lck_mtx_unlock(&eb_lock);
	return (moved > 0) ? 0 : error;
}

static int
eb_ioctl(__unused dev_t dev, u_long cmd, caddr_t data, int fflag, __unused struct proc *p)
{
	struct rw_eb_actions act;
	int rc = 0;
	bool have_act = false;

	if (!eb_caller_allowed()) {
		return EPERM;
	}
	rw_eb_actions_reset(&act);

	switch (cmd) {
	case RW_EB_IOC_SET_CONFIG: {
		struct rw_edgeback_config cfg_in;
		if ((fflag & FWRITE) == 0) {
			return EPERM;
		}
		memcpy(&cfg_in, data, sizeof(cfg_in));
		if (cfg_in.version != RW_EB_ABI_VERSION) {
			return EINVAL;
		}
		lck_mtx_lock(&eb_lock);
		rw_eb_set_config(&g_eb, &cfg_in, mach_absolute_time(), eb_now_us(), &act);
		eb_inject_actions_locked(&act, NULL);
		have_act = true;
		lck_mtx_unlock(&eb_lock);
		break;
	}
	case RW_EB_IOC_GET_CONFIG:
		lck_mtx_lock(&eb_lock);
		memcpy(data, &g_eb.cfg, sizeof(g_eb.cfg));
		lck_mtx_unlock(&eb_lock);
		break;
	case RW_EB_IOC_SET_CONTEXT: {
		struct rw_edgeback_context ctx_in;
		if ((fflag & FWRITE) == 0) {
			return EPERM;
		}
		memcpy(&ctx_in, data, sizeof(ctx_in));
		if (ctx_in.version != RW_EB_ABI_VERSION) {
			return EINVAL;
		}
		lck_mtx_lock(&eb_lock);
		rw_eb_set_context(&g_eb, &ctx_in, mach_absolute_time(), eb_now_us(), &act);
		eb_inject_actions_locked(&act, NULL);
		have_act = true;
		lck_mtx_unlock(&eb_lock);
		break;
	}
	case RW_EB_IOC_GET_STATS: {
		struct rw_edgeback_stats st;
		lck_mtx_lock(&eb_lock);
		st = g_eb.stats;
		st.enabled = g_eb.cfg.enabled;
		st.ui_attached = g_eb.ui_attached ? 1u : 0u;
		st.context_flags = g_eb.ctx.flags;
		st.orientation = g_eb.ctx.orientation;
		st.state = g_eb.state;
		st.synth_active = g_eb.synth_active ? 1u : 0u;
		lck_mtx_unlock(&eb_lock);
		memcpy(data, &st, sizeof(st));
		break;
	}
	case RW_EB_IOC_TEST_SYNTH: {
		struct rw_edgeback_synth_req req;
		if ((fflag & FWRITE) == 0) {
			return EPERM;
		}
		memcpy(&req, data, sizeof(req));
		lck_mtx_lock(&eb_lock);
		rw_eb_request_test_synth(&g_eb, &req, mach_absolute_time(), &act);
		eb_inject_actions_locked(&act, NULL);
		have_act = true;
		lck_mtx_unlock(&eb_lock);
		break;
	}
	default:
		rc = ENOTTY;
		break;
	}

	if (have_act) {
		eb_finish_actions_unlocked(&act);
	}
	return rc;
}

static const struct cdevsw eb_cdevsw = {
	.d_open = eb_open,
	.d_close = eb_close,
	.d_read = eb_read,
	.d_write = eno_rdwrt,
	.d_ioctl = eb_ioctl,
	.d_stop = eno_stop,
	.d_reset = eno_reset,
	.d_select = eno_select,
	.d_mmap = eno_mmap,
	.d_strategy = eno_strat,
	.d_type = 0
};

static int
sysctl_nx789j_edgeback_enable(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	struct rw_eb_actions act;
	int val;
	int err;
	bool have_act = false;

	lck_mtx_lock(&eb_lock);
	val = (int)g_eb.cfg.enabled;
	lck_mtx_unlock(&eb_lock);

	err = sysctl_handle_int(oidp, &val, 0, req);
	if (err != 0 || req->newptr == USER_ADDR_NULL) {
		return err;
	}
	if (!eb_caller_allowed()) {
		return EPERM;
	}

	lck_mtx_lock(&eb_lock);
	{
		struct rw_edgeback_config cfg = g_eb.cfg;
		cfg.enabled = (val != 0) ? 1u : 0u;
		rw_eb_set_config(&g_eb, &cfg, mach_absolute_time(), eb_now_us(), &act);
		eb_inject_actions_locked(&act, NULL);
		have_act = true;
	}
	lck_mtx_unlock(&eb_lock);

	if (have_act) {
		eb_finish_actions_unlocked(&act);
	}
	return 0;
}

SYSCTL_PROC(_hw, OID_AUTO, nx789j_edgeback_enable,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_nx789j_edgeback_enable, "I",
    "Enable/disable NX789J Android-style edge-back gesture interception");

static int
sysctl_nx789j_edgeback_stats(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char buf[384];
	struct rw_edgeback_stats st;

	lck_mtx_lock(&eb_lock);
	st = g_eb.stats;
	st.enabled = g_eb.cfg.enabled;
	st.ui_attached = g_eb.ui_attached ? 1u : 0u;
	st.context_flags = g_eb.ctx.flags;
	st.orientation = g_eb.ctx.orientation;
	st.state = g_eb.state;
	st.synth_active = g_eb.synth_active ? 1u : 0u;
	lck_mtx_unlock(&eb_lock);

	snprintf(buf, sizeof(buf),
	    "en=%u ui=%u ori=%u ctx=0x%x st=%u synth_act=%u touches=%u cand=%u "
	    "tap=%u vert=%u out=%u to=%u mt=%u start=%u arm=%u unarm=%u "
	    "commit=%u flick=%u cancel=%u lhint=%u lconf=%u synth=%u sabort=%u "
	    "bypass=%u uievt=%u uidrop=%u haptics=%u",
	    st.enabled, st.ui_attached, st.orientation, st.context_flags, st.state, st.synth_active,
	    st.touches_seen, st.edge_candidates,
	    st.flushed_tap, st.flushed_vertical, st.flushed_outward, st.flushed_timeout, st.flushed_multitouch,
	    st.gestures_started, st.gestures_armed, st.gestures_unarmed,
	    st.commits, st.commits_flick, st.cancels, st.landscape_hints, st.landscape_confirms,
	    st.synth_started, st.synth_aborted, st.context_bypasses,
	    st.ui_events_emitted, st.ui_events_dropped, st.haptics_fired);
	return sysctl_handle_string(oidp, buf, sizeof(buf), req);
}

SYSCTL_PROC(_hw, OID_AUTO, nx789j_edgeback_stats,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, sysctl_nx789j_edgeback_stats, "A",
    "NX789J edge-back gesture diagnostics");

void
redwood_edgeback_init(void)
{
	int major;

	lck_mtx_lock(&eb_lock);
	if (g_eb_ready) {
		lck_mtx_unlock(&eb_lock);
		return;
	}
	rw_eb_machine_init(&g_eb, false);
	g_eb_ui_head = 0u;
	g_eb_ui_tail = 0u;
	g_eb_pending_call = thread_call_allocate(eb_pending_timeout_cb, NULL);
	g_eb_synth_call = thread_call_allocate(eb_synth_tick_cb, NULL);

	major = cdevsw_add(-1, &eb_cdevsw);
	if (major < 0 ||
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666,
	        "redwood-edgeback") == NULL) {
		printf("redwood-edgeback: cannot create /dev/redwood-edgeback\n");
	} else {
		g_eb_ready = true;
		printf("redwood-edgeback: /dev/redwood-edgeback ready (fail-open until SpringBoard UI attaches)\n");
	}
	lck_mtx_unlock(&eb_lock);
}
