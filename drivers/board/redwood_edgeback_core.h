/*
 * redwood_edgeback_core.h -- Pure-integer AOSP-grade edge-back gesture state machine.
 *
 * Strictly zero floating-point / NEON arithmetic (FP_ARITH=0) and zero 128-bit division
 * (0 ___udivti3). Dual-compiled in XNU (redwood_edgeback.c) and host ASan+LSan+UBSan tests.
 */
#ifndef _BSD_DEV_REDWOOD_EDGEBACK_CORE_H_
#define _BSD_DEV_REDWOOD_EDGEBACK_CORE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/board/redwood_edgeback.h>
#include <sys/board/input.h>
#ifndef REDWOOD_TOUCH_DOWN
#define REDWOOD_TOUCH_DOWN HAKIOS_TOUCH_DOWN
#define REDWOOD_TOUCH_MOVE HAKIOS_TOUCH_MOVE
#define REDWOOD_TOUCH_UP   HAKIOS_TOUCH_UP
#endif

/* NX789J physical panel dimensions (1216 x 2688 @ 3x = 405.33 x 896 pt) */
#define RW_EB_PHYS_W                    1216u
#define RW_EB_PHYS_H                    2688u
#define RW_EB_PX_PER_PT                 3u

#define RW_EB_MAX_HW_FINGERS            10u
#define RW_EB_SYNTH_FINGER              9u
#define RW_EB_PENDING_BUF_CAP           32u
#define RW_EB_VEL_RING_CAP              32u
#define RW_EB_SYNTH_STEPS               10u
#define RW_EB_SYNTH_STEP_MS             8u
#define RW_EB_SYNTH_UP_DELAY_MS         4u
#define RW_EB_HAPTIC_COOLDOWN_US        120000ULL
#define RW_EB_UI_UPDATE_MIN_US          6000ULL

struct rw_eb_vel_sample {
	uint64_t time_us;
	int32_t  dx_in_px;
};

struct rw_eb_sample {
	uint64_t time_mach;
	uint32_t type;
	uint32_t finger;
	uint32_t x;
	uint32_t y;
};

struct rw_eb_actions {
	bool     consumed;
	uint32_t flush_count;

	uint32_t ui_evt_count;
	struct rw_edgeback_ui_event ui_evts[2];

	uint32_t haptic_peak;

	bool     arm_pending_timer;
	uint32_t pending_timer_ms;
	uint32_t pending_timer_gen;
	bool     cancel_pending_timer;

	bool     has_synth_sample;
	struct rw_eb_sample synth_sample;
	bool     arm_synth_timer;
	uint32_t synth_timer_ms;
	uint32_t synth_timer_gen;
	bool     cancel_synth_timer;

	bool     emit_synth_abort_up;
	struct rw_eb_sample synth_abort_up;

	/* Kept last so 480Hz hot paths reset only control fields via offsetof() */
	struct rw_eb_sample flush_buf[RW_EB_PENDING_BUF_CAP + 2u];
};

static inline void
rw_eb_actions_reset(struct rw_eb_actions *act)
{
	memset(act, 0, offsetof(struct rw_eb_actions, flush_buf));
}

struct rw_eb_machine {
	struct rw_edgeback_config cfg;
	struct rw_edgeback_context ctx;
	struct rw_edgeback_stats stats;

	bool     ui_attached;
	bool     allow_headless;
	uint32_t state;
	uint32_t hw_down_mask;

	uint32_t active_finger;
	uint8_t  active_side;                   /* RW_EB_EDGE_LEFT or RW_EB_EDGE_RIGHT */
	uint8_t  active_orient;
	uint16_t pad0;

	int32_t  down_ui_x;
	int32_t  down_ui_y;
	int32_t  cur_ui_x;
	int32_t  cur_ui_y;
	uint32_t active_ui_w;
	uint32_t active_ui_h;
	uint64_t down_us;
	uint64_t last_ui_evt_us;
	uint64_t last_haptic_us;
	bool     armed_haptic_sent;

	uint32_t pending_len;
	struct rw_eb_sample pending_buf[RW_EB_PENDING_BUF_CAP];

	uint32_t vel_count;
	uint32_t vel_head;
	struct rw_eb_vel_sample vel_ring[RW_EB_VEL_RING_CAP];

	bool     landscape_armed;
	uint64_t landscape_armed_us;

	bool     synth_active;
	uint32_t synth_orient;
	uint32_t synth_step;
	uint32_t synth_y_px;
	uint32_t synth_end_px;
	uint32_t synth_last_x;
	uint32_t synth_last_y;

	uint32_t ui_seq;
	uint32_t pending_gen;
	uint32_t synth_gen;
};

static inline uint32_t
rw_eb_clamp_u32(uint32_t v, uint32_t lo, uint32_t hi)
{
	if (v < lo) {
		return lo;
	}
	if (v > hi) {
		return hi;
	}
	return v;
}

static inline int32_t
rw_eb_clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
	if (v < lo) {
		return lo;
	}
	if (v > hi) {
		return hi;
	}
	return v;
}

static inline bool
rw_eb_orient_is_valid(uint32_t orient)
{
	return orient >= RW_EB_ORIENT_PORTRAIT && orient <= RW_EB_ORIENT_LANDSCAPE_LEFT;
}

static inline bool
rw_eb_orient_is_landscape(uint32_t orient)
{
	return orient == RW_EB_ORIENT_LANDSCAPE_RIGHT || orient == RW_EB_ORIENT_LANDSCAPE_LEFT;
}

static inline uint32_t
rw_eb_haptic_peak_for_strength(uint32_t strength)
{
	switch (strength) {
	case RW_EB_HAPTIC_LIGHT:
		return 15000u;
	case RW_EB_HAPTIC_MEDIUM:
		return 21000u;
	case RW_EB_HAPTIC_CRISP:
		return 27000u;
	default:
		return 0u;
	}
}

static inline struct rw_edgeback_config
rw_eb_config_default(void)
{
	struct rw_edgeback_config c;

	memset(&c, 0, sizeof(c));
	c.version = RW_EB_ABI_VERSION;
	c.enabled = 1u;
	c.edge_mask = RW_EB_EDGE_RIGHT;
	c.edge_width_pt = 22u;
	c.slop_pt = 10u;
	c.arm_dist_pt = 34u;
	c.cancel_hyst_pt = 12u;
	c.top_exclude_permille = 140u;
	c.bottom_exclude_permille = 120u;
	c.kb_bottom_exclude_permille = 420u;
	c.avoid_keyboard = 1u;
	c.landscape_mode = RW_EB_LANDSCAPE_DOUBLE_SWIPE;
	c.disable_on_home = 1u;
	c.haptic_strength = RW_EB_HAPTIC_MEDIUM;
	c.pending_timeout_ms = 95u;
	c.double_swipe_window_ms = 2000u;
	c.accept_synth_input = 0u;
	return c;
}

static inline void
rw_eb_config_sanitize(struct rw_edgeback_config *c)
{
	if (c == NULL) {
		return;
	}
	c->version = RW_EB_ABI_VERSION;
	c->enabled = (c->enabled != 0u) ? 1u : 0u;
	c->edge_mask &= RW_EB_EDGE_BOTH;
	c->edge_width_pt = rw_eb_clamp_u32(c->edge_width_pt, 12u, 40u);
	c->slop_pt = rw_eb_clamp_u32(c->slop_pt, 5u, 20u);
	c->arm_dist_pt = rw_eb_clamp_u32(c->arm_dist_pt, 18u, 64u);
	if (c->arm_dist_pt < c->slop_pt + 8u) {
		c->arm_dist_pt = c->slop_pt + 8u;
	}
	c->cancel_hyst_pt = rw_eb_clamp_u32(c->cancel_hyst_pt, 4u, 24u);
	if (c->cancel_hyst_pt > c->arm_dist_pt - 6u) {
		c->cancel_hyst_pt = c->arm_dist_pt - 6u;
	}
	c->top_exclude_permille = rw_eb_clamp_u32(c->top_exclude_permille, 50u, 400u);
	c->bottom_exclude_permille = rw_eb_clamp_u32(c->bottom_exclude_permille, 40u, 400u);
	c->kb_bottom_exclude_permille = rw_eb_clamp_u32(c->kb_bottom_exclude_permille, 250u, 600u);
	c->avoid_keyboard = (c->avoid_keyboard != 0u) ? 1u : 0u;
	if (c->landscape_mode > RW_EB_LANDSCAPE_IMMEDIATE) {
		c->landscape_mode = RW_EB_LANDSCAPE_DOUBLE_SWIPE;
	}
	c->disable_on_home = (c->disable_on_home != 0u) ? 1u : 0u;
	if (c->haptic_strength > RW_EB_HAPTIC_CRISP) {
		c->haptic_strength = RW_EB_HAPTIC_MEDIUM;
	}
	c->pending_timeout_ms = rw_eb_clamp_u32(c->pending_timeout_ms, 40u, 180u);
	c->double_swipe_window_ms = rw_eb_clamp_u32(c->double_swipe_window_ms, 800u, 4000u);
	c->accept_synth_input = (c->accept_synth_input != 0u) ? 1u : 0u;
	c->reserved = 0u;
}

static inline void
rw_eb_context_sanitize(struct rw_edgeback_context *ctx)
{
	if (ctx == NULL) {
		return;
	}
	ctx->version = RW_EB_ABI_VERSION;
	if (!rw_eb_orient_is_valid(ctx->orientation)) {
		ctx->orientation = RW_EB_ORIENT_PORTRAIT;
	}
	ctx->flags &= (RW_EB_CTX_SCREEN_OFF | RW_EB_CTX_LOCKED | RW_EB_CTX_HOME_SCREEN |
	    RW_EB_CTX_OVERLAY_OPEN | RW_EB_CTX_APP_EXCLUDED | RW_EB_CTX_KEYBOARD_UP);
	ctx->reserved = 0u;
}

/* Convert /dev/redwood-touch normalized 0..65535 portrait coords to logical UI pixels */
static inline void
rw_eb_norm_to_ui(uint32_t orient, uint32_t norm_x, uint32_t norm_y,
    int32_t *ui_x_out, int32_t *ui_y_out, uint32_t *ui_w_out, uint32_t *ui_h_out)
{
	uint32_t nx = (norm_x > 65535u) ? 65535u : norm_x;
	uint32_t ny = (norm_y > 65535u) ? 65535u : norm_y;
	uint32_t px_x = (nx * (RW_EB_PHYS_W - 1u) + 32767u) / 65535u;
	uint32_t px_y = (ny * (RW_EB_PHYS_H - 1u) + 32767u) / 65535u;
	uint32_t ui_w = RW_EB_PHYS_W;
	uint32_t ui_h = RW_EB_PHYS_H;
	int32_t ux = (int32_t)px_x;
	int32_t uy = (int32_t)px_y;

	switch (orient) {
	case RW_EB_ORIENT_UPSIDE_DOWN:
		ux = (int32_t)((RW_EB_PHYS_W - 1u) - px_x);
		uy = (int32_t)((RW_EB_PHYS_H - 1u) - px_y);
		break;
	case RW_EB_ORIENT_LANDSCAPE_RIGHT:
		ui_w = RW_EB_PHYS_H;
		ui_h = RW_EB_PHYS_W;
		ux = (int32_t)px_y;
		uy = (int32_t)((RW_EB_PHYS_W - 1u) - px_x);
		break;
	case RW_EB_ORIENT_LANDSCAPE_LEFT:
		ui_w = RW_EB_PHYS_H;
		ui_h = RW_EB_PHYS_W;
		ux = (int32_t)((RW_EB_PHYS_H - 1u) - px_y);
		uy = (int32_t)px_x;
		break;
	case RW_EB_ORIENT_PORTRAIT:
	default:
		break;
	}

	if (ui_x_out != NULL) {
		*ui_x_out = ux;
	}
	if (ui_y_out != NULL) {
		*ui_y_out = uy;
	}
	if (ui_w_out != NULL) {
		*ui_w_out = ui_w;
	}
	if (ui_h_out != NULL) {
		*ui_h_out = ui_h;
	}
}

/* Convert logical UI pixels in the given orientation back to 0..65535 portrait panel coords */
static inline void
rw_eb_ui_to_norm(uint32_t orient, uint32_t ui_x, uint32_t ui_y,
    uint32_t *norm_x_out, uint32_t *norm_y_out)
{
	uint32_t ui_w = rw_eb_orient_is_landscape(orient) ? RW_EB_PHYS_H : RW_EB_PHYS_W;
	uint32_t ui_h = rw_eb_orient_is_landscape(orient) ? RW_EB_PHYS_W : RW_EB_PHYS_H;
	uint32_t cx = rw_eb_clamp_u32(ui_x, 0u, ui_w - 1u);
	uint32_t cy = rw_eb_clamp_u32(ui_y, 0u, ui_h - 1u);
	uint32_t px_x = cx;
	uint32_t px_y = cy;

	switch (orient) {
	case RW_EB_ORIENT_UPSIDE_DOWN:
		px_x = (RW_EB_PHYS_W - 1u) - cx;
		px_y = (RW_EB_PHYS_H - 1u) - cy;
		break;
	case RW_EB_ORIENT_LANDSCAPE_RIGHT:
		px_x = (RW_EB_PHYS_W - 1u) - cy;
		px_y = cx;
		break;
	case RW_EB_ORIENT_LANDSCAPE_LEFT:
		px_x = cy;
		px_y = (RW_EB_PHYS_H - 1u) - cx;
		break;
	case RW_EB_ORIENT_PORTRAIT:
	default:
		break;
	}

	if (norm_x_out != NULL) {
		*norm_x_out = (px_x * 65535u + (RW_EB_PHYS_W - 1u) / 2u) / (RW_EB_PHYS_W - 1u);
	}
	if (norm_y_out != NULL) {
		*norm_y_out = (px_y * 65535u + (RW_EB_PHYS_H - 1u) / 2u) / (RW_EB_PHYS_H - 1u);
	}
}

static inline void
rw_eb_machine_init(struct rw_eb_machine *m, bool allow_headless)
{
	memset(m, 0, sizeof(*m));
	m->cfg = rw_eb_config_default();
	m->ctx.version = RW_EB_ABI_VERSION;
	m->ctx.orientation = RW_EB_ORIENT_PORTRAIT;
	m->allow_headless = allow_headless;
	m->state = RW_EB_STATE_IDLE;
}

static inline void
rw_eb_emit_ui_evt(struct rw_eb_machine *m, struct rw_eb_actions *act, uint64_t now_us,
    uint8_t kind, bool armed, int32_t dx_in_px, uint32_t flags, bool throttle_update)
{
	struct rw_edgeback_ui_event *ev;
	uint32_t arm_px;
	uint32_t prog;
	uint32_t y_pm;
	uint32_t sy_pm;
	int32_t clamped_dx;

	if (act->ui_evt_count >= 2u) {
		return;
	}
	if (throttle_update && kind == RW_EB_EVT_UPDATE &&
	    now_us >= m->last_ui_evt_us &&
	    (now_us - m->last_ui_evt_us) < RW_EB_UI_UPDATE_MIN_US) {
		return;
	}
	if (!m->ui_attached && !m->allow_headless) {
		return;
	}

	arm_px = m->cfg.arm_dist_pt * RW_EB_PX_PER_PT;
	if (arm_px == 0u) {
		arm_px = 1u;
	}
	clamped_dx = (dx_in_px < 0) ? 0 : dx_in_px;
	prog = ((uint32_t)clamped_dx * 1000u) / arm_px;
	if (prog > 1500u) {
		prog = 1500u;
	}

	if (m->active_ui_h > 1u) {
		uint32_t cy = (uint32_t)rw_eb_clamp_i32(m->cur_ui_y, 0, (int32_t)(m->active_ui_h - 1u));
		uint32_t sy = (uint32_t)rw_eb_clamp_i32(m->down_ui_y, 0, (int32_t)(m->active_ui_h - 1u));
		y_pm = (cy * 1000u) / (m->active_ui_h - 1u);
		sy_pm = (sy * 1000u) / (m->active_ui_h - 1u);
	} else {
		y_pm = 500u;
		sy_pm = 500u;
	}

	ev = &act->ui_evts[act->ui_evt_count++];
	memset(ev, 0, sizeof(*ev));
	ev->time_ns = now_us * 1000ULL;
	ev->seq = ++m->ui_seq;
	ev->kind = kind;
	ev->side = m->active_side;
	ev->orientation = m->active_orient;
	ev->armed = armed ? 1u : 0u;
	ev->progress_permille = (uint16_t)prog;
	ev->ui_y_permille = (uint16_t)y_pm;
	ev->pull_pt_x10 = (uint16_t)rw_eb_clamp_u32(((uint32_t)clamped_dx * 10u) / RW_EB_PX_PER_PT, 0u, 65000u);
	ev->ui_start_y_permille = (uint16_t)sy_pm;
	ev->flags = flags;

	m->last_ui_evt_us = now_us;
	m->stats.ui_events_emitted++;
}

static inline void
rw_eb_maybe_fire_haptic(struct rw_eb_machine *m, struct rw_eb_actions *act, uint64_t now_us,
    uint32_t override_peak)
{
	uint32_t peak = (override_peak != 0u) ? override_peak : rw_eb_haptic_peak_for_strength(m->cfg.haptic_strength);

	if (peak == 0u || m->cfg.haptic_strength == RW_EB_HAPTIC_OFF) {
		return;
	}
	if (m->last_haptic_us != 0ULL && now_us >= m->last_haptic_us &&
	    (now_us - m->last_haptic_us) < RW_EB_HAPTIC_COOLDOWN_US) {
		return;
	}
	act->haptic_peak = peak;
	m->last_haptic_us = now_us;
	m->stats.haptics_fired++;
}

static inline uint32_t
rw_eb_next_gen(uint32_t *gen)
{
	(*gen)++;
	if (*gen == 0u) {
		*gen = 1u;
	}
	return *gen;
}

static inline void
rw_eb_vel_push(struct rw_eb_machine *m, uint64_t now_us, int32_t dx_in_px)
{
	uint32_t idx = m->vel_head & (RW_EB_VEL_RING_CAP - 1u);

	m->vel_ring[idx].time_us = now_us;
	m->vel_ring[idx].dx_in_px = dx_in_px;
	m->vel_head++;
	if (m->vel_count < RW_EB_VEL_RING_CAP) {
		m->vel_count++;
	}
}

static inline int32_t
rw_eb_vel_compute_px_s(const struct rw_eb_machine *m, uint64_t now_us, int32_t cur_dx_px)
{
	uint32_t n = m->vel_count;
	const struct rw_eb_vel_sample *best = NULL;
	uint64_t best_dt = 0ULL;

	if (n == 0u) {
		return 0;
	}
	/* If finger stalled > 55 ms before release, treat velocity as zero */
	{
		const struct rw_eb_vel_sample *newest = &m->vel_ring[(m->vel_head - 1u) & (RW_EB_VEL_RING_CAP - 1u)];
		if (now_us > newest->time_us && (now_us - newest->time_us) > 55000ULL) {
			return 0;
		}
	}
	for (uint32_t i = 0u; i < n; i++) {
		uint32_t idx = (m->vel_head - 1u - i) & (RW_EB_VEL_RING_CAP - 1u);
		const struct rw_eb_vel_sample *s = &m->vel_ring[idx];
		uint64_t dt;

		if (now_us <= s->time_us) {
			continue;
		}
		dt = now_us - s->time_us;
		if (dt >= 12000ULL && dt <= 65000ULL) {
			best = s;
			best_dt = dt;
			break;
		} else if (dt >= 4000ULL && dt <= 100000ULL &&
		    (best == NULL || (dt > best_dt && dt <= 65000ULL))) {
			best = s;
			best_dt = dt;
		}
	}
	if (best == NULL || best_dt == 0ULL) {
		return 0;
	}
	{
		int64_t dpx = (int64_t)cur_dx_px - (int64_t)best->dx_in_px;
		int64_t num = dpx * 1000000LL;
		return (int32_t)(num / (int64_t)best_dt);
	}
}

static inline void
rw_eb_flush_pending(struct rw_eb_machine *m, struct rw_eb_actions *act, uint32_t next_state)
{
	for (uint32_t i = 0u; i < m->pending_len; i++) {
		if (act->flush_count < (RW_EB_PENDING_BUF_CAP + 2u)) {
			act->flush_buf[act->flush_count++] = m->pending_buf[i];
		}
	}
	m->pending_len = 0u;
	m->state = next_state;
	(void)rw_eb_next_gen(&m->pending_gen);
	act->cancel_pending_timer = true;
}

static inline void
rw_eb_begin_synth(struct rw_eb_machine *m, uint32_t orient, int32_t logical_y_px,
    uint64_t now_mach, struct rw_eb_actions *act)
{
	uint32_t ui_w = rw_eb_orient_is_landscape(orient) ? RW_EB_PHYS_H : RW_EB_PHYS_W;
	uint32_t ui_h = rw_eb_orient_is_landscape(orient) ? RW_EB_PHYS_W : RW_EB_PHYS_H;
	uint32_t min_y = rw_eb_orient_is_landscape(orient) ? ((ui_h * 24u) / 100u) : ((ui_h * 22u) / 100u);
	uint32_t max_y = rw_eb_orient_is_landscape(orient) ? ((ui_h * 72u) / 100u) : ((ui_h * 50u) / 100u);
	uint32_t safe_y = rw_eb_clamp_u32((uint32_t)(logical_y_px < 0 ? 0 : logical_y_px), min_y, max_y);
	uint32_t norm_x = 0u, norm_y = 0u;

	if (m->synth_active) {
		act->emit_synth_abort_up = true;
		act->synth_abort_up.time_mach = now_mach;
		act->synth_abort_up.type = REDWOOD_TOUCH_UP;
		act->synth_abort_up.finger = RW_EB_SYNTH_FINGER;
		act->synth_abort_up.x = m->synth_last_x;
		act->synth_abort_up.y = m->synth_last_y;
		act->cancel_synth_timer = true;
		m->stats.synth_aborted++;
	}

	rw_eb_ui_to_norm(orient, 3u, safe_y, &norm_x, &norm_y);
	m->synth_active = true;
	(void)rw_eb_next_gen(&m->synth_gen);
	m->synth_orient = orient;
	m->synth_step = 0u;
	m->synth_y_px = safe_y;
	m->synth_end_px = (ui_w * 54u) / 100u;
	m->synth_last_x = norm_x;
	m->synth_last_y = norm_y;

	act->has_synth_sample = true;
	act->synth_sample.time_mach = now_mach;
	act->synth_sample.type = REDWOOD_TOUCH_DOWN;
	act->synth_sample.finger = RW_EB_SYNTH_FINGER;
	act->synth_sample.x = norm_x;
	act->synth_sample.y = norm_y;
	act->arm_synth_timer = true;
	act->synth_timer_ms = RW_EB_SYNTH_STEP_MS;
	act->synth_timer_gen = m->synth_gen;
	m->stats.synth_started++;
}

static inline void
rw_eb_abort_synth(struct rw_eb_machine *m, uint64_t now_mach, struct rw_eb_actions *act)
{
	if (!m->synth_active) {
		return;
	}
	m->synth_active = false;
	(void)rw_eb_next_gen(&m->synth_gen);
	act->cancel_synth_timer = true;
	act->emit_synth_abort_up = true;
	act->synth_abort_up.time_mach = now_mach;
	act->synth_abort_up.type = REDWOOD_TOUCH_UP;
	act->synth_abort_up.finger = RW_EB_SYNTH_FINGER;
	act->synth_abort_up.x = m->synth_last_x;
	act->synth_abort_up.y = m->synth_last_y;
	m->stats.synth_aborted++;
}

static inline int32_t
rw_eb_dx_inward(const struct rw_eb_machine *m, int32_t ui_x)
{
	if (m->active_side == RW_EB_EDGE_LEFT) {
		return ui_x - m->down_ui_x;
	}
	return m->down_ui_x - ui_x;
}

static inline bool
rw_eb_context_allows_intercept(const struct rw_eb_machine *m)
{
	if (!m->cfg.enabled || m->cfg.edge_mask == 0u) {
		return false;
	}
	if (!m->ui_attached && !m->allow_headless) {
		return false;
	}
	if ((m->ctx.flags & (RW_EB_CTX_SCREEN_OFF | RW_EB_CTX_LOCKED |
	    RW_EB_CTX_OVERLAY_OPEN | RW_EB_CTX_APP_EXCLUDED)) != 0u) {
		return false;
	}
	if (m->cfg.disable_on_home != 0u && (m->ctx.flags & RW_EB_CTX_HOME_SCREEN) != 0u) {
		return false;
	}
	if (rw_eb_orient_is_landscape(m->ctx.orientation) &&
	    m->cfg.landscape_mode == RW_EB_LANDSCAPE_OFF) {
		return false;
	}
	return true;
}

static inline void
rw_eb_step_touch(struct rw_eb_machine *m, uint32_t type, uint32_t finger, uint32_t x, uint32_t y,
    uint64_t now_mach, uint64_t now_us, bool from_driver, struct rw_eb_actions *act)
{
	uint32_t prev_mask = m->hw_down_mask;

	rw_eb_actions_reset(act);
	if (type < REDWOOD_TOUCH_DOWN || type > REDWOOD_TOUCH_UP) {
		return;
	}
	if (!from_driver && m->cfg.accept_synth_input == 0u) {
		return;
	}
	if (finger >= RW_EB_MAX_HW_FINGERS) {
		return;
	}

	m->stats.touches_seen++;

	/* Track physical contact bitmap so multi-touch state never drifts */
	if (type == REDWOOD_TOUCH_DOWN) {
		m->hw_down_mask |= (1u << finger);
		/* Any real touch down immediately aborts in-flight synthetic back swipe */
		if (m->synth_active) {
			rw_eb_abort_synth(m, now_mach, act);
		}
	} else if (type == REDWOOD_TOUCH_UP) {
		m->hw_down_mask &= ~(1u << finger);
	}
	if ((m->ctx.flags & RW_EB_CTX_SCREEN_OFF) != 0u && m->synth_active) {
		rw_eb_abort_synth(m, now_mach, act);
	}

	switch (m->state) {
	case RW_EB_STATE_IDLE: {
		int32_t ux = 0, uy = 0;
		uint32_t uw = 0u, uh = 0u;
		uint32_t orient = m->ctx.orientation;
		uint32_t edge_w_px, top_cut, bot_eff_pm, bot_cut;
		uint8_t hit_side = 0u;

		if (type != REDWOOD_TOUCH_DOWN || prev_mask != 0u) {
			return;
		}
		if (!rw_eb_context_allows_intercept(m)) {
			m->stats.context_bypasses++;
			m->state = RW_EB_STATE_PASSTHROUGH;
			m->active_finger = finger;
			return;
		}

		rw_eb_norm_to_ui(orient, x, y, &ux, &uy, &uw, &uh);
		edge_w_px = m->cfg.edge_width_pt * RW_EB_PX_PER_PT;
		if ((m->cfg.edge_mask & RW_EB_EDGE_LEFT) != 0u && ux >= 0 && (uint32_t)ux <= edge_w_px) {
			hit_side = RW_EB_EDGE_LEFT;
		} else if ((m->cfg.edge_mask & RW_EB_EDGE_RIGHT) != 0u &&
		    ux >= 0 && (uint32_t)ux >= (uw - 1u - edge_w_px)) {
			hit_side = RW_EB_EDGE_RIGHT;
		}
		if (hit_side == 0u) {
			m->state = RW_EB_STATE_PASSTHROUGH;
			m->active_finger = finger;
			return;
		}

		top_cut = (uh * m->cfg.top_exclude_permille) / 1000u;
		bot_eff_pm = m->cfg.bottom_exclude_permille;
		if (m->cfg.avoid_keyboard != 0u && (m->ctx.flags & RW_EB_CTX_KEYBOARD_UP) != 0u &&
		    m->cfg.kb_bottom_exclude_permille > bot_eff_pm) {
			bot_eff_pm = m->cfg.kb_bottom_exclude_permille;
		}
		bot_cut = (uh * (1000u - bot_eff_pm)) / 1000u;
		if (uy < (int32_t)top_cut || uy > (int32_t)bot_cut) {
			m->stats.context_bypasses++;
			m->state = RW_EB_STATE_PASSTHROUGH;
			m->active_finger = finger;
			return;
		}

		m->stats.edge_candidates++;
		m->state = RW_EB_STATE_PENDING;
		m->active_finger = finger;
		m->active_side = hit_side;
		m->active_orient = (uint8_t)orient;
		m->down_ui_x = ux;
		m->down_ui_y = uy;
		m->cur_ui_x = ux;
		m->cur_ui_y = uy;
		m->active_ui_w = uw;
		m->active_ui_h = uh;
		m->down_us = now_us;
		m->last_ui_evt_us = 0ULL;
		m->armed_haptic_sent = false;
		m->vel_count = 0u;
		m->vel_head = 0u;

		m->pending_len = 1u;
		m->pending_buf[0].time_mach = now_mach;
		m->pending_buf[0].type = type;
		m->pending_buf[0].finger = finger;
		m->pending_buf[0].x = x;
		m->pending_buf[0].y = y;

		act->consumed = true;
		act->arm_pending_timer = true;
		act->pending_timer_ms = m->cfg.pending_timeout_ms;
		act->pending_timer_gen = rw_eb_next_gen(&m->pending_gen);
		return;
	}

	case RW_EB_STATE_PENDING: {
		int32_t ux = 0, uy = 0, dx_in, dy, abs_dy;
		int32_t slop_px = (int32_t)(m->cfg.slop_pt * RW_EB_PX_PER_PT);
		int32_t arm_px = (int32_t)(m->cfg.arm_dist_pt * RW_EB_PX_PER_PT);

		if (finger != m->active_finger) {
			if (type == REDWOOD_TOUCH_DOWN) {
				/* Second finger landed while pending -> flush immediately as multi-touch */
				m->stats.flushed_multitouch++;
				rw_eb_flush_pending(m, act, RW_EB_STATE_PASSTHROUGH);
			}
			act->consumed = false;
			return;
		}

		if ((m->ctx.flags & RW_EB_CTX_SCREEN_OFF) != 0u) {
			if (type == REDWOOD_TOUCH_DOWN) {
				/* Duplicate DOWN after lost UP: drop stale pending DOWN, pass new DOWN */
				m->pending_len = 0u;
				(void)rw_eb_next_gen(&m->pending_gen);
				act->cancel_pending_timer = true;
				m->state = RW_EB_STATE_PASSTHROUGH;
				act->consumed = false;
				return;
			}
			m->stats.context_bypasses++;
			rw_eb_flush_pending(m, act,
			    (m->hw_down_mask == 0u) ? RW_EB_STATE_IDLE : RW_EB_STATE_PASSTHROUGH);
			act->consumed = false;
			return;
		}

		if (type == REDWOOD_TOUCH_DOWN) {
			/* Duplicate DOWN on active_finger (missed driver UP): discard stale DOWN, pass new DOWN */
			m->pending_len = 0u;
			(void)rw_eb_next_gen(&m->pending_gen);
			act->cancel_pending_timer = true;
			m->state = RW_EB_STATE_PASSTHROUGH;
			act->consumed = false;
			return;
		}

		if (type == REDWOOD_TOUCH_UP) {
			if (m->pending_len < RW_EB_PENDING_BUF_CAP) {
				m->pending_buf[m->pending_len++] = (struct rw_eb_sample){
					.time_mach = now_mach, .type = type, .finger = finger, .x = x, .y = y
				};
				rw_eb_flush_pending(m, act,
				    (m->hw_down_mask == 0u) ? RW_EB_STATE_IDLE : RW_EB_STATE_PASSTHROUGH);
			} else {
				rw_eb_flush_pending(m, act,
				    (m->hw_down_mask == 0u) ? RW_EB_STATE_IDLE : RW_EB_STATE_PASSTHROUGH);
				act->flush_buf[act->flush_count++] = (struct rw_eb_sample){
					.time_mach = now_mach, .type = type, .finger = finger, .x = x, .y = y
				};
			}
			m->stats.flushed_tap++;
			act->consumed = true;
			return;
		}

		/* REDWOOD_TOUCH_MOVE on active_finger */
		rw_eb_norm_to_ui(m->active_orient, x, y, &ux, &uy, NULL, NULL);
		m->cur_ui_x = ux;
		m->cur_ui_y = uy;
		dx_in = rw_eb_dx_inward(m, ux);
		dy = uy - m->down_ui_y;
		abs_dy = (dy < 0) ? -dy : dy;

		if (dx_in <= -(slop_px / 2)) {
			m->stats.flushed_outward++;
			rw_eb_flush_pending(m, act, RW_EB_STATE_PASSTHROUGH);
			act->consumed = false;
			return;
		}

		if (dx_in >= slop_px) {
			/* Horizontal angle test: tan(theta) <= 10/12 (<= 39.8 deg) */
			if (dx_in * 10 >= abs_dy * 12) {
				uint32_t evt_flags = rw_eb_orient_is_landscape(m->active_orient) ?
				    RW_EB_UI_EVT_FLAG_LANDSCAPE : 0u;
				m->pending_len = 0u;
				(void)rw_eb_next_gen(&m->pending_gen);
				act->cancel_pending_timer = true;
				m->stats.gestures_started++;
				rw_eb_vel_push(m, m->down_us, 0);
				rw_eb_vel_push(m, now_us, dx_in);

				if (dx_in >= arm_px) {
					m->state = RW_EB_STATE_ARMED;
					m->stats.gestures_armed++;
					m->armed_haptic_sent = true;
					rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_START, false,
					    slop_px, evt_flags, false);
					rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_ARMED, true,
					    dx_in, evt_flags, false);
					rw_eb_maybe_fire_haptic(m, act, now_us, 0u);
				} else {
					m->state = RW_EB_STATE_DRAGGING;
					rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_START, false,
					    dx_in, evt_flags, false);
				}
				act->consumed = true;
				return;
			}
			m->stats.flushed_vertical++;
			rw_eb_flush_pending(m, act, RW_EB_STATE_PASSTHROUGH);
			act->consumed = false;
			return;
		}

		if (abs_dy >= slop_px) {
			m->stats.flushed_vertical++;
			rw_eb_flush_pending(m, act, RW_EB_STATE_PASSTHROUGH);
			act->consumed = false;
			return;
		}

		if (now_us >= m->down_us &&
		    (now_us - m->down_us) >= (uint64_t)m->cfg.pending_timeout_ms * 1000ULL) {
			m->stats.flushed_timeout++;
			rw_eb_flush_pending(m, act, RW_EB_STATE_PASSTHROUGH);
			act->consumed = false;
			return;
		}

		if (m->pending_len < RW_EB_PENDING_BUF_CAP) {
			m->pending_buf[m->pending_len++] = (struct rw_eb_sample){
				.time_mach = now_mach, .type = type, .finger = finger, .x = x, .y = y
			};
		} else {
			/* 480Hz high-rate jitter: coalesce intermediate move while preserving DOWN[0] and latest pos */
			m->pending_buf[RW_EB_PENDING_BUF_CAP - 1u] = (struct rw_eb_sample){
				.time_mach = now_mach, .type = type, .finger = finger, .x = x, .y = y
			};
		}
		act->consumed = true;
		return;
	}

	case RW_EB_STATE_DRAGGING:
	case RW_EB_STATE_ARMED: {
		int32_t ux = 0, uy = 0, dx_in;
		int32_t arm_px = (int32_t)(m->cfg.arm_dist_pt * RW_EB_PX_PER_PT);
		int32_t hyst_px = (int32_t)(m->cfg.cancel_hyst_pt * RW_EB_PX_PER_PT);
		uint32_t evt_flags = rw_eb_orient_is_landscape(m->active_orient) ?
		    RW_EB_UI_EVT_FLAG_LANDSCAPE : 0u;

		if (finger != m->active_finger) {
			if (type == REDWOOD_TOUCH_DOWN) {
				/* 2nd finger down during edge drag -> cancel visual & suppress active finger */
				rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_CANCEL, false, 0, evt_flags, false);
				m->stats.cancels++;
				m->state = RW_EB_STATE_SUPPRESSED;
			}
			act->consumed = false;
			return;
		}

		if ((m->ctx.flags & RW_EB_CTX_SCREEN_OFF) != 0u) {
			rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_CANCEL, false, 0, evt_flags, false);
			m->stats.cancels++;
			if (type == REDWOOD_TOUCH_DOWN) {
				m->state = RW_EB_STATE_PASSTHROUGH;
				act->consumed = false;
				return;
			}
			act->consumed = true;
			m->state = (m->hw_down_mask == 0u) ? RW_EB_STATE_IDLE :
			    ((type == REDWOOD_TOUCH_UP) ? RW_EB_STATE_PASSTHROUGH : RW_EB_STATE_SUPPRESSED);
			return;
		}

		if (type == REDWOOD_TOUCH_DOWN) {
			rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_CANCEL, false, 0, evt_flags, false);
			m->stats.cancels++;
			m->state = RW_EB_STATE_PASSTHROUGH;
			act->consumed = false;
			return;
		}

		rw_eb_norm_to_ui(m->active_orient, x, y, &ux, &uy, NULL, NULL);
		m->cur_ui_x = ux;
		m->cur_ui_y = uy;
		dx_in = rw_eb_dx_inward(m, ux);

		if (type == REDWOOD_TOUCH_MOVE) {
			rw_eb_vel_push(m, now_us, dx_in);
			if (m->state == RW_EB_STATE_DRAGGING) {
				if (dx_in >= arm_px) {
					m->state = RW_EB_STATE_ARMED;
					m->stats.gestures_armed++;
					rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_ARMED, true,
					    dx_in, evt_flags, false);
					if (!m->armed_haptic_sent) {
						m->armed_haptic_sent = true;
						rw_eb_maybe_fire_haptic(m, act, now_us, 0u);
					}
				} else {
					rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_UPDATE, false,
					    dx_in, evt_flags, true);
				}
			} else {
				if (dx_in <= (arm_px - hyst_px)) {
					m->state = RW_EB_STATE_DRAGGING;
					m->stats.gestures_unarmed++;
					m->armed_haptic_sent = false;
					rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_UNARMED, false,
					    dx_in, evt_flags, false);
				} else {
					rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_UPDATE, true,
					    dx_in, evt_flags, true);
				}
			}
			act->consumed = true;
			return;
		}

		if (type == REDWOOD_TOUCH_UP) {
			int32_t vx = rw_eb_vel_compute_px_s(m, now_us, dx_in);
			bool is_flick = false;
			bool should_commit = false;

			if (m->state == RW_EB_STATE_ARMED) {
				/* Strong outward flick cancels even if released past arm distance */
				should_commit = (vx > -900);
			} else {
				if (dx_in >= ((arm_px * 55) / 100) && vx >= 1650) {
					should_commit = true;
					is_flick = true;
				}
			}

			m->state = (m->hw_down_mask == 0u) ? RW_EB_STATE_IDLE : RW_EB_STATE_PASSTHROUGH;

			if (!should_commit) {
				m->stats.cancels++;
				rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_CANCEL, false,
				    dx_in, evt_flags, false);
				act->consumed = true;
				return;
			}

			if (rw_eb_orient_is_landscape(m->active_orient) &&
			    m->cfg.landscape_mode == RW_EB_LANDSCAPE_DOUBLE_SWIPE) {
				uint64_t win_us = (uint64_t)m->cfg.double_swipe_window_ms * 1000ULL;
				if (!m->landscape_armed || now_us < m->landscape_armed_us ||
				    (now_us - m->landscape_armed_us) > win_us) {
					m->landscape_armed = true;
					m->landscape_armed_us = now_us;
					m->stats.landscape_hints++;
					rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_LANDSCAPE_HINT, false,
					    dx_in, evt_flags | RW_EB_UI_EVT_FLAG_DOUBLE_CONF, false);
					if (!m->armed_haptic_sent) {
						rw_eb_maybe_fire_haptic(m, act, now_us, 13000u);
					}
					act->consumed = true;
					return;
				}
				m->landscape_armed = false;
				m->landscape_armed_us = 0ULL;
				m->stats.landscape_confirms++;
				evt_flags |= RW_EB_UI_EVT_FLAG_DOUBLE_CONF;
			}

			if (is_flick) {
				evt_flags |= RW_EB_UI_EVT_FLAG_FLICK;
				m->stats.commits_flick++;
			}
			m->stats.commits++;
			rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_COMMIT, true,
			    dx_in, evt_flags, false);
			if (!m->armed_haptic_sent) {
				rw_eb_maybe_fire_haptic(m, act, now_us, 0u);
			}
			rw_eb_begin_synth(m, m->active_orient, m->cur_ui_y, now_mach, act);
			act->consumed = true;
			return;
		}
		act->consumed = true;
		return;
	}

	case RW_EB_STATE_SUPPRESSED:
		if (finger == m->active_finger) {
			if (type == REDWOOD_TOUCH_DOWN) {
				m->state = RW_EB_STATE_PASSTHROUGH;
				act->consumed = false;
				return;
			}
			act->consumed = true;
			if (type == REDWOOD_TOUCH_UP) {
				m->state = (m->hw_down_mask == 0u) ?
				    RW_EB_STATE_IDLE : RW_EB_STATE_PASSTHROUGH;
			}
		} else {
			act->consumed = false;
			if (m->hw_down_mask == 0u) {
				m->state = RW_EB_STATE_IDLE;
			}
		}
		return;

	case RW_EB_STATE_PASSTHROUGH:
	default:
		if (m->hw_down_mask == 0u) {
			m->state = RW_EB_STATE_IDLE;
		}
		act->consumed = false;
		return;
	}
}

static inline void
rw_eb_cancel_or_flush_active(struct rw_eb_machine *m, uint64_t now_us,
    bool count_bypass, struct rw_eb_actions *act)
{
	if (m->state == RW_EB_STATE_PENDING) {
		if (count_bypass) {
			m->stats.context_bypasses++;
		} else {
			m->stats.flushed_timeout++;
		}
		rw_eb_flush_pending(m, act,
		    (m->hw_down_mask == 0u) ? RW_EB_STATE_IDLE : RW_EB_STATE_PASSTHROUGH);
	} else if (m->state == RW_EB_STATE_DRAGGING || m->state == RW_EB_STATE_ARMED) {
		uint32_t evt_flags = rw_eb_orient_is_landscape(m->active_orient) ?
		    RW_EB_UI_EVT_FLAG_LANDSCAPE : 0u;
		m->stats.cancels++;
		rw_eb_emit_ui_evt(m, act, now_us, RW_EB_EVT_CANCEL, false, 0, evt_flags, false);
		m->state = (m->hw_down_mask == 0u) ? RW_EB_STATE_IDLE : RW_EB_STATE_SUPPRESSED;
	}
}

static inline void
rw_eb_step_pending_timeout(struct rw_eb_machine *m, uint32_t gen, uint64_t now_us,
    struct rw_eb_actions *act)
{
	uint64_t timeout_us;

	rw_eb_actions_reset(act);
	if (m->state != RW_EB_STATE_PENDING) {
		return;
	}
	if (gen != 0u && gen != m->pending_gen) {
		return;
	}
	timeout_us = (uint64_t)m->cfg.pending_timeout_ms * 1000ULL;
	if (now_us >= m->down_us && (now_us - m->down_us) + 2000ULL < timeout_us) {
		uint32_t rem_ms = (uint32_t)((timeout_us - (now_us - m->down_us) + 999ULL) / 1000ULL);
		act->arm_pending_timer = true;
		act->pending_timer_ms = (rem_ms > 0u) ? rem_ms : 1u;
		act->pending_timer_gen = m->pending_gen;
		return;
	}
	m->stats.flushed_timeout++;
	rw_eb_flush_pending(m, act,
	    (m->hw_down_mask == 0u) ? RW_EB_STATE_IDLE : RW_EB_STATE_PASSTHROUGH);
}

static inline void
rw_eb_step_synth_tick(struct rw_eb_machine *m, uint32_t gen, uint64_t now_mach,
    struct rw_eb_actions *act)
{
	rw_eb_actions_reset(act);
	if (!m->synth_active || (gen != 0u && gen != m->synth_gen)) {
		return;
	}
	m->synth_step++;
	if (m->synth_step <= RW_EB_SYNTH_STEPS) {
		uint32_t k = m->synth_step;
		uint32_t dist = (m->synth_end_px > 3u) ? (m->synth_end_px - 3u) : 600u;
		uint32_t ui_x = 3u + (dist * k * (k + 4u)) / 140u;
		uint32_t norm_x = 0u, norm_y = 0u;

		rw_eb_ui_to_norm(m->synth_orient, ui_x, m->synth_y_px, &norm_x, &norm_y);
		m->synth_last_x = norm_x;
		m->synth_last_y = norm_y;

		act->has_synth_sample = true;
		act->synth_sample.time_mach = now_mach;
		act->synth_sample.type = REDWOOD_TOUCH_MOVE;
		act->synth_sample.finger = RW_EB_SYNTH_FINGER;
		act->synth_sample.x = norm_x;
		act->synth_sample.y = norm_y;
		act->arm_synth_timer = true;
		act->synth_timer_ms = (k == RW_EB_SYNTH_STEPS) ?
		    RW_EB_SYNTH_UP_DELAY_MS : RW_EB_SYNTH_STEP_MS;
		act->synth_timer_gen = m->synth_gen;
	} else {
		act->has_synth_sample = true;
		act->synth_sample.time_mach = now_mach;
		act->synth_sample.type = REDWOOD_TOUCH_UP;
		act->synth_sample.finger = RW_EB_SYNTH_FINGER;
		act->synth_sample.x = m->synth_last_x;
		act->synth_sample.y = m->synth_last_y;
		(void)rw_eb_next_gen(&m->synth_gen);
		m->synth_active = false;
	}
}

static inline void
rw_eb_set_ui_attached(struct rw_eb_machine *m, bool attached, uint64_t now_us, struct rw_eb_actions *act)
{
	rw_eb_actions_reset(act);
	m->ui_attached = attached;
	if (!attached) {
		m->landscape_armed = false;
		m->landscape_armed_us = 0ULL;
		rw_eb_cancel_or_flush_active(m, now_us, false, act);
	}
}

static inline void
rw_eb_set_context(struct rw_eb_machine *m, const struct rw_edgeback_context *in_ctx,
    uint64_t now_mach, uint64_t now_us, struct rw_eb_actions *act)
{
	struct rw_edgeback_context clean = *in_ctx;

	rw_eb_actions_reset(act);
	rw_eb_context_sanitize(&clean);
	if (clean.orientation != m->ctx.orientation) {
		m->landscape_armed = false;
		m->landscape_armed_us = 0ULL;
	}
	m->ctx = clean;

	if ((m->ctx.flags & (RW_EB_CTX_SCREEN_OFF | RW_EB_CTX_LOCKED)) != 0u && m->synth_active) {
		rw_eb_abort_synth(m, now_mach, act);
	}
	if (!rw_eb_context_allows_intercept(m)) {
		rw_eb_cancel_or_flush_active(m, now_us, true, act);
	}
}

static inline void
rw_eb_set_config(struct rw_eb_machine *m, const struct rw_edgeback_config *in_cfg,
    uint64_t now_mach, uint64_t now_us, struct rw_eb_actions *act)
{
	struct rw_edgeback_config clean = *in_cfg;
	bool active_edge_disabled;

	rw_eb_actions_reset(act);
	rw_eb_config_sanitize(&clean);
	m->cfg = clean;

	if (m->cfg.enabled == 0u || m->cfg.edge_mask == 0u) {
		m->landscape_armed = false;
		m->landscape_armed_us = 0ULL;
		if (m->synth_active) {
			rw_eb_abort_synth(m, now_mach, act);
		}
	}
	active_edge_disabled =
	    (m->state == RW_EB_STATE_PENDING || m->state == RW_EB_STATE_DRAGGING ||
	     m->state == RW_EB_STATE_ARMED) &&
	    ((m->cfg.edge_mask & m->active_side) == 0u);
	if (!rw_eb_context_allows_intercept(m) || active_edge_disabled) {
		m->landscape_armed = false;
		m->landscape_armed_us = 0ULL;
		rw_eb_cancel_or_flush_active(m, now_us, true, act);
	}
}

static inline void
rw_eb_request_test_synth(struct rw_eb_machine *m, const struct rw_edgeback_synth_req *req,
    uint64_t now_mach, struct rw_eb_actions *act)
{
	uint32_t orient = m->ctx.orientation;
	uint32_t y_pm = 380u;
	uint32_t ui_h;
	int32_t y_px;

	rw_eb_actions_reset(act);
	if ((m->hw_down_mask & (1u << RW_EB_SYNTH_FINGER)) != 0u) {
		return;
	}
	if (req != NULL) {
		if (rw_eb_orient_is_valid(req->orientation)) {
			orient = req->orientation;
		}
		if (req->ui_y_permille >= 100u && req->ui_y_permille <= 900u) {
			y_pm = req->ui_y_permille;
		}
	}
	if (!rw_eb_orient_is_valid(orient)) {
		orient = RW_EB_ORIENT_PORTRAIT;
	}
	ui_h = rw_eb_orient_is_landscape(orient) ? RW_EB_PHYS_W : RW_EB_PHYS_H;
	y_px = (int32_t)((ui_h * y_pm) / 1000u);
	rw_eb_begin_synth(m, orient, y_px, now_mach, act);
}

#endif /* _BSD_DEV_REDWOOD_EDGEBACK_CORE_H_ */
