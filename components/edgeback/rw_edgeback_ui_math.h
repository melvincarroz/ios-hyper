/*
 * rw_edgeback_ui_math.h -- Pure-C spring physics, Bezier notch geometry, Material You pill
 * layout, and blacklist parser for RedwoodEdgeBack (shared verbatim with host tests).
 */
#ifndef _RW_EDGEBACK_UI_MATH_H_
#define _RW_EDGEBACK_UI_MATH_H_

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define RW_EB_PI   3.14159265358979323846
#define RW_EB_PI_2 1.57079632679489661923

struct rw_eb_canvas_layout {
	double logical_w;
	double logical_h;
	double angle_rad;
};

/*
 * Computes rotated canvas logical size and UIKit rotation angle when SpringBoard keeps its
 * overlay UIWindow in Portrait bounds while a foreground landscape app is active.
 */
static inline void
rw_eb_calc_canvas_layout(double win_w, double win_h, uint32_t orient, struct rw_eb_canvas_layout *out)
{
	if (out == NULL) {
		return;
	}
	if (win_w > win_h) {
		out->logical_w = win_w;
		out->logical_h = win_h;
		out->angle_rad = 0.0;
		return;
	}
	switch (orient) {
	case 2u: /* RW_EB_ORIENT_UPSIDE_DOWN */
		out->logical_w = win_w;
		out->logical_h = win_h;
		out->angle_rad = RW_EB_PI;
		break;
	case 3u: /* RW_EB_ORIENT_LANDSCAPE_RIGHT (earpiece left -> UI top is phys right) */
		out->logical_w = win_h;
		out->logical_h = win_w;
		out->angle_rad = RW_EB_PI_2;
		break;
	case 4u: /* RW_EB_ORIENT_LANDSCAPE_LEFT (earpiece right -> UI top is phys left) */
		out->logical_w = win_h;
		out->logical_h = win_w;
		out->angle_rad = -RW_EB_PI_2;
		break;
	case 1u: /* RW_EB_ORIENT_PORTRAIT */
	default:
		out->logical_w = win_w;
		out->logical_h = win_h;
		out->angle_rad = 0.0;
		break;
	}
}

struct rw_eb_spring {
	double pos;
	double vel;
	double target;
	double stiffness;
	double damping;
};

static inline void
rw_eb_spring_init(struct rw_eb_spring *s, double init_pos, double stiffness, double damping)
{
	if (s == NULL) {
		return;
	}
	s->pos = init_pos;
	s->vel = 0.0;
	s->target = init_pos;
	s->stiffness = stiffness;
	s->damping = damping;
}

/* Returns true when settled at target. */
static inline bool
rw_eb_spring_step(struct rw_eb_spring *s, double dt)
{
	double clamped_dt = dt;
	double disp, accel;

	if (s == NULL) {
		return true;
	}
	if (clamped_dt < 0.001) {
		clamped_dt = 0.001;
	} else if (clamped_dt > (1.0 / 30.0)) {
		clamped_dt = (1.0 / 30.0);
	}

	/* Two half-steps improve stability for stiff 120Hz UI springs */
	{
		double hdt = clamped_dt * 0.5;
		for (int i = 0; i < 2; i++) {
			disp = s->target - s->pos;
			accel = s->stiffness * disp - s->damping * s->vel;
			s->vel += accel * hdt;
			s->pos += s->vel * hdt;
		}
	}

	if (fabs(s->target - s->pos) < 0.0015 && fabs(s->vel) < 0.008) {
		s->pos = s->target;
		s->vel = 0.0;
		return true;
	}
	return false;
}

static inline double
rw_eb_clamp_d(double v, double lo, double hi)
{
	if (v < lo) {
		return lo;
	}
	if (v > hi) {
		return hi;
	}
	return v;
}

/* Asymptotic Android-style rubber-band depth curve (bounded even for wide screen drags). */
static inline double
rw_eb_rubberband_depth(double pull_pt, double arm_pt, double max_depth_pt)
{
	double denom = (arm_pt > 1.0) ? arm_pt : 34.0;
	double u = pull_pt / denom;

	if (u <= 0.0 || max_depth_pt <= 0.0) {
		return 0.0;
	}
	if (u <= 1.0) {
		return 0.72 * u * max_depth_pt;
	}
	{
		double extra = u - 1.0;
		return max_depth_pt * (0.72 + 0.28 * (extra / (extra + 1.2)));
	}
}

struct rw_eb_pt {
	double x;
	double y;
};

struct rw_eb_notch_geom {
	struct rw_eb_pt p0;
	struct rw_eb_pt c0a, c0b, p1;
	struct rw_eb_pt c1a, c1b, p2;
	struct rw_eb_pt c2a, c2b, p3;
	struct rw_eb_pt c3a, c3b, p4;

	struct rw_eb_pt arrow_top;
	struct rw_eb_pt arrow_tip;
	struct rw_eb_pt arrow_bot;
	double arrow_alpha;
};

/*
 * Computes HyperOS / RedMagicOS symmetrical cubic-Bezier curved edge notch and chevron.
 * When is_right is true, bulge grows leftward (-X) from bounds_w and chevron points left (<).
 * When is_right is false, bulge grows rightward (+X) from 0 and chevron points right (>).
 */
static inline void
rw_eb_notch_bezier(double bounds_w, double bounds_h, bool is_right, double y_center,
    double depth_pt, double progress_norm, double arm_pop_norm, struct rw_eb_notch_geom *out)
{
	double d = rw_eb_clamp_d(depth_pt, 0.0, 56.0);
	double p = rw_eb_clamp_d(progress_norm, 0.0, 1.5);
	double pop = rw_eb_clamp_d(arm_pop_norm, 0.0, 1.4);
	double dir = is_right ? -1.0 : 1.0;
	double x_edge = is_right ? bounds_w : 0.0;
	double half_h = 84.0 - 8.0 * rw_eb_clamp_d(p, 0.0, 1.0);
	double yc = rw_eb_clamp_d(y_center, half_h + 12.0, bounds_h - half_h - 12.0);
	double chev_x, chev_dir, arm_w, arm_h;

	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (bounds_h < 2.0 * (half_h + 12.0)) {
		yc = bounds_h * 0.5;
	}

	out->p0 = (struct rw_eb_pt){ x_edge, yc - half_h };

	out->c0a = (struct rw_eb_pt){ x_edge, yc - half_h * 0.62 };
	out->c0b = (struct rw_eb_pt){ x_edge + dir * d * 0.14, yc - half_h * 0.48 };
	out->p1  = (struct rw_eb_pt){ x_edge + dir * d * 0.44, yc - half_h * 0.34 };

	out->c1a = (struct rw_eb_pt){ x_edge + dir * d * 0.74, yc - half_h * 0.20 };
	out->c1b = (struct rw_eb_pt){ x_edge + dir * d, yc - half_h * 0.16 };
	out->p2  = (struct rw_eb_pt){ x_edge + dir * d, yc };

	out->c2a = (struct rw_eb_pt){ x_edge + dir * d, yc + half_h * 0.16 };
	out->c2b = (struct rw_eb_pt){ x_edge + dir * d * 0.74, yc + half_h * 0.20 };
	out->p3  = (struct rw_eb_pt){ x_edge + dir * d * 0.44, yc + half_h * 0.34 };

	out->c3a = (struct rw_eb_pt){ x_edge + dir * d * 0.14, yc + half_h * 0.48 };
	out->c3b = (struct rw_eb_pt){ x_edge, yc + half_h * 0.62 };
	out->p4  = (struct rw_eb_pt){ x_edge, yc + half_h };

	/* Vector chevron inside notch; expands subtly when armed */
	chev_x = x_edge + dir * d * 0.52;
	chev_dir = is_right ? -1.0 : 1.0;
	arm_w = 5.2 * (0.72 + 0.28 * rw_eb_clamp_d(p, 0.0, 1.0)) * (1.0 + 0.16 * pop);
	arm_h = 6.2 * (0.75 + 0.25 * rw_eb_clamp_d(p, 0.0, 1.0)) * (1.0 + 0.16 * pop);

	out->arrow_top = (struct rw_eb_pt){ chev_x - chev_dir * (arm_w * 0.5), yc - arm_h };
	out->arrow_tip = (struct rw_eb_pt){ chev_x + chev_dir * (arm_w * 0.5), yc };
	out->arrow_bot = (struct rw_eb_pt){ chev_x - chev_dir * (arm_w * 0.5), yc + arm_h };
	out->arrow_alpha = rw_eb_clamp_d((d - 4.0) / 14.0, 0.0, 1.0);
}

struct rw_eb_pill_geom {
	double x;
	double y;
	double w;
	double h;
	double corner_radius;
	struct rw_eb_pt arrow_top;
	struct rw_eb_pt arrow_tip;
	struct rw_eb_pt arrow_bot;
	double alpha;
};

/* Computes AOSP Material You floating capsule pill and vector chevron. */
static inline void
rw_eb_pill_calc(double bounds_w, double bounds_h, bool is_right, double y_center,
    double progress_norm, double arm_pop_norm, struct rw_eb_pill_geom *out)
{
	double p = rw_eb_clamp_d(progress_norm, 0.0, 1.4);
	double pop = rw_eb_clamp_d(arm_pop_norm, 0.0, 1.4);
	double vis = rw_eb_clamp_d(p * 1.35, 0.0, 1.0);
	double w = 36.0 + 8.0 * rw_eb_clamp_d(p, 0.0, 1.0) + 4.0 * pop;
	double h = 44.0 - 4.0 * rw_eb_clamp_d(p - 0.6, 0.0, 0.8);
	double inset = -w + (w + 14.0) * vis + 4.0 * pop;
	double x = is_right ? (bounds_w - inset - w) : inset;
	double yc = rw_eb_clamp_d(y_center, 64.0, bounds_h - 64.0);
	double cx = x + w * 0.5;
	double dir = is_right ? -1.0 : 1.0;
	double arm_w = 5.4 * (1.0 + 0.14 * pop);
	double arm_h = 6.2 * (1.0 + 0.14 * pop);

	if (out == NULL) {
		return;
	}
	if (bounds_h < 128.0) {
		yc = bounds_h * 0.5;
	}
	out->x = x;
	out->y = yc - h * 0.5;
	out->w = w;
	out->h = h;
	out->corner_radius = h * 0.5;
	out->arrow_top = (struct rw_eb_pt){ cx - dir * (arm_w * 0.5), yc - arm_h };
	out->arrow_tip = (struct rw_eb_pt){ cx + dir * (arm_w * 0.5), yc };
	out->arrow_bot = (struct rw_eb_pt){ cx - dir * (arm_w * 0.5), yc + arm_h };
	out->alpha = rw_eb_clamp_d(vis * 1.15, 0.0, 1.0);
}

struct rw_eb_glass_geom {
	double x;
	double y;
	double w;
	double h;
	double corner_radius;
	double scale;
	double chevron_scale;
	double chevron_dx;
	double content_alpha;
	double rim_alpha;
};

/* Computes iOS 26 Liquid Glass floating capsule geometry & micro-spring offsets. */
static inline void
rw_eb_glass_calc(double bounds_w, double bounds_h, bool is_right, double y_center,
    double progress_norm, double arm_pop_norm, struct rw_eb_glass_geom *out)
{
	double p = rw_eb_clamp_d(progress_norm, 0.0, 1.4);
	double pop = rw_eb_clamp_d(arm_pop_norm, 0.0, 1.4);
	double vis = rw_eb_clamp_d(p * 1.28, 0.0, 1.0);
	double w = 40.0 + 10.0 * rw_eb_clamp_d(p, 0.0, 1.0) + 4.0 * pop;
	double h = 44.0 - 2.0 * rw_eb_clamp_d(p - 0.7, 0.0, 0.7) + 2.0 * pop;
	double inset = -w + (w + 14.0) * vis + 5.0 * pop;
	double x = is_right ? (bounds_w - inset - w) : inset;
	double yc = (bounds_h < 128.0)
	    ? (bounds_h * 0.5)
	    : rw_eb_clamp_d(y_center, 64.0, bounds_h - 64.0);
	double dir = is_right ? -1.0 : 1.0;

	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	out->x = x;
	out->y = yc - h * 0.5;
	out->w = w;
	out->h = h;
	out->corner_radius = h * 0.5;
	out->scale = 0.82 + 0.18 * vis + 0.06 * pop;
	out->chevron_scale = 0.88 + 0.12 * vis + 0.12 * pop;
	out->chevron_dx = dir * (1.8 * pop);
	out->content_alpha = rw_eb_clamp_d((vis - 0.12) / 0.55, 0.0, 1.0);
	out->rim_alpha = 0.36 + 0.38 * rw_eb_clamp_d(pop, 0.0, 1.0);
}

struct rw_eb_glass_notch_geom {
	struct rw_eb_notch_geom notch;
	double box_x;
	double box_y;
	double box_w;
	double box_h;
	double rim_alpha;
	double sheen_alpha;
	double glass_alpha;
};

/*
 * Computes HyperOS / RedMagicOS curved Bezier edge notch geometry plus tight local
 * bounding box and optical shading parameters for iOS 26 Liquid Glass material.
 */
static inline void
rw_eb_glass_notch_calc(double bounds_w, double bounds_h, bool is_right, double y_center,
    double depth_pt, double progress_norm, double arm_pop_norm, struct rw_eb_glass_notch_geom *out)
{
	double d = rw_eb_clamp_d(depth_pt, 0.0, 56.0);
	double pop_clamped = rw_eb_clamp_d(arm_pop_norm, 0.0, 1.0);

	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	rw_eb_notch_bezier(bounds_w, bounds_h, is_right, y_center, depth_pt,
	    progress_norm, arm_pop_norm, &out->notch);

	out->box_w = rw_eb_clamp_d(ceil(d + 6.0), 8.0, 64.0);
	out->box_h = ceil((out->notch.p4.y - out->notch.p0.y) + 8.0);
	out->box_x = is_right ? (bounds_w - out->box_w) : 0.0;
	out->box_y = out->notch.p0.y - 4.0;

	out->rim_alpha = 0.50 + 0.34 * pop_clamped;
	out->sheen_alpha = 0.20 + 0.12 * pop_clamped;
	out->glass_alpha = rw_eb_clamp_d(depth_pt / 7.5, 0.0, 1.0);
}

/* Line-by-line blacklist lookup (ignores '#' comments and blank lines; zero heap alloc). */
static inline bool
rw_eb_blacklist_contains(const char *buf, const char *bundle_id)
{
	const char *p;
	size_t target_len;

	if (buf == NULL || bundle_id == NULL || bundle_id[0] == '\0') {
		return false;
	}
	target_len = strlen(bundle_id);
	p = buf;
	while (*p != '\0') {
		const char *line_end = p;
		const char *tok_start;
		const char *tok_end;

		while (*line_end != '\0' && *line_end != '\n') {
			line_end++;
		}
		tok_start = p;
		while (tok_start < line_end && (*tok_start == ' ' || *tok_start == '\t' || *tok_start == '\r')) {
			tok_start++;
		}
		if (tok_start < line_end && *tok_start != '#') {
			tok_end = tok_start;
			while (tok_end < line_end && *tok_end != ' ' && *tok_end != '\t' &&
			    *tok_end != '\r' && *tok_end != '#') {
				tok_end++;
			}
			if ((size_t)(tok_end - tok_start) == target_len &&
			    memcmp(tok_start, bundle_id, target_len) == 0) {
				return true;
			}
		}
		p = (*line_end == '\n') ? (line_end + 1) : line_end;
	}
	return false;
}

#define RW_EB_GSTATE_ACTIVE_BIT (1ULL << 63)
#define RW_EB_GSTATE_COMMIT_BIT (1ULL << 62)

/*
 * Packs live EdgeBack gesture state into a 64-bit notify_set_state payload:
 *   bit 63: active_hold (drag in progress)
 *   bit 62: committed (synthetic swipe starting)
 *   bits 61..32: gesture_id (1..0x3FFFFFFF)
 *   bits 31..0:  monotonic uptime clock ms (uint32_t)
 */
static inline uint64_t
rw_eb_pack_gesture_state(bool active_hold, bool committed, uint32_t gesture_id, uint32_t now_ms)
{
	if ((!active_hold && !committed) || gesture_id == 0u) {
		return 0ULL;
	}
	return (committed ? RW_EB_GSTATE_COMMIT_BIT : RW_EB_GSTATE_ACTIVE_BIT) |
	    ((uint64_t)(gesture_id & 0x3FFFFFFFu) << 32) |
	    (uint64_t)now_ms;
}

/*
 * Validates whether a UITouchPhaseBegan at touch_win_x belongs to an in-flight
 * EdgeBack synthetic swipe based on packed gesture_state and modular 32-bit time.
 */
static inline bool
rw_eb_should_claim_synth_touch(uint64_t gstate, uint32_t now_ms, uint32_t last_claimed_gid,
    double touch_win_x, uint32_t *out_gid)
{
	uint32_t gid;
	uint32_t dt_ms;
	bool valid_window;

	if (gstate == 0ULL || !(touch_win_x >= -4.0 && touch_win_x <= 14.0)) {
		return false;
	}
	gid = (uint32_t)((gstate >> 32) & 0x3FFFFFFFULL);
	if (gid == 0u || gid == last_claimed_gid) {
		return false;
	}
	dt_ms = now_ms - (uint32_t)(gstate & 0xFFFFFFFFULL);
	valid_window = ((gstate & RW_EB_GSTATE_COMMIT_BIT) != 0ULL)
	    ? (dt_ms <= 450u)
	    : ((gstate & RW_EB_GSTATE_ACTIVE_BIT) != 0ULL && dt_ms <= 10000u);
	if (!valid_window) {
		return false;
	}
	if (out_gid != NULL) {
		*out_gid = gid;
	}
	return true;
}

enum rw_eb_app_back_action {
	RW_EB_APP_ACT_HANDLED = 0,
	RW_EB_APP_ACT_DEACTIVATE_SEARCH = 1,
	RW_EB_APP_ACT_DISMISS_MODAL = 2,
	RW_EB_APP_ACT_POP_NAV = 3,
	RW_EB_APP_ACT_POP_SPLIT_PRIMARY = 4,
	RW_EB_APP_ACT_WEB_GOBACK = 5,
	RW_EB_APP_ACT_SKIP_ENGINE = 6,
	RW_EB_APP_ACT_GO_HOME = 7,
};

struct rw_eb_app_snapshot {
	uint32_t nav_event_seq;
	uint32_t appear_seq;
	uint32_t disappear_seq;
	uint32_t custom_pan_seq;
	uintptr_t top_vc_id;
	uint32_t nav_depth_sum;
	uint64_t web_url_hash;
	double hscroll_sum_pt;
	uint8_t in_transition;
	uint8_t has_active_search;
	uint8_t has_modal;
	uint8_t modal_locked;
	uint8_t modal_depth;
	uint8_t has_poppable_nav;
	uint8_t split_on_secondary;
	uint8_t web_can_go_back;
	uint8_t has_engine_vc;
};

/*
 * Decides whether a foreground app already handled a committed edge-back swipe, needs an in-app
 * UIKit/WKWebView fallback (search/nav/modal/split/web), or is genuinely at its root screen and
 * should return to Home.
 */
static inline enum rw_eb_app_back_action
rw_eb_decide_root_action(const struct rw_eb_app_snapshot *before,
    const struct rw_eb_app_snapshot *after)
{
	if (before == NULL || after == NULL) {
		return RW_EB_APP_ACT_HANDLED;
	}
	/* Step A: real navigation, VC lifecycle, modal depth change, transition, or web URL change */
	if (after->nav_event_seq != before->nav_event_seq ||
	    after->appear_seq != before->appear_seq ||
	    after->disappear_seq != before->disappear_seq ||
	    after->top_vc_id != before->top_vc_id ||
	    after->nav_depth_sum != before->nav_depth_sum ||
	    after->modal_depth != before->modal_depth ||
	    after->in_transition != 0u ||
	    after->web_url_hash != before->web_url_hash) {
		return RW_EB_APP_ACT_HANDLED;
	}
	/* Step B: concrete back targets inside topmost presentation context */
	if (after->has_active_search != 0u) {
		return RW_EB_APP_ACT_DEACTIVATE_SEARCH;
	}
	if (after->has_poppable_nav != 0u) {
		return RW_EB_APP_ACT_POP_NAV;
	}
	if (after->has_modal != 0u) {
		return (after->modal_locked != 0u)
		    ? RW_EB_APP_ACT_HANDLED
		    : RW_EB_APP_ACT_DISMISS_MODAL;
	}
	if (after->split_on_secondary != 0u) {
		return RW_EB_APP_ACT_POP_SPLIT_PRIMARY;
	}
	if (after->web_can_go_back != 0u) {
		return RW_EB_APP_ACT_WEB_GOBACK;
	}
	if (after->has_engine_vc != 0u) {
		return RW_EB_APP_ACT_SKIP_ENGINE;
	}
	/* Step C: App root (custom non-scroll pan drawer handled natively, else go Home) */
	if (after->custom_pan_seq != before->custom_pan_seq) {
		return RW_EB_APP_ACT_HANDLED;
	}
	return RW_EB_APP_ACT_GO_HOME;
}

/*
 * Guards WKWebView geometry hooks invoked during -[UIView initWithFrame:] when a subclass
 * rounds non-integer logical screen widths (e.g. 1216 px @ 3x = 405.333 pt -> 406 pt) before
 * -[WKWebView _initializeWithConfiguration:] initializes self->_page.
 * Fail-open when _page ivar lookup failed (page_ivar_off < 0).
 */
static inline bool
rw_eb_wkwebview_should_skip_geometry_update(ptrdiff_t page_ivar_off, const void *page_ptr)
{
	return page_ivar_off >= 0 && page_ptr == NULL;
}

/*
 * Fallback claim check when kCommitNotify has already arrived inside an app while
 * kGestureStateNotify was raced or unavailable. Accepts a UITouchPhaseBegan near the
 * left edge within 200 ms of commit receipt.
 */
static inline bool
rw_eb_should_claim_synth_touch_by_commit(uint32_t commit_seq, uint32_t last_claimed_commit_seq,
    uint64_t now_ns, uint64_t commit_recv_ns, double touch_win_x)
{
	if (commit_seq == 0u || commit_seq == last_claimed_commit_seq) {
		return false;
	}
	if (!(touch_win_x >= -4.0 && touch_win_x <= 14.0)) {
		return false;
	}
	if (now_ns < commit_recv_ns || (now_ns - commit_recv_ns) > 200000000ULL) {
		return false;
	}
	return true;
}

/*
 * Suppresses responder touch delivery (UITableView/UITableViewCell/UICollectionView/UIControl)
 * only when the UIEvent carries solely the claimed EdgeBack synthetic touch, leaving gesture
 * recognizers (already updated in -[UIWindow sendEvent:]) and multi-touch real fingers intact.
 */
static inline bool
rw_eb_should_drop_responder_touches(bool synth_active, size_t touch_count, bool sole_is_synth)
{
	return synth_active && touch_count == 1u && sole_is_synth;
}

/*
 * Drops the entire -[UIWindow sendEvent:] delivery (both UIGestureEnvironment and responder
 * touches) when an EdgeBack synthetic swipe starts on a clean app root screen and the event
 * contains solely that synthetic touch, eliminating cell/row press-highlight flashes.
 */
static inline bool
rw_eb_should_drop_window_event(bool synth_active, bool started_at_root,
    size_t touch_count, bool sole_is_synth)
{
	return synth_active && started_at_root && touch_count == 1u && sole_is_synth;
}

/*
 * Returns true when an app snapshot represents a clean root screen with no active search,
 * poppable navigation stack, modal, secondary split column, backable web view, engine VC,
 * or ongoing transition.
 */
static inline bool
rw_eb_snapshot_is_at_root(const struct rw_eb_app_snapshot *snap)
{
	if (snap == NULL) {
		return false;
	}
	return snap->in_transition == 0u &&
	    snap->has_active_search == 0u &&
	    snap->has_poppable_nav == 0u &&
	    snap->has_modal == 0u &&
	    snap->split_on_secondary == 0u &&
	    snap->web_can_go_back == 0u &&
	    snap->has_engine_vc == 0u;
}

/*
 * Suppresses gesture transitions driven by an active EdgeBack synthetic swipe.
 * When started_at_root is true, ALL recognizers (including edge-pan and custom pan drawers)
 * are muted so the app stays cleanly at root and returns Home.
 * When started_at_root is false (sub-pages), UIScreenEdgePanGestureRecognizer and custom
 * non-scroll pan recognizers are preserved while tap/long-press/scroll pan/swipe are suppressed.
 */
static inline bool
rw_eb_should_suppress_gr_state(bool started_at_root, bool is_edge_pan, bool is_tap_or_longpress,
    bool is_scroll_pan, bool is_scroll_swipe, int cur_state, int next_state, int *out_state)
{
	if (next_state != 1 && next_state != 2 && next_state != 3) {
		return false;
	}
	if (started_at_root) {
		if (out_state != NULL) {
			*out_state = (cur_state == 1 || cur_state == 2) ? 4 : 5;
		}
		return true;
	}
	if (is_edge_pan) {
		return false;
	}
	if (is_tap_or_longpress || is_scroll_swipe ||
	    (is_scroll_pan && (next_state == 1 || next_state == 2))) {
		if (out_state != NULL) {
			*out_state = (cur_state == 1 || cur_state == 2) ? 4 : 5;
		}
		return true;
	}
	return false;
}

#endif /* _RW_EDGEBACK_UI_MATH_H_ */
