/*
 * redwood_edgeback.h -- Kernel/userspace ABI for NX789J Android-style global edge-back gesture.
 *
 * Dual-compiled in XNU (KERNEL) and userspace / host ASan+UBSan tests (!KERNEL).
 * Zero floating-point types; fixed-size, explicitly aligned POD structures.
 */
#ifndef _SYS_REDWOOD_EDGEBACK_H_
#define _SYS_REDWOOD_EDGEBACK_H_

#include <stdint.h>

#ifdef KERNEL
#include <sys/ioccom.h>
#else
#if defined(__APPLE__) || defined(__linux__)
#include <sys/ioctl.h>
#endif
#endif

#define RW_EB_DEVICE                    "/dev/redwood-edgeback"
#define RW_EB_ABI_VERSION               1u

/* Active edge mask bits */
#define RW_EB_EDGE_LEFT                 (1u << 0)
#define RW_EB_EDGE_RIGHT                (1u << 1)
#define RW_EB_EDGE_BOTH                 (RW_EB_EDGE_LEFT | RW_EB_EDGE_RIGHT)

/* UIInterfaceOrientation values (UIApplication.h) */
#define RW_EB_ORIENT_PORTRAIT           1u
#define RW_EB_ORIENT_UPSIDE_DOWN        2u
#define RW_EB_ORIENT_LANDSCAPE_RIGHT    3u      /* UIDeviceOrientationLandscapeLeft (earpiece left) */
#define RW_EB_ORIENT_LANDSCAPE_LEFT     4u      /* UIDeviceOrientationLandscapeRight (earpiece right) */

/* Landscape anti-mistouch policy */
#define RW_EB_LANDSCAPE_OFF             0u
#define RW_EB_LANDSCAPE_DOUBLE_SWIPE    1u      /* AOSP/HyperOS landscape 2nd-swipe confirm */
#define RW_EB_LANDSCAPE_IMMEDIATE       2u

/* Runtime SpringBoard context flags */
#define RW_EB_CTX_SCREEN_OFF            (1u << 0)
#define RW_EB_CTX_LOCKED                (1u << 1)
#define RW_EB_CTX_HOME_SCREEN           (1u << 2)
#define RW_EB_CTX_OVERLAY_OPEN          (1u << 3)
#define RW_EB_CTX_APP_EXCLUDED          (1u << 4)
#define RW_EB_CTX_KEYBOARD_UP           (1u << 5)

/* Kernel -> SpringBoard UI event kinds */
#define RW_EB_EVT_START                 1u
#define RW_EB_EVT_UPDATE                2u
#define RW_EB_EVT_ARMED                 3u
#define RW_EB_EVT_UNARMED               4u
#define RW_EB_EVT_COMMIT                5u
#define RW_EB_EVT_CANCEL                6u
#define RW_EB_EVT_LANDSCAPE_HINT        7u

/* UI event flag bits */
#define RW_EB_UI_EVT_FLAG_FLICK         (1u << 0)
#define RW_EB_UI_EVT_FLAG_LANDSCAPE     (1u << 1)
#define RW_EB_UI_EVT_FLAG_DOUBLE_CONF   (1u << 2)

/* Haptic preset levels */
#define RW_EB_HAPTIC_OFF                0u
#define RW_EB_HAPTIC_LIGHT              1u
#define RW_EB_HAPTIC_MEDIUM             2u
#define RW_EB_HAPTIC_CRISP              3u

/* State machine states (reported in rw_edgeback_stats.state) */
#define RW_EB_STATE_IDLE                0u
#define RW_EB_STATE_PENDING             1u
#define RW_EB_STATE_DRAGGING            2u
#define RW_EB_STATE_ARMED               3u
#define RW_EB_STATE_PASSTHROUGH         4u
#define RW_EB_STATE_SUPPRESSED          5u

struct rw_edgeback_config {
	uint32_t version;                       /* RW_EB_ABI_VERSION */
	uint32_t enabled;                       /* 0=disabled, 1=enabled */
	uint32_t edge_mask;                     /* RW_EB_EDGE_* */
	uint32_t edge_width_pt;                 /* 12..40 pt (default 22) */
	uint32_t slop_pt;                       /* 5..20 pt (default 10) */
	uint32_t arm_dist_pt;                   /* 18..64 pt (default 34) */
	uint32_t cancel_hyst_pt;                /* 4..24 pt (default 12) */
	uint32_t top_exclude_permille;          /* 50..400 (default 140) */
	uint32_t bottom_exclude_permille;       /* 40..400 (default 120) */
	uint32_t kb_bottom_exclude_permille;    /* 250..600 (default 420) */
	uint32_t avoid_keyboard;                /* 0/1 (default 1) */
	uint32_t landscape_mode;                /* RW_EB_LANDSCAPE_* (default DOUBLE_SWIPE) */
	uint32_t disable_on_home;               /* 0/1 (default 1) */
	uint32_t haptic_strength;               /* RW_EB_HAPTIC_* (default MEDIUM) */
	uint32_t pending_timeout_ms;            /* 40..180 ms (default 95) */
	uint32_t double_swipe_window_ms;        /* 800..4000 ms (default 2000) */
	uint32_t accept_synth_input;            /* 0=hw driver only (default), 1=also touch_write() */
	uint32_t reserved;
};

struct rw_edgeback_context {
	uint32_t version;                       /* RW_EB_ABI_VERSION */
	uint32_t orientation;                   /* RW_EB_ORIENT_* */
	uint32_t flags;                         /* RW_EB_CTX_* */
	uint32_t reserved;
};

struct rw_edgeback_ui_event {
	uint64_t time_ns;
	uint32_t seq;
	uint8_t  kind;                          /* RW_EB_EVT_* */
	uint8_t  side;                          /* RW_EB_EDGE_LEFT or RW_EB_EDGE_RIGHT */
	uint8_t  orientation;                   /* RW_EB_ORIENT_* */
	uint8_t  armed;                         /* 0 or 1 */
	uint16_t progress_permille;             /* 0..1500 */
	uint16_t ui_y_permille;                 /* current logical Y 0..1000 */
	uint16_t pull_pt_x10;                   /* inward pull in tenths of pt */
	uint16_t ui_start_y_permille;           /* initial logical Y 0..1000 */
	uint32_t flags;                         /* RW_EB_UI_EVT_FLAG_* */
	uint32_t reserved;
};

struct rw_edgeback_stats {
	uint32_t enabled;
	uint32_t ui_attached;
	uint32_t context_flags;
	uint32_t orientation;
	uint32_t state;
	uint32_t synth_active;
	uint32_t touches_seen;
	uint32_t edge_candidates;
	uint32_t flushed_tap;
	uint32_t flushed_vertical;
	uint32_t flushed_outward;
	uint32_t flushed_timeout;
	uint32_t flushed_multitouch;
	uint32_t gestures_started;
	uint32_t gestures_armed;
	uint32_t gestures_unarmed;
	uint32_t commits;
	uint32_t commits_flick;
	uint32_t cancels;
	uint32_t landscape_hints;
	uint32_t landscape_confirms;
	uint32_t synth_started;
	uint32_t synth_aborted;
	uint32_t context_bypasses;
	uint32_t ui_events_emitted;
	uint32_t ui_events_dropped;
	uint32_t haptics_fired;
	uint32_t reserved;
};

struct rw_edgeback_synth_req {
	uint32_t orientation;                   /* 0 -> use current context orientation */
	uint32_t ui_y_permille;                 /* 0 -> default 380 */
};

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(struct rw_edgeback_config) == 72u, "rw_edgeback_config ABI must be 72 bytes");
_Static_assert(sizeof(struct rw_edgeback_context) == 16u, "rw_edgeback_context ABI must be 16 bytes");
_Static_assert(sizeof(struct rw_edgeback_ui_event) == 32u, "rw_edgeback_ui_event ABI must be 32 bytes");
_Static_assert(sizeof(struct rw_edgeback_stats) == 112u, "rw_edgeback_stats ABI must be 112 bytes");
_Static_assert(sizeof(struct rw_edgeback_synth_req) == 8u, "rw_edgeback_synth_req ABI must be 8 bytes");
#endif

#if defined(_IO) && defined(_IOR) && defined(_IOW)
#define RW_EB_IOC_SET_CONFIG            _IOW('E', 1, struct rw_edgeback_config)
#define RW_EB_IOC_GET_CONFIG            _IOR('E', 2, struct rw_edgeback_config)
#define RW_EB_IOC_SET_CONTEXT           _IOW('E', 3, struct rw_edgeback_context)
#define RW_EB_IOC_GET_STATS             _IOR('E', 4, struct rw_edgeback_stats)
#define RW_EB_IOC_TEST_SYNTH            _IOW('E', 5, struct rw_edgeback_synth_req)
#endif

#ifdef KERNEL
void redwood_edgeback_init(void);
bool redwood_edgeback_filter(uint32_t type, uint32_t finger, uint32_t x, uint32_t y,
    uint64_t time_mach, bool from_driver);
#endif

#endif /* _SYS_REDWOOD_EDGEBACK_H_ */
