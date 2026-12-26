/* SPDX-License-Identifier: MPL-2.0 */
#ifndef HAKIOS_POWERLOG_CORE_H
#define HAKIOS_POWERLOG_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define HAKIOS_PL_MAX_RULES       64u
#define HAKIOS_PL_MAX_RULE_LEN    64u
#define HAKIOS_PL_WATCHDOG_WIN_MS 10000ULL
#define HAKIOS_PL_WATCHDOG_STREAK 3u

typedef enum {
	HAKIOS_PL_MODE_CURATED = 0,
	HAKIOS_PL_MODE_DIAG    = 1,
} hakios_pl_mode_t;

typedef struct {
	hakios_pl_mode_t mode;
	bool             log_ops;
	uint32_t         allow_cnt;
	uint32_t         deny_cnt;
	char             allow_rules[HAKIOS_PL_MAX_RULES][HAKIOS_PL_MAX_RULE_LEN];
	char             deny_rules[HAKIOS_PL_MAX_RULES][HAKIOS_PL_MAX_RULE_LEN];
} hakios_pl_config_t;

typedef struct {
	uint64_t last_wall_ms;
	uint64_t last_cpu_us;
	uint32_t hot_streak;
	bool     initialized;
} hakios_pl_watchdog_t;

static inline bool
hakios_pl_prefix_match(const char *name, const char *pat)
{
	if (name == NULL || pat == NULL || pat[0] == '\0') {
		return false;
	}
	size_t plen = strlen(pat);
	if (pat[plen - 1u] == '*') {
		return strncmp(name, pat, plen - 1u) == 0;
	}
	return strcmp(name, pat) == 0;
}

static inline void
hakios_pl_config_init(hakios_pl_config_t *cfg)
{
	if (cfg == NULL) {
		return;
	}
	memset(cfg, 0, sizeof(*cfg));
	cfg->mode = HAKIOS_PL_MODE_CURATED;
}

static inline bool
hakios_pl_add_rule(char dst[][HAKIOS_PL_MAX_RULE_LEN], uint32_t *cnt, const char *val, size_t len)
{
	if (dst == NULL || cnt == NULL || val == NULL || len == 0u || *cnt >= HAKIOS_PL_MAX_RULES) {
		return false;
	}
	if (len >= HAKIOS_PL_MAX_RULE_LEN) {
		len = HAKIOS_PL_MAX_RULE_LEN - 1u;
	}
	memcpy(dst[*cnt], val, len);
	dst[*cnt][len] = '\0';
	(*cnt)++;
	return true;
}

static inline void
hakios_pl_config_parse(hakios_pl_config_t *cfg, const char *text)
{
	if (cfg == NULL || text == NULL) {
		return;
	}
	const char *p = text;
	while (*p != '\0') {
		while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
			p++;
		}
		if (*p == '\0') {
			break;
		}
		const char *line = p;
		while (*p != '\0' && *p != '\r' && *p != '\n') {
			p++;
		}
		size_t len = (size_t)(p - line);
		while (len > 0u && (line[len - 1u] == ' ' || line[len - 1u] == '\t')) {
			len--;
		}
		if (len == 0u || line[0] == '#') {
			continue;
		}
		if (len > 5u && strncmp(line, "mode=", 5u) == 0) {
			if (len == 9u && strncmp(line + 5u, "diag", 4u) == 0) {
				cfg->mode = HAKIOS_PL_MODE_DIAG;
				cfg->log_ops = true;
			} else if (len == 12u && strncmp(line + 5u, "curated", 7u) == 0) {
				cfg->mode = HAKIOS_PL_MODE_CURATED;
			}
		} else if (len == 5u && strncmp(line, "log=1", 5u) == 0) {
			cfg->log_ops = true;
		} else if (len == 5u && strncmp(line, "log=0", 5u) == 0) {
			cfg->log_ops = false;
		} else if (len > 5u && strncmp(line, "deny=", 5u) == 0) {
			(void)hakios_pl_add_rule(cfg->deny_rules, &cfg->deny_cnt, line + 5u, len - 5u);
		} else if (len > 6u && strncmp(line, "allow=", 6u) == 0) {
			(void)hakios_pl_add_rule(cfg->allow_rules, &cfg->allow_cnt, line + 6u, len - 6u);
		}
	}
}

/* operators that need Apple's own hardware (SMC, IOReport, baseband, thermal), which is missing here: they loop and fill a core */
static inline bool
hakios_pl_is_default_denied(const char *cls_name)
{
	static const char *const kDeny[] = {
		"PLIOReport*",
		"PLSMC*",
		"PLPMU*",
		"PLMav*",
		"PLBaseband*",
		"PLBB*",
		"PLCLPC*",
		"PLCoalition*",
		"PLSoC*",
		"PLSubmission*",
		"PLDiagnostic*",
		"PLSensor*",
		"PLAOP*",
		"PLARKit*",
		"PLDisplay*",
		"PLSleepWake*",
		"PLThermal*",
		"PLGasGauge*",
		"PLCamera*",
		"PLNfc*",
		"PLRendering*",
		"PLVideo*",
		"PLAudio*",
		"PLBluetooth*",
		"PLWifi*",
		"PLLocation*",
		"PLProximity*",
		"PLButton*",
		"PLPerformance*",
		"PLFSEvent*",
		"PLNetwork*",
		"PLProcessNetwork*",
		"PLProcessMonitor*",
	};
	for (size_t i = 0u; i < sizeof(kDeny) / sizeof(kDeny[0]); i++) {
		if (hakios_pl_prefix_match(cls_name, kDeny[i])) {
			return true;
		}
	}
	return false;
}

/* only what the battery graph, charging, screen on/off, use by app and the XPC queries need */
static inline bool
hakios_pl_is_default_allowed(const char *cls_name)
{
	static const char *const kAllow[] = {
		"PLStorage*",
		"PLAccounting*",
		"PLBattery*",
		"PLBLD*",
		"PLScreenState*",
		"PLApplication*",
		"PLAppTime*",
		"PLAggregate*",
		"PLSpringBoard*",
		"PLXPC*",
		"PLCore*",
		"PLConfig*",
		"PLUsageTracking*",
		"PLUserActiveState*",
		"PPSStorage*",
		"PPSSQL*",
	};
	for (size_t i = 0u; i < sizeof(kAllow) / sizeof(kAllow[0]); i++) {
		if (hakios_pl_prefix_match(cls_name, kAllow[i])) {
			return true;
		}
	}
	return false;
}

static inline bool
hakios_pl_op_allowed(const char *cls_name, const hakios_pl_config_t *cfg)
{
	if (cls_name == NULL || cls_name[0] == '\0') {
		return false;
	}
	if (cfg != NULL) {
		for (uint32_t i = 0u; i < cfg->deny_cnt; i++) {
			if (hakios_pl_prefix_match(cls_name, cfg->deny_rules[i])) {
				return false;
			}
		}
		for (uint32_t i = 0u; i < cfg->allow_cnt; i++) {
			if (hakios_pl_prefix_match(cls_name, cfg->allow_rules[i])) {
				return true;
			}
		}
		if (cfg->mode == HAKIOS_PL_MODE_DIAG) {
			return true;
		}
	}
	if (hakios_pl_is_default_denied(cls_name)) {
		return false;
	}
	if (hakios_pl_is_default_allowed(cls_name)) {
		return true;
	}
	/* an operator not named above is not let through: it might poll a device that is missing */
	return false;
}

static inline bool
hakios_pl_is_target_process(const char *prog)
{
	if (prog == NULL) {
		return false;
	}
	return strcmp(prog, "PerfPowerServices") == 0 ||
	       strcmp(prog, "PerfPowerServicesExtended") == 0 ||
	       strcmp(prog, "powerlogHelperd") == 0;
}

static inline void
hakios_pl_watchdog_init(hakios_pl_watchdog_t *wd)
{
	if (wd != NULL) {
		memset(wd, 0, sizeof(*wd));
	}
}

/*
 * True once the process used 85 % of a core or more in 3 windows in a row (10 s each): it should exit.
 */
static inline bool
hakios_pl_watchdog_step(hakios_pl_watchdog_t *wd, uint64_t wall_ms, uint64_t cpu_us,
                        uint64_t *out_delta_cpu_us, uint64_t *out_delta_wall_ms)
{
	if (wd == NULL) {
		return false;
	}
	if (!wd->initialized || wall_ms <= wd->last_wall_ms || cpu_us < wd->last_cpu_us) {
		wd->last_wall_ms = wall_ms;
		wd->last_cpu_us = cpu_us;
		wd->hot_streak = 0u;
		wd->initialized = true;
		if (out_delta_cpu_us != NULL) *out_delta_cpu_us = 0ULL;
		if (out_delta_wall_ms != NULL) *out_delta_wall_ms = 0ULL;
		return false;
	}
	uint64_t dwall = wall_ms - wd->last_wall_ms;
	uint64_t dcpu = cpu_us - wd->last_cpu_us;
	wd->last_wall_ms = wall_ms;
	wd->last_cpu_us = cpu_us;
	if (out_delta_cpu_us != NULL) *out_delta_cpu_us = dcpu;
	if (out_delta_wall_ms != NULL) *out_delta_wall_ms = dwall;

	if (dwall < 1000ULL) {
		return false;
	}
	uint64_t trip_us = dwall * 850ULL; /* 85 % of a core */
	if (dcpu >= trip_us) {
		wd->hot_streak++;
		if (wd->hot_streak >= HAKIOS_PL_WATCHDOG_STREAK) {
			return true;
		}
	} else {
		wd->hot_streak = 0u;
	}
	return false;
}

#endif /* HAKIOS_POWERLOG_CORE_H */
