/*
 * This file is part of dsp.
 *
 * Copyright (c) 2020-2026 Michael Barbour <barbour.michael.0@gmail.com>
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
*/

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define DSP_MATRIX4_COMMON_H_NO_STATIC_FUNCTIONS
#include "matrix4_common.h"
#include "delay.h"

#define CHANNEL_LAYOUT_DEF(NF, NS) { \
	.name = XSTR(NF) "/" XSTR(NS), \
	.id = CHANNEL_LAYOUT_ ## NF ## _ ## NS, \
	.nf = NF, .ns = NS \
}
static const struct channel_layout_info ch_layout_info[] = {
	CHANNEL_LAYOUT_DEF(2, 2),
	CHANNEL_LAYOUT_DEF(2, 4),
};

static const struct channel_layout_info * get_channel_layout(const char *name)
{
	for (int i = 0; i < LENGTH(ch_layout_info); ++i) {
		if (strcmp(ch_layout_info[i].name, name) == 0)
			return &ch_layout_info[i];
	}
	return NULL;
}

static int optcmp(const char *opt, const char *name, char sep)
{
	size_t len = strlen(name);
	if (len > 1 && name[len-1] == sep)
		return (strncmp(opt, name, len-1) == 0 && (opt[len-1] == '\0' || opt[len-1] == sep));
	return (strcmp(opt, name) == 0);
}

static void set_fb_stop_default(struct matrix4_config *config)
{
	switch (config->fb_type) {
	case CAPN_FILTER_BUTTERWORTH:
		config->fb_stop[0] = 0.0;
		config->fb_stop[1] = 0.0;
		break;
	case CAPN_FILTER_CHEBYSHEV1:
	case CAPN_FILTER_CHEBYSHEV2:
		config->fb_stop[0] = 25.0;
		config->fb_stop[1] = 0.0;
		break;
	case CAPN_FILTER_ELLIPTIC:
		config->fb_stop[0] = 35.0;
		config->fb_stop[1] = 50.0;
		break;
	}
}

#define is_opt(opt, name)     optcmp(opt, name, '=')
#define is_opt_arg(opt, name) optcmp(opt, name, ':')
#define HANDLE_BOOLEAN_ARG2(s, opt_arg, true_val, false_val) \
	do { \
		size_t opt_arg_len = strlen(opt_arg); \
		if (opt_arg_len == 0 || strncasecmp(opt_arg, "true", opt_arg_len) == 0) (s) = (true_val); \
		else if (strncasecmp(opt_arg, "false", opt_arg_len) == 0) (s) = (false_val); \
		else { \
			LOG_FMT(LL_ERROR, "%s: error: unrecognized argument to option '%s': %s", ei->name, opt, opt_arg); \
			goto opt_fail; \
		} \
	} while (0)
#define HANDLE_BOOLEAN_ARG(s, opt_arg) HANDLE_BOOLEAN_ARG2(s, opt_arg, 1, 0)
#define CALC_LOOKAHEAD_FRAMES(x, fs) TIME_TO_FRAMES(EVENT_SAMPLE_TIME + RISE_TIME_FAST*(x), fs)

int matrix4_config_init(const struct effect_info *ei, const struct stream_info *istream, const char *channel_selector,
	const char *dir, int argc, const char *const *argv, int is_mb, struct matrix4_config *config)
{
	double surr_level[2] = {NAN, NAN};
	char *endptr, *opt_str = NULL;

	if (istream->fs < 32000) {
		dsp_perror(DSP_ERANGE, ei->name, "input sample rate");
		return 1;
	}
	if (num_bits_set(channel_selector, istream->channels) != 2) {
		dsp_perror(DSP_ERANGE, ei->name, "input channels must be 2");
		return 1;
	}

	/* set config defaults */
	config->status_type = LOGLEVEL(LL_VERBOSE) ? STATUS_TYPE_BARS : STATUS_TYPE_NONE;
	config->lookahead_frames = CALC_LOOKAHEAD_FRAMES((is_mb)?LOOKAHEAD_MB_DEFAULT:LOOKAHEAD_DEFAULT, istream->fs);
	config->rear_ev_mask = (is_mb) ? REAR_EVENT_MASK_MB_DEFAULT : REAR_EVENT_MASK_DEFAULT;
	config->shelf_mult = SHELF_MULT_DEFAULT;
	config->shelf_f0 = SHELF_F0_DEFAULT;
	config->lowpass_f0 = LOWPASS_F0_DEFAULT;
	config->lowpass_order = LOWPASS_ORDER_DEFAULT;
	config->contour_pwrcmp[0] = CT_PWRCMP_SHELF_DEFAULT;
	config->contour_pwrcmp[1] = CT_PWRCMP_LP_DEFAULT;
	config->contour_pwrcmp[2] = CT_PWRCMP_SENS_DEFAULT;
	config->do_phase_flip = -1;
	config->use_fir_p = USE_FIR_P_DEFAULT;
	config->do_dpwr_decouple = DO_DPWR_DECOUPLE_DEFAULT;
	config->dp_mode = DIRECT_PATH_MODE_DEFAULT;
	config->fb_type = FILTER_BANK_TYPE_DEFAULT;
	config->uev_action = (is_mb) ? UEV_ACTION_MB_DEFAULT : UNALIGNED_EVENT_ACTION_NONE;
	set_fb_stop_default(config);
	memset(config->fb_id, 0, sizeof(config->fb_id));
	config->matrix_rs = MATRIX_RS_DEFAULT;
	config->matrix_adj[0] = MATRIX_ADJ0_DEFAULT;
	config->matrix_adj[1] = MATRIX_ADJ1_DEFAULT;
	config->channel_layout = &ch_layout_info[0];
	config->do_xtc = (is_mb) ? DO_XTC_MB_DEFAULT : 0;
	config->xtc_gain = XTC_GAIN_DEFAULT;
	config->xtc_itd = XTC_ITD_DEFAULT;
	config->xtc_bp[0] = XTC_BP_FL_DEFAULT;
	config->xtc_bp[1] = XTC_BP_FH_DEFAULT;

	/* parse args */
	for (int i = 1; i < argc; ++i) {
		double tmp_surr_level = strtod(argv[i], &endptr);
		if (*endptr == '\0' || *endptr == '/') {
			if (endptr != argv[i])
				surr_level[0] = tmp_surr_level;
			if (*endptr == '/') {
				const char *arg = endptr+1;
				surr_level[1] = strtod(arg, &endptr);
				CHECK_ENDPTR(arg, endptr, "surround_level_rear", return 1);
			}
			else if (!isnan(surr_level[0]))
				surr_level[1] = MINIMUM(surr_level[0]+6.02, 0.0);
			if (i != argc-1) {
				print_effect_usage(ei);
				return 1;
			}
		}
		else {
			opt_str = strdup(argv[i]);
			if (check_alloc(__func__, opt_str)) goto opt_fail;
			char *opt = opt_str, *next_opt, *endptr;
			while (*opt != '\0') {
				next_opt = isolate(opt, ',');
				opt = trim_whitespace(opt);
				if (*opt == '\0') /* do nothing */;
				else if (is_opt(opt, "status=")) {
					char *opt_arg = isolate(opt, '=');
					if (*opt_arg == '\0' || strcmp(opt_arg, "bars") == 0)
						config->status_type = STATUS_TYPE_BARS;
					else if (strcmp(opt_arg, "text") == 0)
						config->status_type = STATUS_TYPE_TEXT;
					else if (strcmp(opt_arg, "none") == 0)
						config->status_type = STATUS_TYPE_NONE;
					else {
						LOG_FMT(LL_ERROR, "%s: error: unrecognized status type: %s", ei->name, opt_arg);
						goto opt_fail;
					}
				}
				else if (is_opt(opt, "layout=")) {
					char *opt_arg = isolate(opt, '=');
					if (*opt_arg == '\0') goto needs_arg;
					if (!(config->channel_layout = get_channel_layout(opt_arg))) {
						LOG_FMT(LL_ERROR, "%s: error: unrecognized channel layout: %s", ei->name, opt_arg);
						goto opt_fail;
					}
				}
				else if (is_opt(opt, "matrix=")) {
					char *opt_arg = isolate(opt, '=');
					if (*opt_arg == '\0') goto needs_arg;
					if (is_opt_arg(opt_arg, "v1"))
						config->matrix_rs = 0.0;
					else if (is_opt_arg(opt_arg, "v2")) {
						config->matrix_rs = 1.0;
						config->matrix_adj[1] = config->matrix_adj[0] = 0.0;
					}
					else if (is_opt_arg(opt_arg, "v3")) {
						config->matrix_rs = 1.0;
						config->matrix_adj[1] = config->matrix_adj[0] = 1.0;
					}
					else if (is_opt_arg(opt_arg, "v4:")) {
						config->matrix_rs = 1.0;
						config->matrix_adj[0] = MATRIX_ADJ0_DEFAULT;
						config->matrix_adj[1] = MATRIX_ADJ1_DEFAULT;
						char *opt_subarg = isolate(opt_arg, ':');
						char *opt_subarg1 = isolate(opt_subarg, ':');
						if (*opt_subarg != '\0') {
							const double v = strtod(opt_subarg, &endptr);
							CHECK_ENDPTR(opt_subarg, endptr, "matrix: v4: adj", goto opt_fail);
							CHECK_RANGE(v >= 0.0 && v <= 1.0, "matrix: v4: adj", goto opt_fail);
							config->matrix_adj[0] = v;
						}
						if (*opt_subarg1 != '\0') {
							const double v = strtod(opt_subarg1, &endptr);
							CHECK_ENDPTR(opt_subarg1, endptr, "matrix: v4: adj_dir", goto opt_fail);
							CHECK_RANGE(v >= 0.0 && v <= 1.0, "matrix: v4: adj_dir", goto opt_fail);
							config->matrix_adj[1] = v;
						}
					}
					else {
						LOG_FMT(LL_ERROR, "%s: error: unrecognized matrix identifier: %s", ei->name, opt_arg);
						goto opt_fail;
					}
				}
				else if (is_opt(opt, "shelf=")) {
					char *opt_arg = isolate(opt, '=');
					if (*opt_arg == '\0') goto needs_arg;
					char *opt_subarg = isolate(opt_arg, ':');
					char *opt_subarg1 = isolate(opt_subarg, ':');
					if (*opt_arg != '\0') {
						if (strcmp(opt_arg, "none") == 0) config->shelf_mult = 1.0;
						else {
							double shelf_gain = strtod(opt_arg, &endptr);
							CHECK_ENDPTR(opt_arg, endptr, "shelf: gain", goto opt_fail);
							if (shelf_gain > 0.0)
								LOG_FMT(LL_ERROR, "%s: warning: shelf gain probably shouldn't be greater than 0dB", ei->name);
							config->shelf_mult = pow(10.0, shelf_gain / 20.0);
						}
					}
					if (*opt_subarg != '\0') {
						config->shelf_f0 = parse_freq(opt_subarg, &endptr);
						CHECK_ENDPTR(opt_subarg, endptr, "shelf: f0", goto opt_fail);
						CHECK_RANGE(config->shelf_f0 >= 100.0 && config->shelf_f0 <= 6000.0, "shelf: f0", goto opt_fail);
					}
					if (*opt_subarg1 != '\0') {
						config->contour_pwrcmp[0] = strtod(opt_subarg1, &endptr);
						CHECK_ENDPTR(opt_subarg1, endptr, "shelf: pwrcmp", goto opt_fail);
						CHECK_RANGE(config->contour_pwrcmp[0] >= 0.0 && config->contour_pwrcmp[0] <= 1.0, "shelf: pwrcmp", goto opt_fail);
						LOG_FMT(LL_ERROR, "%s: warning: shelf: pwrcmp argument deprecated; use contour_pwrcmp option instead", ei->name);
					}
				}
				else if (is_opt(opt, "lowpass=")) {
					char *opt_arg = isolate(opt, '=');
					if (*opt_arg == '\0') goto needs_arg;
					char *opt_subarg = isolate(opt_arg, ':');
					if (strcmp(opt_arg, "none") == 0) config->lowpass_f0 = 0.0;
					else if (*opt_arg != '\0') {
						config->lowpass_f0 = parse_freq(opt_arg, &endptr);
						CHECK_ENDPTR(opt_arg, endptr, "lowpass: f0", goto opt_fail);
						CHECK_FREQ(config->lowpass_f0, istream->fs, "lowpass: f0", goto opt_fail);
					}
					if (*opt_subarg != '\0') {
						config->lowpass_order = strtod(opt_subarg, &endptr);
						CHECK_ENDPTR(opt_subarg, endptr, "lowpass: order", goto opt_fail);
						CHECK_RANGE(config->lowpass_order >= 0.1 && config->lowpass_order <= 1.0, "lowpass: order", goto opt_fail);
					}
				}
				else if (is_opt(opt, "contour_pwrcmp=")) {
					const char *opt_names[3] = { "contour_pwrcmp: shelf", "contour_pwrcmp: lowpass", "contour_pwrcmp: sens" };
					char *opt_args[3] = { isolate(opt, '=') };
					if (*opt_args[0] == '\0') goto needs_arg;
					for (int k = 1; k < LENGTH(opt_args); ++k)
						opt_args[k] = isolate(opt_args[k-1], ':');
					for (int k = 0; k < LENGTH(opt_args); ++k) {
						if (*opt_args[k] == '\0') continue;
						config->contour_pwrcmp[k] = strtod(opt_args[k], &endptr);
						CHECK_ENDPTR(opt_args[k], endptr, opt_names[k], goto opt_fail);
						CHECK_RANGE(config->contour_pwrcmp[k] >= 0.0 && config->contour_pwrcmp[k] <= 1.0, opt, goto opt_fail);
					}
				}
				else if (is_opt(opt, "phase_flip=")) {
					char *opt_arg = isolate(opt, '=');
					HANDLE_BOOLEAN_ARG(config->do_phase_flip, opt_arg);
				}
				else if (is_opt(opt, "signal=")) {
					char *opt_arg = isolate(opt, '=');
					HANDLE_BOOLEAN_ARG(config->enable_signal, opt_arg);
				}
				else if (is_opt(opt, "direct_path=")) {
					char *opt_arg = isolate(opt, '=');
					if (strcmp(opt_arg, "event") == 0) config->dp_mode = DIRECT_PATH_EVENT;
					else if (strcmp(opt_arg, "static") == 0) config->dp_mode = DIRECT_PATH_STATIC;
					else HANDLE_BOOLEAN_ARG2(config->dp_mode, opt_arg, DIRECT_PATH_EVENT, DIRECT_PATH_NONE);
				}
				else if (is_opt(opt, "rear_event_mask=")) {
					char *opt_arg = isolate(opt, '=');
					if (*opt_arg == '\0') goto needs_arg;
					config->rear_ev_mask = strtod(opt_arg, &endptr);
					CHECK_ENDPTR(opt_arg, endptr, opt, goto opt_fail);
					CHECK_RANGE(config->rear_ev_mask >= 0.0 && config->rear_ev_mask <= 100.0, opt, goto opt_fail);
				}
				else if (is_opt(opt, "unaligned_event_action=")) {
					char *opt_arg = isolate(opt, '=');
					if (!is_mb) goto mb_only;
					if (*opt_arg == '\0') goto needs_arg;
					if (strcmp(opt_arg, "none") == 0)
						config->uev_action = UNALIGNED_EVENT_ACTION_NONE;
					else if (strcmp(opt_arg, "neutralize") == 0)
						config->uev_action = UNALIGNED_EVENT_ACTION_NEUTRALIZE;
					else if (strcmp(opt_arg, "align") == 0)
						config->uev_action = UNALIGNED_EVENT_ACTION_ALIGN;
					else {
						LOG_FMT(LL_ERROR, "%s: error: unrecognized unaligned event action: %s", ei->name, opt_arg);
						goto opt_fail;
					}
				}
				else if (is_opt(opt, "xtc=")) {
					char *opt_arg = isolate(opt, '=');
					if (!is_mb) goto mb_only;
					if (strcmp(opt_arg, "none") == 0) config->do_xtc = 0;
					else {
						config->do_xtc = 1;
						char *opt_subarg = isolate(opt_arg, ':');
						char *opt_subarg1 = isolate(opt_subarg, ':');
						char *opt_subarg2 = isolate(opt_subarg1, '-');
						if (*opt_arg != '\0') {
							config->xtc_gain = pow(10.0, strtod(opt_arg, &endptr)/-20.0);
							CHECK_ENDPTR(opt_arg, endptr, "xtc: ild", goto opt_fail);
							CHECK_RANGE(config->xtc_gain <= 0.8 && config->xtc_gain >= 1e-2, "xtc: ild", goto opt_fail);
						}
						if (*opt_subarg != '\0') {
							config->xtc_itd = strtod(opt_subarg, &endptr);
							CHECK_ENDPTR(opt_subarg, endptr, "xtc: itd", goto opt_fail);
							CHECK_RANGE(config->xtc_itd <= 1000.0 && config->xtc_itd >= 40.0, "xtc: itd", goto opt_fail);
						}
						if (*opt_subarg1 != '\0') {
							config->xtc_bp[0] = parse_freq(opt_subarg1, &endptr);
							CHECK_ENDPTR(opt_subarg1, endptr, "xtc: fl", goto opt_fail);
							CHECK_RANGE(config->xtc_bp[0] <= 1000.0 && config->xtc_bp[0] >= 0.0, "xtc: fl", goto opt_fail);
						}
						if (*opt_subarg2 != '\0') {
							config->xtc_bp[1] = parse_freq(opt_subarg2, &endptr);
							CHECK_ENDPTR(opt_subarg2, endptr, "xtc: fh", goto opt_fail);
							CHECK_RANGE(config->xtc_bp[1] <= 10000.0 && config->xtc_bp[1] >= 2000.0, "xtc: fh", goto opt_fail);
						}
					}
				}
				else if (is_opt(opt, "filter_bank=")) {
					char *opt_arg = isolate(opt, '=');
					if (!is_mb) goto mb_only;
					if (*opt_arg == '\0') goto needs_arg;
					strncpy(config->fb_id, opt_arg, LENGTH(config->fb_id)-1);
				}
				else if (is_opt(opt, "filter_type=")) {
					char *opt_arg = isolate(opt, '=');
					if (!is_mb) goto mb_only;
					if (*opt_arg == '\0') goto needs_arg;
					if (is_opt_arg(opt_arg, "butterworth"))
						config->fb_type = CAPN_FILTER_BUTTERWORTH;
					else if (is_opt_arg(opt_arg, "chebyshev1:"))
						config->fb_type = CAPN_FILTER_CHEBYSHEV1;
					else if (is_opt_arg(opt_arg, "chebyshev2:"))
						config->fb_type = CAPN_FILTER_CHEBYSHEV2;
					else if (is_opt_arg(opt_arg, "elliptic:"))
						config->fb_type = CAPN_FILTER_ELLIPTIC;
					else {
						LOG_FMT(LL_ERROR, "%s: error: unrecognized filter bank type: %s", ei->name, opt_arg);
						goto opt_fail;
					}
					set_fb_stop_default(config);
					char *opt_subarg = isolate(opt_arg, ':'), *opt_subarg1;
					if (*opt_subarg != '\0') {
						switch (config->fb_type) {
						case CAPN_FILTER_CHEBYSHEV1:
						case CAPN_FILTER_CHEBYSHEV2:
							config->fb_stop[0] = strtod(opt_subarg, &endptr);
							CHECK_ENDPTR(opt_subarg, endptr, "stop_dB", goto opt_fail);
							if (config->fb_stop[0] < 10.0) {
								LOG_FMT(LL_ERROR, "%s: error: %s: stopband attenuation must be at least 10dB", ei->name, opt_arg);
								goto opt_fail;
							}
							break;
						case CAPN_FILTER_ELLIPTIC:
							opt_subarg1 = isolate(opt_subarg, ':');
							config->fb_stop[0] = strtod(opt_subarg, &endptr);
							CHECK_ENDPTR(opt_subarg, endptr, "stop_dB", goto opt_fail);
							if (*opt_subarg1 != '\0') {
								config->fb_stop[1] = strtod(opt_subarg1, &endptr);
								CHECK_ENDPTR(opt_subarg1, endptr, "stop_dB", goto opt_fail);
							}
							else config->fb_stop[1] = config->fb_stop[0];
							if (config->fb_stop[0] < 20.0 || config->fb_stop[1] < 20.0) {
								LOG_FMT(LL_ERROR, "%s: error: %s: stopband attenuation must be at least 20dB", ei->name, opt_arg);
								goto opt_fail;
							}
							break;
						case CAPN_FILTER_BUTTERWORTH:
							break; /* no params */
						}
					}
				}
				else if (is_opt(opt, "use_fir_p=")) {
					char *opt_arg = isolate(opt, '=');
					HANDLE_BOOLEAN_ARG(config->use_fir_p, opt_arg);
					if (!is_mb) goto mb_only;
				}
				else if (is_opt(opt, "lookahead=")) {  /* undocumented; for testing */
					char *opt_arg = isolate(opt, '=');
					if (*opt_arg == '\0') goto needs_arg;
					double v = strtod(opt_arg, &endptr);
					CHECK_ENDPTR(opt_arg, endptr, opt, goto opt_fail);
					CHECK_RANGE(v >= 0.0 && v <= 2.0, opt, goto opt_fail);
					config->lookahead_frames = CALC_LOOKAHEAD_FRAMES(v, istream->fs);
				}
				else if (is_opt(opt, "dpwr_decouple=")) {  /* undocumented; for testing */
					char *opt_arg = isolate(opt, '=');
					HANDLE_BOOLEAN_ARG(config->do_dpwr_decouple, opt_arg);
				}
			#if DEBUG_POWER_ERROR
				else if (is_opt(opt, "pwr_err_file=")) {  /* undocumented; for testing */
					char *opt_arg = isolate(opt, '=');
					if (*opt_arg == '\0') goto needs_arg;
					char *path = construct_full_path(dir, opt_arg, istream->fs, 2);
					config->pwr_err_file = fopen(path, "w");
					if (!config->pwr_err_file) {
						LOG_FMT(LL_ERROR, "%s: error: could not open file for writing: %s", ei->name, path);
						free(path);
						goto opt_fail;
					}
					free(path);
				}
			#endif
				else {
					LOG_FMT(LL_ERROR, "%s: error: unrecognized option: %s", ei->name, opt);
					goto opt_fail;
					needs_arg:
					LOG_FMT(LL_ERROR, "%s: error: option requires argument: %s", ei->name, opt);
					goto opt_fail;
					mb_only:
					LOG_FMT(LL_ERROR, "%s: warning: ignoring option: %s", ei->name, opt);
				}
				opt = next_opt;
			}
			free(opt_str);
		}
	}
	if (config->do_phase_flip < 0)
		config->do_phase_flip = (config->dp_mode == DIRECT_PATH_STATIC) ? 0 : DO_PHASE_FLIP_DEFAULT;

	config->surr_mult[0] = (isnan(surr_level[0])) ? SURR_MULT_DEFAULT : pow(10.0, surr_level[0] / 20.0);
	config->surr_mult[1] = (isnan(surr_level[1])) ? SURR_MULT_REAR_DEFAULT : pow(10.0, surr_level[1] / 20.0);
	if (config->surr_mult[0] > 1.0 || config->surr_mult[1] > 1.0)
		LOG_FMT(LL_ERROR, "%s: warning: surround levels probably shouldn't be greater than 0dB", ei->name);
	if (config->surr_mult[0] > config->surr_mult[1])
		LOG_FMT(LL_ERROR, "%s: warning: surround_level_rear probably shouldn't be lower than surround_level", ei->name);

	config->c0 = config->c1 = -1;
	for (int i = 0; i < istream->channels; ++i) {
		if (GET_BIT(channel_selector, i)) {
			if (config->c0 == -1) config->c0 = i;
			else config->c1 = i;
		}
	}
	return 0;

	opt_fail:
	free(opt_str);
	return 1;
}

void smooth_state_init(struct smooth_state *sm, double fs)
{
	for (int i = 0; i < 4; ++i) ewma_init(&sm->env[i], fs, EWMA_RISE_TIME(ENV_SMOOTH_TIME));
	for (int i = 0; i < 4; ++i) ewma_init(&sm->pwr_env[i], fs, EWMA_RISE_TIME(ENV_SMOOTH_TIME));
}

#define DELAY_EST_VERBOSITY      0
#define DELAY_EST_OVERSAMPLE     2
#define DELAY_EST_POLYPHASE_TAPS 8
int delay_est_state_init(struct delay_est_state *de, int idx, double fs, double fc,
	double bw, double st_sc, double ev_fs, double ev_thr, double t_on_adj)
{
	de->fs = fs;
	de->tol = fs/(fc*16.0);                  /* ±22.5° at fc */
	de->ra_tol = fs/MAXIMUM(fc*64.0, 8e4);   /* ±5.625° at fc or ±12.5µs */
	de->bin_tol = fs/MAXIMUM(fc*16.0, 2e4);  /* ±22.5° at fc or ±50µs */
#if 1
	if (bw > 0.0) {
		de->thresh = 1.0/sqrt(1.0+bw*st_sc*(DELAY_EST_SAMPLE_TIME/1000.0));
		if (de->thresh > 0.9) de->thresh = 0.9;
		else if (de->thresh < 0.3) de->thresh = 0.3;
	}
	else de->thresh = 0.5;
	de->thresh *= M_PI_4;
#else
	de->thresh = M_PI/12;
#endif
	const double os_fs = fs*DELAY_EST_OVERSAMPLE;
	const double sample_time = st_sc*DELAY_EST_SAMPLE_TIME;
	const int sample_frames = TIME_TO_FRAMES(sample_time, fs);
	de->ws = 1000.0/(DELAY_EST_MAX_DELTA*os_fs);
	de->tos = 1000.0/(sample_time*ev_fs);
	de->ev_thr = MAXIMUM(ev_thr, 1.0);
	de->idx = idx;
	de->dt = TIME_TO_FRAMES(MINIMUM(DELAY_EST_MAX_DELTA+2700.0/fc, sample_time), os_fs) + 1;
	for (int i = 0; i < 2; ++i) ewma_init(&de->agc[i], os_fs, EWMA_RISE_TIME(63.0));
	for (int i = 0; i < 2; ++i) ewma_init(&de->sm[i], os_fs, EWMA_RISE_TIME(0.5));
	de->len = sample_frames + DELAY_EST_POLYPHASE_TAPS + (de->dt/DELAY_EST_OVERSAMPLE + (de->dt&(DELAY_EST_OVERSAMPLE-1)));
	de->os_len = (de->len-DELAY_EST_POLYPHASE_TAPS)*DELAY_EST_OVERSAMPLE;
	de->ev_lag = TIME_TO_FRAMES(MINIMUM(sample_time/2.0 + (DELAY_EST_POLYPHASE_TAPS/2)*1000/fs, EVENT_SAMPLE_TIME), ev_fs);
	de->t_on_adj = TIME_TO_FRAMES(t_on_adj, ev_fs);
#if DELAY_EST_VERBOSITY
	LOG_FMT(LL_VERBOSE, "%s: dt=%d thresh=%g*pi/4 frames=%d (%gms) lag=%d", __func__,
		de->dt, de->thresh/M_PI_4, sample_frames, sample_time, de->ev_lag);
#endif
	de->n_bins = 1;
	de->bin[0].dt = 0.0;
	de->bin[0].n = 1;
	de->buf = calloc(de->len*2 + de->os_len*2, sizeof(double [2]));
	if (check_alloc(__func__, de->buf)) return 1;
	de->rot = de->buf+de->len;
	de->os = de->rot+de->len;
	de->ihc = de->os+de->os_len;
	const int n_steps = de->dt*2+1;
	de->y = calloc(n_steps*7, sizeof(double));
	if (check_alloc(__func__, de->y)) return 1;
	de->w = de->y+n_steps;
	de->lr = de->w+n_steps;
	de->cs = de->lr+n_steps;
	de->ym = de->cs+n_steps;
	de->xy = de->ym+n_steps;
	de->wn = de->xy+n_steps;

	const double wwc = 1.0/((de->dt+1)*de->ws-1.0);
	for (int dt = -de->dt, k = 0; dt <= de->dt; ++dt, ++k)
		de->wn[k] = smoothstep(1.0+(1.0-abs(dt)*de->ws)*wwc);

	return 0;
}

void delay_est_state_cleanup(struct delay_est_state *de)
{
	free(de->buf);
	free(de->y);
}

int delay_est_hist_init(struct delay_est_hist *hist, struct delay_est_state *de, int n)
{
	ewma_init(&hist->align_avg, 1.0, 80.0*pow(n, 0.7));
	hist->de = de;
	hist->sim.mask = NEW_SELECTOR(n);
	if (check_alloc(__func__, hist->sim.mask)) return 1;
	hist->sim.mat = calloc(n*n, sizeof(*hist->sim.mat));
	if (check_alloc(__func__, hist->sim.mat)) return 1;
	hist->n = n;
	return 0;
}

void delay_est_hist_cleanup(struct delay_est_hist *hist)
{
	free(hist->sim.mask);
	free(hist->sim.mat);
}

/* SVF based on F. Adriaensen, "Digital State-Variable Filters" */
static void svf_pk_init(struct svf_pk_state *state, double fs, double f0, double q, double g0)
{
	const double w0 = 2*M_PI*f0 / fs;
	state->a0 = pow(10.0, g0/40.0);
	state->alpha = sin(w0)/(2.0*q);
	state->beta = cos(w0)-1.0;
	state->m0 = state->m1 = 0.0;
}

static inline double svf_pk_run(struct svf_pk_state *state, double s, double scale)
{
	const double alpha = state->alpha, beta = state->beta;
	const double a = (state->a0-1.0)*scale+1.0;
	const double k0 = a*alpha, k1 = a*beta;
	const double g0 = 1.0/(alpha+a), g1 = a/(k1-alpha);
	const double c1 = 2.0*g0*(alpha-k1), c2 = g1*beta;
	const double d0 = g0*a*(k0+1.0), d1 = g1*(beta-k0);

	const double x = s - state->m0 - state->m1;
	const double y = d0*x + d1*state->m0 + state->m1;
	state->m1 += c2*state->m0;
	state->m0 += c1*x;
	return y;
}

#define DS_OFF_SCALE (OFFSET_BASE_SCALE*2.0*ACCOM_TIME/EVENT_MAX_HOLD_TIME)
int event_state_init_priv(struct event_state *ev, double fs, double base_thresh_scale,
	double base_ord_notch_scale, double pwrcmp_factor_sens)
{
	for (int i = 0; i < 6; ++i) ewma_init(&ev->accom[i], fs, EWMA_RISE_TIME(ACCOM_TIME));
	for (int i = 0; i < 2; ++i) ewma_init(&ev->norm[i], fs, EWMA_RISE_TIME(NORM_TIME));
	for (int i = 2; i < 4; ++i) ewma_init(&ev->norm[i], fs, EWMA_RISE_TIME(NORM_TIME*0.625));
	for (int i = 0; i < 2; ++i) ewma_init(&ev->slow[i], fs, EWMA_RISE_TIME(RISE_TIME_SLOW));
	for (int i = 0; i < 2; ++i) ewma_init(&ev->smooth[i], fs, EWMA_RISE_TIME(EVENT_SMOOTH_TIME));
	for (int i = 0; i < 4; ++i) ewma_init(&ev->avg[i], fs, EWMA_RISE_TIME(EVENT_SAMPLE_TIME));
	for (int i = 0; i < 2; ++i) ewma_init(&ev->drift[i], fs, EWMA_RISE_TIME(ACCOM_TIME*2.0));
	for (int i = 2; i < 4; ++i) ewma_init(&ev->drift[i], fs, EWMA_RISE_TIME(RISE_TIME_FAST));
	ewma_init(&ev->drift_scale[0], fs, EWMA_RISE_TIME(RISE_TIME_FAST));
	ewma_init(&ev->drift_scale[1], fs, EWMA_RISE_TIME(EVENT_MAX_HOLD_TIME));
	for (int i = 0; i < 2; ++i) ewma_set(&ev->drift_scale[i], 1.0);
	for (int i = 0; i < 2; ++i) ewma_init(&ev->drift_err[i], fs, EWMA_RISE_TIME(ACCOM_TIME));
	for (int i = 2; i < 4; ++i) ewma_init(&ev->drift_err[i], fs, EWMA_RISE_TIME(RISE_TIME_FAST));
	for (int i = 0; i < 2; ++i) ewma_init(&ev->offset[i], fs, EWMA_RISE_TIME(NORM_TIME*1.25));
	for (int i = 2; i < 4; ++i) ewma_init(&ev->offset[i], fs, EWMA_RISE_TIME(NORM_TIME));
	ewma_init(&ev->pwrcmp_factor, fs, EWMA_RISE_TIME(PWRCMP_RISE_TIME));
	ewma_set(&ev->pwrcmp_factor, 1.0);
	ev->base_ord_ns = (base_ord_notch_scale >= 1e-6) ? base_ord_notch_scale : 0.0;
	ewma_init(&ev->ord_notch_scale, fs, EWMA_RISE_TIME(ORD_NOTCH_SCALE_RT*1000.0));
	ewma_set(&ev->ord_notch_scale, 1.0);
	ewma_init(&ev->align_avg, 1.0, 10.0);
	ewma_init(&ev->rs_scale, fs, EWMA_RISE_TIME(RISE_TIME_FAST));
	ewma_set(&ev->rs_scale, 1.0);
	for (int i = 0; i < 2; ++i) biquad_init_using_type(&ev->ord_lp[i],
		BIQUAD_LOWPASS, fs, (0.34*1000*1.5)/RISE_TIME_FAST, 0.577, 0, 0, BIQUAD_WIDTH_Q);
	for (int i = 0; i < 2; ++i) svf_pk_init(&ev->ord_notch[i], fs, ORD_NOTCH_FREQ_1, 0.5, ORD_NOTCH_GAIN_1);
	for (int i = 2; i < 4; ++i) svf_pk_init(&ev->ord_notch[i], fs, ORD_NOTCH_FREQ_2, 0.5, ORD_NOTCH_GAIN_2);
	ev->t = 1;
	ev->buf_len = TIME_TO_FRAMES(EVENT_SAMPLE_TIME*0.5, fs);
	ev->ord_buf = calloc(ev->buf_len, sizeof(struct axes));
	ev->ord_lp_buf = calloc(ev->buf_len, sizeof(struct axes));
#if ENABLE_LOOKBACK
	ev->diff_buf = calloc(ev->buf_len, sizeof(struct axes));
	ev->slope_buf = calloc(ev->buf_len, sizeof(double [2]));
#endif
	ev->ds_ord_buf = calloc(ev->buf_len, sizeof(double));
	ev->max_buf = calloc(ev->buf_len, sizeof(double));
	if (!ev->ord_buf || !ev->ord_lp_buf || !ev->ds_ord_buf || !ev->max_buf
#if ENABLE_LOOKBACK
			|| !ev->diff_buf || !ev->slope_buf
#endif
			) {
		dsp_perror(DSP_ENOMEM, __func__, NULL);
		return 1;
	}
	ev->clip_thresh = EVENT_THRESH * base_thresh_scale * 100.0;
	ev->pcf_sens = pwrcmp_factor_sens / base_thresh_scale;
	ev->off_thresh = ORD_OFFSET_THRESH * base_thresh_scale;
	ev->ds_ord_thresh = EVENT_THRESH * ORD_WEIGHT_THRESH * base_thresh_scale;
	return 0;
}

void event_state_cleanup(struct event_state *ev)
{
	free(ev->ord_buf);
	free(ev->ord_lp_buf);
#if ENABLE_LOOKBACK
	free(ev->diff_buf);
	free(ev->slope_buf);
#endif
	free(ev->ds_ord_buf);
	free(ev->max_buf);
}

void event_config_init_priv(struct event_config *evc, double fs, double rear_ev_mask,
	double diff_overshoot, enum unaligned_event_action uev_action)
{
	evc->sample_frames = TIME_TO_FRAMES(EVENT_SAMPLE_TIME, fs);
	evc->max_hold_frames = TIME_TO_FRAMES(EVENT_MAX_HOLD_TIME, fs);
	evc->uev_action = uev_action;
	evc->ord_factor_c = exp(-1.0/(fs*ORD_FACTOR_DECAY));
	evc->diff_lim = M_PI_4*diff_overshoot;
	evc->rear_ev_mask = rear_ev_mask;
	evc->offset_scale_slope = (EVENT_MAX_HOLD_TIME/EVENT_SAMPLE_TIME-1.0)
		/ ((EVENT_MAX_HOLD_TIME-EVENT_SAMPLE_TIME)*fs/1000.0);
}

void phase_flip_init_params(struct phase_flip_params *pf, double fs)
{
	pf->c[0] = 0.667829372575655;  /* log(1.95) */
	pf->c[1] = log(0.0005*(44100.0/fs));
}

void direct_path_state_init(struct direct_path_state *dp, double fs, enum direct_path_mode mode)
{
	ewma_init(&dp->zs, fs, EWMA_RISE_TIME(RISE_TIME_FAST));
	dp->enable = (mode == DIRECT_PATH_STATIC);
	dp->mode = mode;
}

static inline double square(double x) { return x*x; }
static inline double pwr_sum(double a, double b) { return sqrt(a*a+b*b); }
static inline double safe_sqrt(double x) { return (x>0.0)?sqrt(x):0.0; }

static inline double axes_mag(const struct axes *ax) { return fabs(ax->lr)+fabs(ax->cs); }
static inline int axes_rear(const struct axes *ax) { return (ax->cs < 0.06*square(ax->lr)-(M_PI/64)); }

/* valid for 0≤x≤1 */
static inline double atan_approx(double x)
{
#if 0  /* abs. error: +0.09°/-0.08° 0≤x≤√2-1; ±0.09° √2-1≤x≤1 */
	return M_PI_4*x - x*(x-1.0)*(0.2447+0.0663*x);
#else  /* abs. error: +0.25°/-0° 0≤x≤√2-1; +0°/-0.15° √2-1≤x≤1 */
	return M_PI_4*x + 0.2777*x*(1.0-x);
#endif
}

static inline double calc_angle(double a, double b)
{
	if (a <= DBL_MIN && b <= DBL_MIN) return 0.0;
	const double r = atan_approx((a < b) ? a/b : b/a);
	return (a < b) ? r - M_PI_4 : M_PI_4 - r;
}

static inline double calc_angle_pwr(double a, double b)
{
	if (a <= DBL_MIN && b <= DBL_MIN) return 0.0;
	const double r = atan_approx(sqrt((a < b) ? a/b : b/a));
	return (a < b) ? r - M_PI_4 : M_PI_4 - r;
}

static inline void norm_axes(struct axes *ax)
{
	const double mag = axes_mag(ax);
	if (mag > M_PI_4) {
		const double norm = M_PI_4 / mag;
		ax->lr *= norm; ax->cs *= norm;
	}
}

static inline double ord_notch_scale(const struct axes *ax)
{
	double z = axes_mag(ax)*(2/M_PI_4)-1.0;
	if (z < 0.0) z = 0.0;
	return 1.0 - z*z*0.99;
}

static inline double ewma_run_scale_set_abs_max(struct ewma_state *state, double s, double sf)
{
	const double s_1 = ewma_get_last(state);
	return (signbit(s) != signbit(s_1) || fabs(s) >= fabs(s_1))
		? ewma_run_scale(state, s, sf) : ewma_set(state, s);
}

#ifdef ORD_DPWR_FALL_SCALE
static inline double ewma_run_scale_abs_asym(struct ewma_state *state, double s, double rise_sf, double fall_sf)
{
	const double s_1 = ewma_get_last(state);
	const double sf = (signbit(s) == signbit(s_1) && fabs(s) >= fabs(s_1)) ? rise_sf : fall_sf;
	return ewma_run_scale(state, s, sf);
}
#endif

#if DELAY_EST_OVERSAMPLE == 4
#if DELAY_EST_POLYPHASE_TAPS == 10
static void delay_est_oversample(const double y[10][2], double z[4][2])
{
	/* Windowed sinc (Hamming); 4 phase; 10 taps/phase */
	static const double flt[3][10] = {
		/* phase 0 not stored */
		/* phase 1 */
		{ +3.90469813571417846e-03, -1.27203426833713048e-02, +3.81524257230108771e-02, -9.61975346330668224e-02,
		  +2.85005409038896040e-01, +8.95199319354109790e-01, -1.55716688736421971e-01, +6.10791001088399968e-02,
		  -2.27696801154778188e-02, +6.72778569505829739e-03, },
		/* phase 2 */
		{ +7.02504753823030969e-03, -2.42838444949337318e-02, +6.85461241303622071e-02, -1.71824776613028640e-01,
		  +6.22235813459549369e-01, +6.22235813459549369e-01, -1.71824776613028640e-01, +6.85461241303622071e-02,
		  -2.42838444949337318e-02, +7.02504753823030969e-03, },
		/* phase 3 */
		{ +6.72778569505829739e-03, -2.27696801154778188e-02, +6.10791001088399968e-02, -1.55716688736421971e-01,
		  +8.95199319354109790e-01, +2.85005409038896040e-01, -9.61975346330668224e-02, +3.81524257230108771e-02,
		  -1.27203426833713048e-02, +3.90469813571417846e-03, },
	};
	z[0][0] = y[4][0];
	z[0][1] = y[4][1];
	z[1][0] = y[0][0]*flt[2][0] + y[1][0]*flt[2][1] + y[2][0]*flt[2][2] + y[3][0]*flt[2][3] + y[4][0]*flt[2][4] +
	          y[5][0]*flt[2][5] + y[6][0]*flt[2][6] + y[7][0]*flt[2][7] + y[8][0]*flt[2][8] + y[9][0]*flt[2][9];
	z[1][1] = y[0][1]*flt[2][0] + y[1][1]*flt[2][1] + y[2][1]*flt[2][2] + y[3][1]*flt[2][3] + y[4][1]*flt[2][4] +
	          y[5][1]*flt[2][5] + y[6][1]*flt[2][6] + y[7][1]*flt[2][7] + y[8][1]*flt[2][8] + y[9][1]*flt[2][9];
	z[2][0] = y[0][0]*flt[1][0] + y[1][0]*flt[1][1] + y[2][0]*flt[1][2] + y[3][0]*flt[1][3] + y[4][0]*flt[1][4] +
	          y[5][0]*flt[1][5] + y[6][0]*flt[1][6] + y[7][0]*flt[1][7] + y[8][0]*flt[1][8] + y[9][0]*flt[1][9];
	z[2][1] = y[0][1]*flt[1][0] + y[1][1]*flt[1][1] + y[2][1]*flt[1][2] + y[3][1]*flt[1][3] + y[4][1]*flt[1][4] +
	          y[5][1]*flt[1][5] + y[6][1]*flt[1][6] + y[7][1]*flt[1][7] + y[8][1]*flt[1][8] + y[9][1]*flt[1][9];
	z[3][0] = y[0][0]*flt[0][0] + y[1][0]*flt[0][1] + y[2][0]*flt[0][2] + y[3][0]*flt[0][3] + y[4][0]*flt[0][4] +
	          y[5][0]*flt[0][5] + y[6][0]*flt[0][6] + y[7][0]*flt[0][7] + y[8][0]*flt[0][8] + y[9][0]*flt[0][9];
	z[3][1] = y[0][1]*flt[0][0] + y[1][1]*flt[0][1] + y[2][1]*flt[0][2] + y[3][1]*flt[0][3] + y[4][1]*flt[0][4] +
	          y[5][1]*flt[0][5] + y[6][1]*flt[0][6] + y[7][1]*flt[0][7] + y[8][1]*flt[0][8] + y[9][1]*flt[0][9];
}
#elif DELAY_EST_POLYPHASE_TAPS == 8
static void delay_est_oversample(const double y[8][2], double z[4][2])
{
	/* Windowed sinc (Lanczos); 4 phase; 8 taps/phase */
	static const double flt[3][8] = {
		/* phase 0 not stored */
		/* phase 1 */
		{ -7.82185008844197595e-03, +3.60421810242501015e-02, -9.56300628156539906e-02, +2.84966675025496774e-01,
		  +8.95200626784895315e-01, -1.55512902680823739e-01, +5.98897588199378758e-02, -1.94209828137056895e-02, },
		/* phase 2 */
		{ -1.85052736214735593e-02, +6.62682525841995357e-02, -1.71320341329502052e-01, +6.22224364383214268e-01,
		  +6.22224364383214268e-01, -1.71320341329502052e-01, +6.62682525841995357e-02, -1.85052736214735593e-02, },
		/* phase 3 */
		{ -1.94209828137056895e-02, +5.98897588199378758e-02, -1.55512902680823739e-01, +8.95200626784895315e-01,
		  +2.84966675025496774e-01, -9.56300628156539906e-02, +3.60421810242501015e-02, -7.82185008844197595e-03, },
	};
	z[0][0] = y[3][0];
	z[0][1] = y[3][1];
	z[1][0] = y[0][0]*flt[2][0] + y[1][0]*flt[2][1] + y[2][0]*flt[2][2] + y[3][0]*flt[2][3] +
	          y[4][0]*flt[2][4] + y[5][0]*flt[2][5] + y[6][0]*flt[2][6] + y[7][0]*flt[2][7];
	z[1][1] = y[0][1]*flt[2][0] + y[1][1]*flt[2][1] + y[2][1]*flt[2][2] + y[3][1]*flt[2][3] +
	          y[4][1]*flt[2][4] + y[5][1]*flt[2][5] + y[6][1]*flt[2][6] + y[7][1]*flt[2][7];
	z[2][0] = y[0][0]*flt[1][0] + y[1][0]*flt[1][1] + y[2][0]*flt[1][2] + y[3][0]*flt[1][3] +
	          y[4][0]*flt[1][4] + y[5][0]*flt[1][5] + y[6][0]*flt[1][6] + y[7][0]*flt[1][7];
	z[2][1] = y[0][1]*flt[1][0] + y[1][1]*flt[1][1] + y[2][1]*flt[1][2] + y[3][1]*flt[1][3] +
	          y[4][1]*flt[1][4] + y[5][1]*flt[1][5] + y[6][1]*flt[1][6] + y[7][1]*flt[1][7];
	z[3][0] = y[0][0]*flt[0][0] + y[1][0]*flt[0][1] + y[2][0]*flt[0][2] + y[3][0]*flt[0][3] +
	          y[4][0]*flt[0][4] + y[5][0]*flt[0][5] + y[6][0]*flt[0][6] + y[7][0]*flt[0][7];
	z[3][1] = y[0][1]*flt[0][0] + y[1][1]*flt[0][1] + y[2][1]*flt[0][2] + y[3][1]*flt[0][3] +
	          y[4][1]*flt[0][4] + y[5][1]*flt[0][5] + y[6][1]*flt[0][6] + y[7][1]*flt[0][7];
}
#endif /* DELAY_EST_POLYPHASE_TAPS */
#elif DELAY_EST_OVERSAMPLE == 2
#if DELAY_EST_POLYPHASE_TAPS == 10
static void delay_est_oversample(const double y[10][2], double z[2][2])
{
	/* Windowed sinc (Hamming); 2 phase; 10 taps/phase */
	static const double flt[10] = {
		+7.02504753823030969e-03, -2.42838444949337318e-02, +6.85461241303622071e-02, -1.71824776613028640e-01,
		+6.22235813459549369e-01, +6.22235813459549369e-01, -1.71824776613028696e-01, +6.85461241303622210e-02,
		-2.42838444949337422e-02, +7.02504753823030969e-03,
	};
	z[0][0] = y[4][0];
	z[0][1] = y[4][1];
	z[1][0] = y[0][0]*flt[0] + y[1][0]*flt[1] + y[2][0]*flt[2] + y[3][0]*flt[3] + y[4][0]*flt[4] +
	          y[5][0]*flt[5] + y[6][0]*flt[6] + y[7][0]*flt[7] + y[8][0]*flt[8] + y[9][0]*flt[9];
	z[1][1] = y[0][1]*flt[0] + y[1][1]*flt[1] + y[2][1]*flt[2] + y[3][1]*flt[3] + y[4][1]*flt[4] +
	          y[5][1]*flt[5] + y[6][1]*flt[6] + y[7][1]*flt[7] + y[8][1]*flt[8] + y[9][1]*flt[9];
}
#elif DELAY_EST_POLYPHASE_TAPS == 8
static void delay_est_oversample(const double y[8][2], double z[2][2])
{
	/* Windowed sinc (Lanczos); 2 phase; 8 taps/phase */
	static const double flt[8] = {
		-2.39245719590458310e-02, +7.18429587806505288e-02, -1.75493437951545650e-01, +6.23769943523017845e-01,
		+6.23769943523017845e-01, -1.75493437951545650e-01, +7.18429587806505288e-02, -2.39245719590458310e-02,
	};
	z[0][0] = y[3][0];
	z[0][1] = y[3][1];
	z[1][0] = y[0][0]*flt[0] + y[1][0]*flt[1] + y[2][0]*flt[2] + y[3][0]*flt[3] +
	          y[4][0]*flt[4] + y[5][0]*flt[5] + y[6][0]*flt[6] + y[7][0]*flt[7];
	z[1][1] = y[0][1]*flt[0] + y[1][1]*flt[1] + y[2][1]*flt[2] + y[3][1]*flt[3] +
	          y[4][1]*flt[4] + y[5][1]*flt[5] + y[6][1]*flt[6] + y[7][1]*flt[7];
}
#endif /* DELAY_EST_POLYPHASE_TAPS */
#endif /* DELAY_EST_OVERSAMPLE */

static void delay_est_ihc_model(struct delay_est_state *de)
{
	ewma_set(&de->agc[1], ewma_set(&de->agc[0], 0.63));
	ewma_set(&de->sm[1], ewma_set(&de->sm[0], 0.0));
	const double norm[2] = { de->ihc_norm[0]*0.18, de->ihc_norm[1]*0.18 };
	for (int i = 0; i < de->os_len; ++i) {
		const double v[2] = { de->os[i][0]*norm[0], de->os[i][1]*norm[1] };
		const double x[2] = {
			(smoothstep(v[0]+0.1)+smoothstep(-v[0]+0.1))*(1.0-ewma_get_last(&de->agc[0])),
			(smoothstep(v[1]+0.1)+smoothstep(-v[1]+0.1))*(1.0-ewma_get_last(&de->agc[1])),
		};
		ewma_run(&de->agc[0], x[0]*10.0);
		ewma_run(&de->agc[1], x[1]*10.0);
		de->ihc[i][0] = ewma_run(&de->sm[0], x[0]);
		de->ihc[i][1] = ewma_run(&de->sm[1], x[1]);
	}
	ewma_set(&de->sm[1], ewma_set(&de->sm[0], 0.0));
	for (int i = de->os_len-1; i >= 0; --i) {
		de->ihc[i][0] = ewma_run(&de->sm[0], de->ihc[i][0]);
		de->ihc[i][1] = ewma_run(&de->sm[1], de->ihc[i][1]);
	}
}

static inline double interp_point_quadratic(const double y[3], double t)
{
	const double c[3] = {
		y[1],
		(1.0/2.0)*(y[2]-y[0]),
		(1.0/2.0)*(y[2]+y[0]) - y[1],
	};
	return (c[2]*t+c[1])*t+c[0];
}

static void delay_est_compute_steps(struct delay_est_state *de, struct delay_est_hist *hist, ssize_t t_sample)
{
	memcpy(de->rot, de->buf[de->p], sizeof(double [2])*(de->len-de->p));
	memcpy(de->rot[de->len-de->p], de->buf, sizeof(double [2])*de->p);
	for (int i = 0; i < de->len-DELAY_EST_POLYPHASE_TAPS; ++i)
		delay_est_oversample(&de->rot[i], &de->os[i*DELAY_EST_OVERSAMPLE]);
	delay_est_ihc_model(de);
	double max_mag = 0.0, max_w = 0.0, w_sum = 0.0;
	de->lr_avg = de->max_abs_cs = 0.0;
	for (int dt = -de->dt, k = 0; dt <= de->dt; ++dt, ++k) {
		double avg[4] = {0}, wt = 0.0;
		const int dt0 = MINIMUM(-dt, 0), dt1 = MINIMUM(dt, 0);
		for (int i = de->dt; i < de->os_len; ++i) {
			const double w = de->ihc[i+dt0][0]*de->ihc[i+dt1][1];
			const double v[2] = { de->os[i+dt0][0], de->os[i+dt1][1] };
			avg[0] += square(v[0])*w;      avg[1] += square(v[1])*w;
			avg[2] += square(v[0]+v[1])*w; avg[3] += square(v[0]-v[1])*w;
			wt += w;
		}
		if (wt > max_w) max_w = wt;
		de->w[k] = wt;
		w_sum += wt;
		const double lr = de->lr[k] = calc_angle_pwr(avg[0], avg[1]);
		const double cs = de->cs[k] = calc_angle_pwr(avg[2], avg[3]);
		const double abs_lr = fabs(lr), abs_cs = fabs(cs);
		if (abs_cs > de->max_abs_cs) de->max_abs_cs = abs_cs;
		de->lr_avg += lr*wt;
		const double mag = abs_lr+abs_cs;
		if (mag > max_mag) max_mag = mag;
		de->y[k] = copysign(mag, cs);
	}
	de->lr_avg /= w_sum;
	const int n_steps = de->dt*2+1;
	const double y_norm = 1.0/max_mag, w_norm = 1.0/max_w;
	for (int k = 0; k < n_steps; ++k) de->y[k] *= y_norm;
	for (int k = 0; k < n_steps; ++k) de->w[k] *= w_norm;
	de->t_on = (max_mag < de->thresh) ? 0 : t_sample+de->t_on_adj;
	//if (max_mag < de->thresh) LOG_FMT(LL_VERBOSE, "%s: below thresh: %g", __func__, max_mag);

	/* find rough frequency and xcorr normalization */
	int n_zx = 0;
	de->width = de->area = 0.0;
	double last_zx = 0.0, wa_norm = 0.0, integ = 0.0, integ_peak = 0.0;
	for (int k = 1; k < n_steps; ++k) {
		if (signbit(de->y[k]) != signbit(de->y[k-1])) {
			const double x = -de->y[k-1]/(de->y[k]-de->y[k-1]);
			integ += 0.5*x*fabs(de->y[k-1]);
			const double zx = k-1+x;
			if (last_zx > 0.0) {
				const double width = zx-last_zx;
				de->width += integ_peak*width;
				de->area += integ/width;
				wa_norm += integ_peak;
			}
			const double abs_y = fabs(de->y[k]);
			integ = 0.5*(1.0-x)*abs_y;
			integ_peak = abs_y;
			last_zx = zx;
			++n_zx;
		}
		else {
			const double abs_y = fabs(de->y[k]);
			if (abs_y > integ_peak) integ_peak = abs_y;
			integ += 0.5*fabs(de->y[k-1]+de->y[k]);
		}
	}
	de->width = (n_zx > 1) ? de->width/wa_norm : de->tol*(DELAY_EST_OVERSAMPLE*8);
	de->area = (n_zx > 1) ? de->area/wa_norm : 0.5;

	/* update similarity matrix */
	for (int i = 0; i < hist->n; ++i) {
		if (i == de->idx) continue;
		struct delay_est_state *xde = &hist->de[i];
		double xcorr[2] = {0}, scale[2] = {0};
		if (de->t_on && de->max_abs_cs >= M_PI/32 && xde->t_on && xde->max_abs_cs >= M_PI/32) {
			const double ntol = de->tol*de->ws, xntol = xde->tol*xde->ws;
			const int order = (ntol <= xntol);
			struct delay_est_state *de_hf = (order)?de:xde, *de_lf = (order)?xde:de;
			const double dt_cf = de_hf->ws/de_lf->ws;
			if (de_hf->ws == de_lf->ws) {  /* no interpolation needed */
				for (int dt_hf = -de_hf->dt, k = 0, l = de_lf->dt-de_hf->dt; dt_hf <= de_hf->dt; ++dt_hf, ++k, ++l) {
					const double v = de_hf->y[k]*de_hf->wn[k]*de_lf->y[l];
					const double w[2] = { de_hf->w[k], de_lf->w[l] };
					xcorr[0] += v*w[!order]; xcorr[1] += v*w[order];
				}
			}
			else {  /* interpolate de_lf */
				const int dt_lf_lim = de_lf->dt-1;
				for (int dt_hf = -de_hf->dt, k = 0; dt_hf <= de_hf->dt; ++dt_hf, ++k) {
					const double fdt_lf = dt_hf*dt_cf;
					int dt_lf = lrint(fdt_lf);
					dt_lf = MINIMUM(MAXIMUM(dt_lf, -dt_lf_lim), dt_lf_lim);
					const double x = fdt_lf-dt_lf;
					if (fabs(x) <= 1.0) {
						const int l = dt_lf+dt_lf_lim;
						const double v = de_hf->y[k]*de_hf->wn[k]*interp_point_quadratic(&de_lf->y[l], x);
						const double w[2] = { de_hf->w[k], interp_point_quadratic(&de_lf->w[l], x) };
						xcorr[0] += v*w[!order]; xcorr[1] += v*w[order];
					}
				}
			}
			const double lf_tf = 2.0*dt_cf*(1.0-de_lf->area);
			const double xc_norm = de_hf->width*((1.0/2.0)*(1.0-lf_tf)+(1.0/3.0)*lf_tf);
			xcorr[0] = copysign(calc_angle(fabs(xcorr[0]), xc_norm)*(4/M_PI), xcorr[0]);
			xcorr[1] = copysign(calc_angle(fabs(xcorr[1]), xc_norm)*(4/M_PI), xcorr[1]);
			scale[1] = scale[0] = smoothstep(1.0-fabs(de_hf->lr_avg-de_lf->lr_avg)*(8/M_PI));
			scale[0] *= exp(-square((de->t_on-xde->t_on)*de->tos));
			scale[1] *= exp(-square((de->t_on-xde->t_on)*xde->tos));
			if (ntol < xntol) scale[0] *= square(ntol/xntol);
			else if (ntol > xntol) scale[1] *= square(xntol/ntol);
			if (scale[0] < DBL_EPSILON) scale[0] = 0.0;
			if (scale[1] < DBL_EPSILON) scale[1] = 0.0;
		}
		hist->sim.mat[de->idx*hist->n + i].x = xcorr[0];
		hist->sim.mat[de->idx*hist->n + i].s = scale[0];
		hist->sim.mat[i*hist->n + de->idx].x = xcorr[1];
		hist->sim.mat[i*hist->n + de->idx].s = scale[1];
	}
}

static inline double interp_peak_quadratic(const double y[3], double *r_pk)
{
	if (y[0] == 0.0 && y[1] == 0.0 && y[2] == 0.0) return NAN;
	const double num = y[0]-y[2], den = y[0]+y[2]-2.0*y[1];
	if (fabs(num) > fabs(den)) return NAN;
	const double x = num/(2.0*den);
	*r_pk = y[1]-0.25*num*x;
	return x;
}

static void delay_est_set_prev(struct delay_est_state *de, double dt, const struct axes *ax)
{
	de->prev[1] = de->prev[0];
	de->prev[0].ax = *ax;
	de->prev[0].ndt = dt*DELAY_EST_OVERSAMPLE*de->ws;
	de->prev[0].t_on = de->t_on;
}

static void delay_est_bin_event(struct delay_est_state *de, int b, double dt)
{
	if (b < 0) return;
	if (b > 0) {
		if (b < de->n_bins) {
			char tmp_bin[sizeof(de->bin[0])];
			memcpy(&tmp_bin, &de->bin[b], sizeof(de->bin[0]));
			memmove(&de->bin[1], &de->bin[0], b*sizeof(de->bin[0]));
			memcpy(&de->bin[0], &tmp_bin, sizeof(de->bin[0]));
		}
		else {
			if (b < LENGTH(de->bin)) ++de->n_bins;
			else b = LENGTH(de->bin)-1;
			memmove(&de->bin[1], &de->bin[0], b*sizeof(de->bin[0]));
			memset(&de->bin[0], 0, sizeof(de->bin[0]));
		}
	}
	++de->bin[0].n;
	de->bin[0].dt = dt;
	/* LOG_FMT(LL_VERBOSE, "%s: binned: dt=%g n=%zd (n_bins=%d)", __func__, de->bin[0].dt, de->bin[0].n, de->n_bins); */
}

static inline double delay_est_hist_w_sim(struct delay_est_hist *hist, int a, int b)
{
	const int i = a*hist->n + b;
	return hist->sim.mat[i].x * hist->sim.mat[i].s;
}

static double estimate_delay(struct delay_est_state *de, struct delay_est_hist *hist,
	double ref_dt, struct axes *r_max, int *r_bin_idx)
{
	if (!de->t_on) return NAN;
	const int ref_dt_step = lrint(ref_dt*DELAY_EST_OVERSAMPLE);
	const double ref_dt_x = ref_dt*DELAY_EST_OVERSAMPLE - ref_dt_step;
	const struct axes ref = {
		.lr = interp_point_quadratic(&de->lr[ref_dt_step+de->dt-1], ref_dt_x),
		.cs = interp_point_quadratic(&de->cs[ref_dt_step+de->dt-1], ref_dt_x),
	};
	if (de->max_abs_cs < M_PI/32) {
		small_cs:
		delay_est_set_prev(de, ref_dt, &ref);
		if (r_max) *r_max = ref;
		return ref_dt;
	}

	/* mask bands likely containing unrelated data */
	CLEAR_SELECTOR(hist->sim.mask, hist->n);
	for (int i = 0; i < hist->n; ++i) {
		if (hist->sim.mat[de->idx*hist->n + i].x <= 0.0
				|| hist->sim.mat[de->idx*hist->n + i].s <= 0.0)
			SET_BIT(hist->sim.mask, i);
	}
	for (int i = 0; i < hist->n; ++i) {
		if (GET_BIT(hist->sim.mask, i)) continue;
		for (int k = 0; k < hist->n; ++k) {
			if (k == i || GET_BIT(hist->sim.mask, k)) continue;
			if (hist->sim.mat[i*hist->n + k].x <= 0.0) {
				double sum[2] = {
					delay_est_hist_w_sim(hist, de->idx, i),
					delay_est_hist_w_sim(hist, de->idx, k),
				};
				for (int j = 0; j < hist->n; ++j) {
					if (j != de->idx && GET_BIT(hist->sim.mask, j)) continue;
					const double scale = hist->sim.mat[de->idx*hist->n + j].s;
					sum[0] += hist->sim.mat[i*hist->n + j].x*scale;
					sum[1] += hist->sim.mat[k*hist->n + j].x*scale;
				}
				SET_BIT(hist->sim.mask, (sum[0] < sum[1]) ? i : k);
			}
		}
	}

	const int n_steps = de->dt*2+1;
	memset(de->ym, 0, n_steps*sizeof(double));
	double max_w_sim = 0.0;
	for (int i = 0; i < hist->n; ++i) {
		if (GET_BIT(hist->sim.mask, i)) continue;
		struct delay_est_state *xde = &hist->de[i];
		const double w_sim = delay_est_hist_w_sim(hist, de->idx, i);
		if (w_sim > max_w_sim) max_w_sim = w_sim;
		const double dt_cf = de->ws/xde->ws;
		if (de->ws < xde->ws) {  /* oversample xde */
			const int xdt_lim = xde->dt-1;
			for (int dt = -de->dt, k = 0; dt <= de->dt; ++dt, ++k) {
				const double xfdt = dt*dt_cf;
				int xdt = lrint(xfdt);
				xdt = MINIMUM(MAXIMUM(xdt, -xdt_lim), xdt_lim);
				const double x = xfdt-xdt;
				if (fabs(x) <= 1.0) de->ym[k] += w_sim
					* interp_point_quadratic(&xde->y[xdt+xdt_lim], x);
			}
		}
		else {
			const double width = dt_cf * MAXIMUM(de->width*(1.0/8.0), 1.0);
			if (width <= 1.0) {  /* no downsampling or smoothing needed */
				const int min_dt = MINIMUM(de->dt, xde->dt), k_end = de->dt+min_dt+1;
				for (int k = de->dt-min_dt, l = xde->dt-min_dt; k < k_end; ++k, ++l)
					de->ym[k] += xde->y[l]*w_sim;
			}
			else {  /* smooth/downsample xde */
				const double width_r = 1.0/width;
				const int use_density = (width > xde->width);
				double max_xy = 0.0;
				for (int dt = -de->dt, k = 0; dt <= de->dt; ++dt, ++k) {
					const double xfdt = dt*dt_cf;
					int xdt0 = lrint(xfdt-width), xdt1 = lrint(xfdt+width);
					xdt0 = MAXIMUM(xdt0, -xde->dt); xdt1 = MINIMUM(xdt1, xde->dt);
					de->xy[k] = 0.0;
					for (int xdt = xdt0; xdt <= xdt1; ++xdt) {
						const double v = xde->y[xdt+xde->dt]*smoothstep(1.0-fabs(xfdt-xdt)*width_r);
						de->xy[k] += (use_density) ? copysign(v, de->y[k]) : v*xde->wn[xdt+xde->dt];
					}
					const double abs_xy = fabs(de->xy[k]);
					if (abs_xy > max_xy) max_xy = abs_xy;
				}
				const double xy_scale = w_sim*width_r/max_xy;
				for (int k = 0; k < n_steps; ++k) de->ym[k] += de->xy[k]*xy_scale;
			}
		}
	}
	/* if (max_w_sim > 4.0) LOG_FMT(LL_VERBOSE, "%s: max_w_sim=%g", __func__, max_w_sim); */
	const double w_sim_norm = DELAY_EST_XBAND_SCALE/MAXIMUM(max_w_sim, 1.0);
	for (int k = 0; k < n_steps; ++k) de->ym[k] = de->y[k]*(1.0+de->y[k]*de->ym[k]*w_sim_norm);

	struct axes max = {0};
	double max_awiy[2] = {0}, max_dt = NAN;
	for (int dt = -de->dt+1, k = 0; dt <= de->dt-1; ++dt, ++k) {
		double iy;
		const double x = interp_peak_quadratic(&de->ym[k], &iy);
		if (!isnan(x)) {
			const double awiy = fabs(iy)*interp_point_quadratic(&de->w[k], x);
			if (awiy > max_awiy[0]) {
				max_awiy[1] = max_awiy[0];
				max_awiy[0] = awiy;
				max_dt = (dt+x)*(1.0/DELAY_EST_OVERSAMPLE);
				max.lr = interp_point_quadratic(&de->lr[k], x);
				max.cs = interp_point_quadratic(&de->cs[k], x);
			}
			else if (awiy > max_awiy[1]) max_awiy[1] = awiy;
			#if DELAY_EST_VERBOSITY > 2
				LOG_FMT(LL_VERBOSE, "%s: peak at dt=%.1fµs (%.2f): %g°",
					__func__, (dt+x)*1e6/de->fs, (dt+x), TO_DEGREES(iy));
			#endif
		}
	}
	if (isnan(max_dt)) return NAN;
	#if DELAY_EST_VERBOSITY > 1
		LOG_FMT(LL_VERBOSE, "%s: max=|%g°|+|%g°|=%g° dt=%.1fµs (%.2f)", __func__,
			TO_DEGREES(max.lr), TO_DEGREES(max.cs), TO_DEGREES(axes_mag(&max)),
			max_dt*1e6/de->fs, max_dt);
	#endif
	if (fabs(max.cs) < M_PI/32) goto small_cs;
	if (fabs(max_dt*DELAY_EST_OVERSAMPLE*de->ws) > 1.0
			|| fabs(de->y[de->dt*2])*de->w[de->dt*2]*DELAY_EST_INDETERM > max_awiy[0]
			|| fabs(de->y[0])*de->w[0]*DELAY_EST_INDETERM > max_awiy[0]) {
		#if DELAY_EST_VERBOSITY
			LOG_FMT(LL_VERBOSE, "%s: detected dt exceeds %gms", __func__, DELAY_EST_MAX_DELTA);
		#endif
		return NAN;
	}
	if (max_awiy[1] > DBL_MIN && fabs(max_dt-ref_dt) > de->tol
			&& max_awiy[0] < max_awiy[1]*DELAY_EST_INDETERM) {
		#if DELAY_EST_VERBOSITY
			LOG_FMT(LL_VERBOSE, "%s: likely indeterminate dt: close peak magnitudes %g %g",
				__func__, max_awiy[0], max_awiy[1]);
		#endif
		return NAN;
	}
	if (fabs(ref.cs-max.cs) < M_PI/64) {
		max_dt = ref_dt;
		max = ref;
	}
	if (axes_mag(&max) >= de->thresh) {
		int b = 0;
		while (b < de->n_bins && fabs(max_dt-de->bin[b].dt) > de->bin_tol) ++b;
		if (b < de->n_bins) max_dt = de->bin[b].dt + (max_dt-de->bin[b].dt)/MINIMUM(de->bin[b].n+1, 16);
		if (r_bin_idx) *r_bin_idx = b;
	}
	if (r_max) *r_max = max;
	return max_dt;
}

static inline int axes_strongly_rear(const struct axes *ax)
{
	const double x = fabs(ax->lr);
	return (ax->cs <= (-0.45*x+0.8)*x*x-(M_PI/9));
}

void process_events_priv(struct event_state *ev, const struct event_config *evc, const struct envs *env,
	const struct envs *pwr_env, struct delay_est_state *de, struct delay_est_hist *hist, double norm_accom_factor,
	double thresh_scale, struct axes *ax, struct axes *ax_ev, struct axes *ax_dpwr)
{
	const struct axes ord = {
		.lr = calc_angle(env->l, env->r),
		.cs = calc_angle(env->sum, env->diff),
	};
	const struct axes ord_lp = {
		.lr = biquad(&ev->ord_lp[0], ord.lr),
		.cs = biquad(&ev->ord_lp[1], ord.cs),
	};
	const struct axes ord_lp_d = ev->ord_lp_buf[ev->buf_p];
	const double ord_ns = ewma_get_last(&ev->ord_notch_scale)*ev->base_ord_ns;
	const struct axes ord_lp_d_notched = {
		.lr = svf_pk_run(&ev->ord_notch[2], svf_pk_run(&ev->ord_notch[0], ord_lp_d.lr, ord_ns), ord_ns),
		.cs = svf_pk_run(&ev->ord_notch[3], svf_pk_run(&ev->ord_notch[1], ord_lp_d.cs, ord_ns), ord_ns),
	};
	const struct envs adapt = {
		.l = pwr_env->l - ewma_run_set_max(&ev->accom[0], pwr_env->l),
		.r = pwr_env->r - ewma_run_set_max(&ev->accom[1], pwr_env->r),
		.sum = pwr_env->sum - ewma_run_set_max(&ev->accom[2], pwr_env->sum),
		.diff = pwr_env->diff - ewma_run_set_max(&ev->accom[3], pwr_env->diff),
	};
	const struct axes diff = {
		.lr = calc_angle_pwr(adapt.l, adapt.r),
		.cs = calc_angle_pwr(adapt.sum, adapt.diff),
	};
	const struct axes ax_last = {
		.lr = ewma_get_last(&ev->drift[0]),
		.cs = ewma_get_last(&ev->drift[1]),
	};
	const int have_delay_est = (de && de->buf && hist);
	ev->diff_last = diff;
	ev->ord_buf[ev->buf_p] = ord;
	ev->ord_lp_buf[ev->buf_p] = ord_lp;
#if ENABLE_LOOKBACK
	ev->diff_buf[ev->buf_p] = diff;
#endif

	ev->adj = 1.0 - ev->ord_factor/20.0;
	ev->adj = (ev->adj > 0.5) ? ev->adj : 0.5;
	ev->ord_factor *= evc->ord_factor_c;

	const double thresh = EVENT_THRESH * thresh_scale;
	const double l_pwr_xf = pwr_env->l*(1.0-NORM_CROSSFEED) + pwr_env->r*NORM_CROSSFEED;
	const double r_pwr_xf = pwr_env->r*(1.0-NORM_CROSSFEED) + pwr_env->l*NORM_CROSSFEED;
	const double l_norm_div = ewma_run(&ev->norm[0], fabs(l_pwr_xf - ewma_run(&ev->norm[2], l_pwr_xf)*norm_accom_factor*ev->adj));
	const double r_norm_div = ewma_run(&ev->norm[1], fabs(r_pwr_xf - ewma_run(&ev->norm[3], r_pwr_xf)*norm_accom_factor*ev->adj));
	const double l_mask = pwr_env->l - ewma_run_scale_asym(&ev->accom[4], pwr_env->l, 1.0, ACCOM_TIME/EVENT_MASK_TIME);
	const double r_mask = pwr_env->r - ewma_run_scale_asym(&ev->accom[5], pwr_env->r, 1.0, ACCOM_TIME/EVENT_MASK_TIME);
	const double l_mask_norm = l_mask / (l_norm_div+DBL_MIN);
	const double r_mask_norm = r_mask / (r_norm_div+DBL_MIN);
	const double l_mask_norm_sm = ewma_run(&ev->smooth[0], MINIMUM(MAXIMUM(l_mask_norm, 0.0), ev->clip_thresh));
	const double r_mask_norm_sm = ewma_run(&ev->smooth[1], MINIMUM(MAXIMUM(r_mask_norm, 0.0), ev->clip_thresh));
	const double l_event = (l_mask_norm_sm - ewma_run(&ev->slow[0], l_mask_norm_sm)) * ev->adj;
	const double r_event = (r_mask_norm_sm - ewma_run(&ev->slow[1], r_mask_norm_sm)) * ev->adj;
	const double l_slope = l_event - ev->last[0];
	const double r_slope = r_event - ev->last[1];
#if ENABLE_LOOKBACK
	ev->slope_buf[ev->buf_p][0] = l_slope;
	ev->slope_buf[ev->buf_p][1] = r_slope;
#endif

	if (l_slope < 0.0) ev->sample_flags &= ~EVENT_FLAG_L;
	if (r_slope < 0.0) ev->sample_flags &= ~EVENT_FLAG_R;
	if (!ev->t_sample && !ev->sample_flags && ((l_slope > 0.0 && l_slope <= ev->slope_last[0] && l_event > thresh)
			|| (r_slope > 0.0 && r_slope <= ev->slope_last[1] && r_event > thresh))) {
		ev->flags[1] = 0;
		if (l_event >= r_event) ev->flags[1] |= EVENT_FLAG_L;
		if (r_event >= l_event) ev->flags[1] |= EVENT_FLAG_R;
		ev->sample_flags = ev->flags[1];
		ev->t_end[1] = 0;
		ev->t_sample = ev->t;
		ev->max[1] = 0.0;
		ewma_set(&ev->avg[0], ord.lr);
		ewma_set(&ev->avg[1], ord.cs);
		ewma_set(&ev->avg[2], diff.lr);
		ewma_set(&ev->avg[3], diff.cs);
	#if ENABLE_LOOKBACK
		do {
			int i = CBUF_PREV(ev->buf_p, ev->buf_len), k = ev->buf_p;
			const int ch = (ev->flags[1] & EVENT_FLAG_L) ? 0 : 1;
			while (ev->slope_buf[i][ch] > ev->slope_buf[k][ch]) {
				--ev->t_sample;
				k = i;
				i = CBUF_PREV(i, ev->buf_len);
			}
			i = k;
			while (i != ev->buf_p) {
				ewma_run(&ev->avg[0], ev->ord_buf[i].lr);
				ewma_run(&ev->avg[1], ev->ord_buf[i].cs);
				ewma_run(&ev->avg[2], ev->diff_buf[i].lr);
				ewma_run(&ev->avg[3], ev->diff_buf[i].cs);
				i = CBUF_NEXT(i, ev->buf_len);
			}
			/* LOG_FMT(LL_VERBOSE, "%s(): lookback: %zd samples", __func__, ev->t - ev->t_sample); */
		} while (0);
	#endif
		if (ev->t_hold || !ev->t_end[0])
			ev->flags[1] |= EVENT_FLAG_ALLOW_MASK;
		if (have_delay_est) {
			ev->t_delay_est = ev->t_sample + de->ev_lag;
			de->ihc_norm[1] = de->ihc_norm[0] = 0.0;
			for (int i = 0; i < de->len; ++i) {
				de->ihc_norm[0] += square(de->buf[i][0]);
				de->ihc_norm[1] += square(de->buf[i][1]);
			}
			de->ihc_norm[0] = 1.0/(sqrt(de->ihc_norm[0]/de->len)+DBL_MIN);
			de->ihc_norm[1] = 1.0/(sqrt(de->ihc_norm[1]/de->len)+DBL_MIN);
		}
		ev->align_max.cs = ev->align_max.lr = 0.0;
	}
	ev->last[0] = l_event;
	ev->last[1] = r_event;
	ev->slope_last[0] = l_slope;
	ev->slope_last[1] = r_slope;

	if (ev->t_sample) {
		if (!ev->t_end[1] && ((ev->flags[1] & EVENT_FLAG_L && adapt.l < DBL_MIN)
				|| (ev->flags[1] & EVENT_FLAG_R && adapt.r < DBL_MIN))) {
			ev->t_end[1] = ev->t + evc->sample_frames;
		}
		if (!ev->t_end[1]) {
			ewma_run(&ev->avg[0], ord.lr);
			ewma_run(&ev->avg[1], ord.cs);
			ewma_run(&ev->avg[2], diff.lr);
			ewma_run(&ev->avg[3], diff.cs);
			if (l_event > ev->max[1]) ev->max[1] = l_event;
			if (r_event > ev->max[1]) ev->max[1] = r_event;
		}
		if (ev->t_delay_est > 0 && ev->t >= ev->t_delay_est) {
			delay_est_compute_steps(de, hist, ev->t_sample);
			ev->t_delay_est = -1;
		}
		if (ev->t - ev->t_sample >= evc->sample_frames) {
			int de_bin_idx = -1;
			double ev_dt = ev->align_dt, adj_thresh = thresh;
			const struct axes ev_ord = { .lr = ewma_get_last(&ev->avg[0]), .cs = ewma_get_last(&ev->avg[1]) };
			struct axes ev_dir = { .lr = ewma_get_last(&ev->avg[2]), .cs = ewma_get_last(&ev->avg[3]) };
			if (ev->t_delay_est < 0) {
				const double dt = estimate_delay(de, hist, ev->align_dt, &ev->align_max, &de_bin_idx);
				const double tol = (evc->uev_action == UNALIGNED_EVENT_ACTION_ALIGN) ? de->ra_tol : de->tol;
				const double avg_v = (isnan(dt) || fabs(dt) > de->tol) ? -1.0 : 1.0;
				const double prev_align_avg[2] = { ewma_get_last(&ev->align_avg), ewma_get_last(&hist->align_avg) };
				const double align_wavg = (ewma_run(&ev->align_avg, avg_v)+ewma_run(&hist->align_avg, avg_v))*0.5;
				if (isnan(dt) || fabs(dt-ev->align_dt) > tol
			#if DELAY_EST_FRONT_BIAS
					|| (axes_rear(&ev->align_max) && (fabs(dt) > de->tol || align_wavg < DELAY_EST_AVG_THRESH))
			#endif
				) {
					#if DELAY_EST_VERBOSITY
						LOG_FMT(LL_VERBOSE, "%s: unaligned event: max_cs=%g° dt=%.1fµs (%.2f)", __func__,
							TO_DEGREES(ev->align_max.cs), dt*1e6/de->fs, dt);
					#endif
					const int dt_valid = (!isnan(dt) && axes_mag(&ev->align_max) >= de->thresh);
					if (evc->uev_action == UNALIGNED_EVENT_ACTION_ALIGN && dt_valid
				#if DELAY_EST_FRONT_BIAS
						&& !(axes_rear(&ev->align_max) && fabs(dt) > de->tol)
				#endif
					) {
						ev_dir = ev->align_max;
						ev_dt = dt;
					}
					else if (evc->uev_action) {
						ev_dir = ev_ord;
						ev->flags[1] |= EVENT_FLAG_UNALIGNED;
						if (dt_valid || (align_wavg >= DELAY_EST_AVG_THRESH && ev_dir.cs < 0.0)) {
							if (ev_dir.cs < -M_PI/16) ev_dir.lr = 0.0;
							else if (dt_valid) ev_dir.lr = ev->align_max.lr;
							ev_dir.cs = 0.0;
						#if DELAY_EST_ALIGN_RESET
							if (align_wavg >= DELAY_EST_AVG_THRESH) ev_dt = 0.0;
						#endif
						}
					}
				}
				else if (axes_mag(&ev->align_max) > axes_mag(&ev_dir)) ev_dir = ev->align_max;
				const int prev_unaligned = ev->unaligned;
				ev->unaligned = (align_wavg < DELAY_EST_AVG_THRESH || fabs(ev_dt) > de->tol);
				if (hist->n && !ev->unaligned && axes_strongly_rear(&ev_dir)) {
					double wnrb = 0.0, max_wnrb = 0.0;
					for (int i = 0; i < hist->n; ++i) {
						struct delay_est_state *xde = &hist->de[i];
						if (xde != de) {
							const struct axes xdir = { .lr = xde->lr[xde->dt], .cs = xde->cs[xde->dt] };
							if (axes_strongly_rear(&xdir) && fabs(xdir.cs)*1.1 >= xde->max_abs_cs) {
								const double d_lr = fabs(xdir.lr-ev_dir.lr), d_cs = fabs(xdir.cs-ev_dir.cs);
								wnrb += smoothstep(1.0-MAXIMUM(d_lr, d_cs)*(16/M_PI))*exp(-square((de->t_on-xde->t_on)*de->tos));
							}
							else wnrb = 0.0;
						}
						else wnrb += 1.0;
						if (wnrb > max_wnrb) max_wnrb = wnrb;
					}
					if (max_wnrb*7.0 < hist->n) ev->flags[1] |= EVENT_FLAG_NO_DIRECT;
				}
				if (hist->n && !(ev->flags[1] & EVENT_FLAG_UNALIGNED)) {
					double thresh_fact = 0.0;
					const double ev_ndt = ev_dt*DELAY_EST_OVERSAMPLE*de->ws;
					const double ntol = de->tol*DELAY_EST_OVERSAMPLE*de->ws;
					for (int i = 0; i < hist->n; ++i) {
						struct delay_est_state *xde = &hist->de[i];
						if (xde == de || !xde->t_on) continue;
						if (ntol < xde->tol*DELAY_EST_OVERSAMPLE*xde->ws) {
							const double xfdt = ev_ndt/xde->ws;
							const int xdt = lrint(xfdt);
							const struct axes xdir = {
								.lr = interp_point_quadratic(&xde->lr[xdt+xde->dt-1], xfdt-xdt),
								.cs = interp_point_quadratic(&xde->cs[xdt+xde->dt-1], xfdt-xdt),
							};
							thresh_fact += smoothstep(1.0-(fabs(xdir.lr-ev_dir.lr)+fabs(xdir.cs-ev_dir.cs))*(16/M_PI))
								* exp(-square((de->t_on-xde->t_on)*de->tos));
						}
						else for (int k = 0; k < LENGTH(xde->prev) && xde->prev[k].t_on; ++k) {
							const double d_lr = fabs(xde->prev[k].ax.lr - ev_dir.lr);
							const double d_cs = fabs(xde->prev[k].ax.cs - ev_dir.cs);
							thresh_fact += smoothstep(1.0-(d_lr+d_cs)*(16/M_PI))
								* smoothstep(1.0-fabs(xde->prev[k].ndt-ev_ndt)/ntol)
								* exp(-square((de->t_on-xde->prev[k].t_on)*de->tos));
						}
					}
					adj_thresh = event_thresh_adj(thresh, thresh*de->ev_thr, thresh_fact/(hist->n-1));
				}
				else adj_thresh = thresh*de->ev_thr;
				if (ev->max[1] < adj_thresh) {
					ewma_set(&ev->align_avg, prev_align_avg[0]);
					ewma_set(&hist->align_avg, prev_align_avg[1]);
					ev->unaligned = prev_unaligned;
				}
			}
			else if (axes_mag(&ev_dir) > evc->diff_lim) {
				ev->flags[1] |= EVENT_FLAG_USE_ORD;
				ev_dir = ev_ord;
			}
			ev->t_delay_est = ev->t_sample = 0;
			if (ev->flags[1] & EVENT_FLAG_ALLOW_MASK && (ev->flags[1] & EVENT_FLAG_UNALIGNED
					|| (ev->flags[1] & EVENT_FLAG_USE_ORD && !(ev->flags[0] & EVENT_FLAG_USE_ORD)))) {
				++ev->ignore_count;
				/* LOG_FMT(LL_VERBOSE, "%s(): ignoring event: lr: %+06.2f°; cs: %+06.2f°",
					__func__, TO_DEGREES(ev_dir.lr), TO_DEGREES(ev_dir.cs)); */
			}
			else if (!have_delay_est && evc->rear_ev_mask > 0.0 && axes_rear(&ev_dir)
					&& ((ev->flags[1] & EVENT_FLAG_L && l_event < adj_thresh*evc->rear_ev_mask)
						|| (ev->flags[1] & EVENT_FLAG_R && r_event < adj_thresh*evc->rear_ev_mask))) {
				++ev->ignore_count;
				/* LOG_FMT(LL_VERBOSE, "%s(): ignoring short-duration rear event: lr: %+06.2f°; cs: %+06.2f°",
					__func__, TO_DEGREES(ev_dir.lr), TO_DEGREES(ev_dir.cs)); */
			}
			else if (ev->max[1] < adj_thresh) {
				++ev->ignore_count;
				/* LOG_FMT(LL_VERBOSE, "%s(): ignoring below-threshold event: lr: %+06.2f°; cs: %+06.2f°",
					__func__, TO_DEGREES(ev_dir.lr), TO_DEGREES(ev_dir.cs)); */
			}
			else {
				if (have_delay_est && !(ev->flags[1] & EVENT_FLAG_UNALIGNED)) {
					delay_est_bin_event(de, de_bin_idx, ev_dt);
					delay_est_set_prev(de, ev_dt, &ev_dir);
				}
				if (have_delay_est && evc->rear_ev_mask > 0.0 && !ev->unaligned && axes_rear(&ev_dir)
						&& ((ev->flags[1] & EVENT_FLAG_L && l_event < adj_thresh*evc->rear_ev_mask)
							|| (ev->flags[1] & EVENT_FLAG_R && r_event < adj_thresh*evc->rear_ev_mask))) {
					if (!axes_rear(&ax_last)) ev_dir.cs = ev_dir.lr = 0.0;
					ev->flags[1] |= EVENT_FLAG_NO_DIRECT;
					/* LOG_FMT(LL_VERBOSE, "%s(): short-duration rear event: lr: %+06.2f°; cs: %+06.2f°",
						__func__, TO_DEGREES(ev_dir.lr), TO_DEGREES(ev_dir.cs)); */
				}
				ev->t_hold = ev->t;
				if (ev->flags[1] & EVENT_FLAG_USE_ORD) {
					ev->ord_factor += 1.0;
					++ev->ord_count;
				}
				else ++ev->diff_count;
				if (ev_dt != ev->align_dt) {
					ev->align_dt = ev_dt;
					ev->realign = 1;
					#if DELAY_EST_VERBOSITY
						LOG_FMT(LL_VERBOSE, "%s: align: dt=%.1fµs cs=%g°", __func__,
							ev->align_dt*1e6/de->fs, TO_DEGREES(ev_dir.cs));
					#endif
				}
				ev->dir = ev_dir;
				ev->flags[0] = ev->flags[1];
				ev->max[0] = ev->max[1];
				ev->t_end[0] = ev->t_end[1];
				ev->ds_diff = 1.0 + smoothstep((ev->max[1]-adj_thresh)/(adj_thresh*DIFF_WEIGHT_SCALE))*DIFF_SENS_WEIGHT;
				/* LOG_FMT(LL_VERBOSE, "%s(): event: type: %4s; max: %6.3f; lr: %+06.2f°; cs: %+06.2f°",
					__func__, (ev->flags[1] & EVENT_FLAG_USE_ORD) ? "ord" : "diff", ev->max[1],
					TO_DEGREES(ev->dir.lr), TO_DEGREES(ev->dir.cs)); */
			}
		}
	}

	const double l_off_norm = (-pwr_env->l + ewma_run(&ev->offset[0], pwr_env->l))
		/ (ewma_run(&ev->offset[2], l_pwr_xf)+DBL_MIN);
	const double r_off_norm = (-pwr_env->r + ewma_run(&ev->offset[1], pwr_env->r))
		/ (ewma_run(&ev->offset[3], r_pwr_xf)+DBL_MIN);
	if (ev->t_off_ord) {
		//LOG_FMT(LL_VERBOSE, "offset: l=%.3f r=%.3f", l_off_norm/ev->off_thresh, r_off_norm/ev->off_thresh);
		if ((ev->off_flags & EVENT_FLAG_L && l_off_norm <= 0.0)
				|| (ev->off_flags & EVENT_FLAG_R && r_off_norm <= 0.0)) {
			//LOG_FMT(LL_VERBOSE, "offset end: t=%zd", ev->t);
			ev->t_off_ord = 0;
			ev->off_flags = 0;
		}
		if (ev->t == ev->t_off_ord && ewma_get_last(&ev->drift_scale[1]) < DS_OFF_SCALE) {
			ewma_set(&ev->drift_scale[1], DS_OFF_SCALE);
			ev->rts_off = 1.0;
		}
	}
	else if (l_off_norm > ev->off_thresh || r_off_norm > ev->off_thresh) {
		ev->t_off_ord = ev->t + evc->sample_frames;
		//LOG_FMT(LL_VERBOSE, "offset start: t=%zd", ev->t_off_ord);
		if (l_off_norm > ev->off_thresh) ev->off_flags |= EVENT_FLAG_L;
		if (r_off_norm > ev->off_thresh) ev->off_flags |= EVENT_FLAG_R;
	}

	const double ord_lr_err = ax_last.lr - ord_lp_d_notched.lr;
	const double ord_cs_err = ax_last.cs - ord_lp_d_notched.cs;
	const double ord_abs_err = (fabs(ord_lr_err)+fabs(ord_cs_err))*M_2_PI;
	const double ds_ord = ewma_run_set_max(&ev->drift_scale[0], ev->ds_ord_buf[ev->buf_p]*(1.0 + ord_abs_err*ORD_SENS_ERR))
		* ewma_run_scale(&ev->drift_scale[1], 1.0, ev->rts_off);
	const double max_d = ev->max_buf[ev->buf_p];
	ev->max_buf[ev->buf_p] = MAXIMUM(l_event, r_event);
#if DEBUG_POWER_ERROR
	ewma_set(&ev->pwrcmp_factor, 1.0);
#else
	ewma_run_scale_asym(&ev->pwrcmp_factor, 1.0-smoothstep(max_d*ev->pcf_sens)*(1.0-PWRCMP_FACTOR_MIN),
		ewma_get_last(&ev->drift_scale[1]), PWRCMP_RISE_TIME/PWRCMP_FALL_TIME);
#endif
	if (ev->t_hold) {
		ax->lr = ax_ev->lr = ewma_run_scale(&ev->drift[2], ev->dir.lr, ev->ds_diff);
		ax->cs = ax_ev->cs = ewma_run_scale(&ev->drift[3], ev->dir.cs, ev->ds_diff);
		ewma_set(&ev->drift[0], ax->lr);
		ewma_set(&ev->drift[1], ax->cs);
		if (!ev->t_end[0] && ((ev->flags[0] & EVENT_FLAG_L && adapt.l < DBL_MIN)
				|| (ev->flags[0] & EVENT_FLAG_R && adapt.r < DBL_MIN))) {
			ev->t_end[0] = ev->t + evc->sample_frames;
		}
		if ((ev->t - ev->t_hold >= evc->max_hold_frames) || (ev->t_end[0] && ev->t >= ev->t_end[0])) {
			const ssize_t ev_d = ((ev->t_end[0]) ? ev->t_end[0] : ev->t) - ev->t_hold;
			//LOG_FMT(LL_VERBOSE, "event duration: %zd", ev_d);
			if (ev_d < evc->max_hold_frames) ++ev->early_count;
			if (!ev->t_end[0]) ewma_set(&ev->drift_scale[0], 1.0);
			if (ev->t_end[0] && ev->t >= ev->t_end[0]) {
				const double rts_off = 1.0 + (evc->max_hold_frames-ev_d)*evc->offset_scale_slope;
				const double ds_off = rts_off * DS_OFF_SCALE;
				if (ewma_get_last(&ev->drift_scale[1]) < ds_off) {
					ewma_set(&ev->drift_scale[1], ds_off);
					ev->rts_off = rts_off;
					//LOG_FMT(LL_VERBOSE, "ds_off=%.3g rts_off=%.3g", ds_off, rts_off);
				}
			}
			ev->t_hold = 0;
		}

		const double dpwr_lr_err = ev->dir.lr - ax->lr;
		const double dpwr_cs_err = ev->dir.cs - ax->cs;
		ax_dpwr->lr = ax->lr + ewma_run_scale_set_abs_max(&ev->drift_err[2], dpwr_lr_err, ev->ds_diff);
		ax_dpwr->cs = ax->cs + ewma_run_scale_set_abs_max(&ev->drift_err[3], dpwr_cs_err, ev->ds_diff);
		ewma_set(&ev->drift_err[0], ewma_get_last(&ev->drift_err[2]));
		ewma_set(&ev->drift_err[1], ewma_get_last(&ev->drift_err[3]));
	}
	else {
		ax->lr = ewma_run_scale(&ev->drift[0], ord_lp_d_notched.lr, ds_ord);
		ax->cs = ewma_run_scale(&ev->drift[1], ord_lp_d_notched.cs, ds_ord);
		ewma_set(&ev->drift[2], ax->lr);
		ewma_set(&ev->drift[3], ax->cs);
		ax_ev->lr = ax_ev->cs = 0.0;

		const double dpwr_lr_err = ord_lp_d.lr - ax->lr;
		const double dpwr_cs_err = ord_lp_d.cs - ax->cs;
		const double dpwr_abs_err = (fabs(dpwr_lr_err)+fabs(dpwr_cs_err))*M_2_PI;
		const double ds_dpwr = (1.0 + dpwr_abs_err*ORD_DPWR_SENS_ERR) * ev->ds_ord_buf[ev->buf_p]
			* ewma_get_last(&ev->drift_scale[1]);
	#if ORD_DPWR_USE_ABS_MAX
		ax_dpwr->lr = ax->lr + ewma_run_scale_set_abs_max(&ev->drift_err[0], dpwr_lr_err, ds_dpwr);
		ax_dpwr->cs = ax->cs + ewma_run_scale_set_abs_max(&ev->drift_err[1], dpwr_cs_err, ds_dpwr);
	#elif defined(ORD_DPWR_FALL_SCALE)
		const double ds_dpwr_fall = ds_dpwr*ORD_DPWR_FALL_SCALE;
		ax_dpwr->lr = ax->lr + ewma_run_scale_abs_asym(&ev->drift_err[0], dpwr_lr_err, ds_dpwr, ds_dpwr_fall);
		ax_dpwr->cs = ax->cs + ewma_run_scale_abs_asym(&ev->drift_err[1], dpwr_cs_err, ds_dpwr, ds_dpwr_fall);
	#else
		ax_dpwr->lr = ax->lr + ewma_run_scale(&ev->drift_err[0], dpwr_lr_err, ds_dpwr);
		ax_dpwr->cs = ax->cs + ewma_run_scale(&ev->drift_err[1], dpwr_cs_err, ds_dpwr);
	#endif
		ewma_set(&ev->drift_err[2], ewma_get_last(&ev->drift_err[0]));
		ewma_set(&ev->drift_err[3], ewma_get_last(&ev->drift_err[1]));
	}
	norm_axes(ax);
	norm_axes(ax_dpwr);
	if (ev->unaligned && ewma_get_last(&ev->rs_scale) > 0.0) {
		if (ax->cs >= 0.0 || ax_last.cs >= 0.0) ewma_set(&ev->rs_scale, 0.0);
		else if (ewma_get_last(&ev->rs_scale) < 0.0001) ewma_set(&ev->rs_scale, 0.0);
		else ewma_run_scale(&ev->rs_scale, 0.0, (ev->t_hold) ? ev->ds_diff : (RISE_TIME_FAST/ACCOM_TIME)*ds_ord);
	}
	else if (!ev->unaligned && ewma_get_last(&ev->rs_scale) < 1.0) {
		if (ax->cs >= 0.0 || ax_last.cs >= 0.0) ewma_set(&ev->rs_scale, 1.0);
		else if (ewma_get_last(&ev->rs_scale) > 0.9999) ewma_set(&ev->rs_scale, 1.0);
		else ewma_run_scale(&ev->rs_scale, 1.0, (ev->t_hold) ? ev->ds_diff : (RISE_TIME_FAST/ACCOM_TIME)*ds_ord);
	}
	ewma_run_set_max(&ev->ord_notch_scale, ord_notch_scale(ax));
	ev->ds_ord_buf[ev->buf_p] = 1.0;
	if (l_mask_norm_sm > ev->ds_ord_thresh || r_mask_norm_sm > ev->ds_ord_thresh) {
		const double x = (MAXIMUM(l_mask_norm_sm, r_mask_norm_sm) - ev->ds_ord_thresh)
			/ (ev->ds_ord_thresh*(1.5/ORD_WEIGHT_THRESH-1.0));
		ev->ds_ord_buf[ev->buf_p] = smoothstep(x)*ORD_SENS_WEIGHT + 1.0;
	}
	++ev->t;
	ev->buf_p = CBUF_NEXT(ev->buf_p, ev->buf_len);
}

void calc_matrix_coefs(const struct axes *ax, const struct axes *ax_dpwr, const struct cmc_params *p,
	struct matrix_coefs *m, union cmc_shelf_mult *r_shelf_mult, int n_shelf_mult)
{
	const double lr = ax->lr, cs = ax->cs;
	const double abs_lr = fabs(lr), abs_cs = fabs(cs);

	/* initial surround elements */
	m->rsr = m->lsl = 1.0;
	m->rsl = m->lsr = 0.0;
	const double gl = 1.0+tan(abs_lr-M_PI_4), gl2 = gl*gl;
	const double gc_2 = 0.5+0.5*tan(abs_cs-M_PI_4);
	if (lr > 0.0) {
		m->lsl -= gl2;
		m->lsr -= gl;
	}
	else if (lr < 0.0) {
		m->rsl -= gl;
		m->rsr -= gl2;
	}
	if (cs > 0.0) {
		m->lsl -= gc_2; m->lsr -= gc_2;
		m->rsl -= gc_2; m->rsr -= gc_2;
	}
	else if (cs < 0.0) {
		const double sgc_2 = 0.5+0.5*tan((cs > -M_PI_4/2) ? abs_cs-M_PI_4 : cs);
		m->lsl -= sgc_2; m->lsr += sgc_2;
		m->rsl += sgc_2; m->rsr -= sgc_2;
	}

	/* power correction for uncorrelated input */
	const double pu_sl = pwr_sum(m->lsl, m->lsr);
	m->lsl /= pu_sl;
	m->lsr /= pu_sl;
	const double pu_sr = pwr_sum(m->rsl, m->rsr);
	m->rsl /= pu_sr;
	m->rsr /= pu_sr;

	/* initial front elements */
	if (cs >= 0.0) {
		m->rr = m->ll = 1.0;
		m->rl = m->lr = 0.0;
	}
	else {
		const double front_cs = (cs > -M_PI_4/2) ? 4.0*abs_cs : M_PI_2;
	#if MATRIX_PREEMPH
		const double front_lr_mult = p->adj*((abs_lr <= M_PI_4/2) ? 1.0 : square(tan(M_PI_2-2.0*abs_lr)));
	#else
		const double front_lr_mult = p->adj*((abs_lr <= M_PI_4/2) ? 1.0 :
			(abs_lr < M_PI_4*3/4) ? square(abs_lr*(-16/M_PI)+3.0) : 0.0);
	#endif
		m->rr = m->ll = -gc_2;
		m->rl = m->lr = gc_2;
		if (lr > 0.0) {
			m->ll -= gl2 * sin(front_cs) * front_lr_mult;
			m->lr += gl * (1.0-cos(front_cs)) * front_lr_mult;
		}
		else if (lr < 0.0) {
			m->rl += gl * (1.0-cos(front_cs)) * front_lr_mult;
			m->rr -= gl2 * sin(front_cs) * front_lr_mult;
		}
		const double cf_sm2 = square(MINIMUM(p->surr_mult[1], 1.0));
		const double cf = (1.0-sqrt((1.0-cf_sm2)/(1.0+cf_sm2)))*p->rs;
		m->ll = 1.0 + m->ll*cf;
		m->lr = m->lr*cf;
		m->rl = m->rl*cf;
		m->rr = 1.0 + m->rr*cf;

		/* power correction for uncorrelated input */
		const double pu_fl = pwr_sum(m->ll, m->lr);
		m->ll /= pu_fl;
		m->lr /= pu_fl;
		const double pu_fr = pwr_sum(m->rl, m->rr);
		m->rl /= pu_fr;
		m->rr /= pu_fr;
	}

	/* input phasor steering angles */
	const double ph_lr = ax_dpwr->lr, ph_cs = ax_dpwr->cs;
	const double abs_ph_lr = fabs(ph_lr), abs_ph_cs = fabs(ph_cs);

#if MATRIX_PREEMPH
	/* pre-emphasis of directional component */
	const double pe_gl = 1.0+tan(abs_ph_lr-M_PI_4), pe_gl2 = pe_gl*pe_gl;
	const double pe[2] = { pe_gl2*(1.0+cos(abs_ph_lr+M_PI_4)), pe_gl*tan(abs_ph_cs) };
	const double pe_sf = sqrt(1.0+square(MINIMUM(p->surr_mult[0], 1.0)))-1.0;
	if (ph_cs >= 0.0) {
		const double pe_gcs = (0.5+0.5*tan(abs_ph_cs-M_PI_4))*pe_sf;
		m->ll += pe_gcs; m->lr += pe_gcs;
		m->rl += pe_gcs; m->rr += pe_gcs;
		if (ph_lr > 0.0) {
			m->ll += pe[0]*pe_sf;
			m->lr += pe[1]*pe_sf;
		}
		else if (ph_lr < 0.0) {
			m->rl += pe[1]*pe_sf;
			m->rr += pe[0]*pe_sf;
		}
	}
	else if (ph_cs >= -M_PI_4/2) {
		const double pe_fsfw = pe_sf*cos(4.0*abs_ph_cs);
		const double pe_ssfw = M_SQRT1_2*sin(4.0*abs_ph_cs)*p->rs;
		if (ph_lr > 0.0) {
			m->ll += pe[0]*pe_fsfw; m->lr += pe[1]*pe_fsfw;
			m->lsl += pe[0]*pe_ssfw; m->lsr -= pe[1]*pe_ssfw;
		}
		else if (ph_lr < 0.0) {
			m->rl += pe[1]*pe_fsfw; m->rr += pe[0]*pe_fsfw;
			m->rsl -= pe[1]*pe_ssfw; m->rsr += pe[0]*pe_ssfw;
		}
	}
	else {
		const double pe_ssf = M_SQRT1_2*p->rs;
		const double pe_gcs = (0.5+0.5*tan(2.0*abs_ph_cs-M_PI_2))*(2-M_SQRT2)*pe_ssf;
		m->lsl += pe_gcs; m->lsr -= pe_gcs;
		m->rsl -= pe_gcs; m->rsr += pe_gcs;
		if (ph_lr > 0.0) {
			m->lsl += pe[0]*pe_ssf;
			m->lsr -= pe[1]*pe_ssf;
		}
		else if (ph_lr < 0.0) {
			m->rsl -= pe[1]*pe_ssf;
			m->rsr += pe[0]*pe_ssf;
		}
	}
#endif

	/* input phasors */
	const double sin_ph_lr = sin(ph_lr+M_PI_4), cos_ph_lr = cos(ph_lr+M_PI_4);
#if 0
	/* straightforward method */
	const double phase = (abs_ph_lr+abs_ph_cs>=M_PI_4)?(ph_cs<0.0)?-M_PI_4:M_PI_4:0.5*asin(sin(2.0*ph_cs)/cos(2.0*ph_lr));
	const double l_real = sin_ph_lr*cos(M_PI_4-phase), l_imag = sin_ph_lr*sin(M_PI_4-phase);
	const double r_real = cos_ph_lr*cos(phase-M_PI_4), r_imag = cos_ph_lr*sin(phase-M_PI_4);
#else
	/* faster method */
	double sin_theta, cos_theta;
	if (abs_ph_lr+abs_ph_cs < M_PI_4) {
		const double alpha = sqrt(1.0-square(sin(2.0*ph_cs)/cos(2.0*ph_lr)));
		const double beta = sqrt(1.0+alpha), gamma = sqrt(1.0-alpha);
		sin_theta = (ph_cs < 0.0) ? 0.5*(beta+gamma) : 0.5*(beta-gamma);
		cos_theta = (ph_cs < 0.0) ? 0.5*(beta-gamma) : 0.5*(beta+gamma);
	}
	else {
		sin_theta = (ph_cs < 0.0) ? 1.0 : 0.0;
		cos_theta = (ph_cs < 0.0) ? 0.0 : 1.0;
	}
	const double l_real = sin_ph_lr*cos_theta, l_imag = sin_ph_lr*sin_theta;
	const double r_real = cos_ph_lr*cos_theta, r_imag = cos_ph_lr*-sin_theta;
#endif

	/* squared level for directional input */
	const double gd_fl2 = square(m->ll*l_real + m->lr*r_real) + square(m->ll*l_imag + m->lr*r_imag);
	const double gd_fr2 = square(m->rl*l_real + m->rr*r_real) + square(m->rl*l_imag + m->rr*r_imag);
	const double gd_sl2 = square(m->lsl*l_real + m->lsr*r_real) + square(m->lsl*l_imag + m->lsr*r_imag);
	const double gd_sr2 = square(m->rsl*l_real + m->rsr*r_real) + square(m->rsl*l_imag + m->rsr*r_imag);

	/* power for directional input */
	const double pd_f = gd_fl2 + gd_fr2;
	const double pd_s = gd_sl2 + gd_sr2;

	/* directional power correction weighting */
	const double surr_mult2 = square(p->surr_mult[0]);
	double pdc_wf = 1.0;
	if (ph_cs < 0.0) {
		if (abs_ph_cs < abs_ph_lr) {
			const double w = (abs_ph_lr+abs_ph_cs > DBL_MIN) ? (abs_ph_lr-abs_ph_cs)/(abs_ph_lr+abs_ph_cs) : 0.0;
			const double pd_fw = pd_f*w*surr_mult2, pd_sw = pd_s*(1.0-w);
			pdc_wf = ((pd_fw >= pd_sw) ? M_PI_2-atan_approx(pd_sw/pd_fw) : atan_approx(pd_fw/pd_sw))*M_2_PI;
			if (pdc_wf < 1e-6) pdc_wf = 1e-6;
		}
		else pdc_wf = 1e-6;
	}
	const double pdc_ws = 1.0-pdc_wf;

	/* directional power correction and normalization */
	const double pd_ss = pd_s*surr_mult2, norm_mult2 = 1.0/(1.0+surr_mult2);
	const double pdc_x = ((1.0+surr_mult2)-pd_f-pd_ss)/(pd_f*pdc_wf+pd_ss*pdc_ws);
	const double pdc_f = safe_sqrt(norm_mult2*(1.0+pdc_x*pdc_wf));
	const double pdc_s = safe_sqrt(norm_mult2*surr_mult2*(1.0+pdc_x*pdc_ws));

	if (r_shelf_mult) {
		for (int i = 0; i < n_shelf_mult; ++i) {
			const double surr_mult_hf2 = square(r_shelf_mult[i].arg);
			const double pd_ss_hf = pd_s*surr_mult_hf2;
			const double pdc_x_hf = ((1.0+surr_mult_hf2)-pd_f-pd_ss_hf)/(pd_f*pdc_wf+pd_ss_hf*pdc_ws);
			const double norm_mult_hf2 = 1.0/(1.0+surr_mult_hf2);
			r_shelf_mult[i].ret.front = safe_sqrt(norm_mult_hf2*(1.0+pdc_x_hf*pdc_wf))/pdc_f;
			r_shelf_mult[i].ret.surr = safe_sqrt(norm_mult_hf2*surr_mult_hf2*(1.0+pdc_x_hf*pdc_ws))/MAXIMUM(pdc_s, DBL_MIN);
		}
	}

	m->ll *= pdc_f;
	m->lr *= pdc_f;
	m->rl *= pdc_f;
	m->rr *= pdc_f;
	m->lsl *= pdc_s;
	m->lsr *= pdc_s;
	m->rsl *= pdc_s;
	m->rsr *= pdc_s;
}

void surr_direct_pan(struct direct_path_state *dp, const struct axes *ax, const struct axes *ax_ev,
	int ev_hold, double ev_ds_diff, int ev_unaligned, int ev_no_direct, int have_rears, double r[4])
{
	const double x = fabs(ax->lr);
	r[0] = 1.0; r[1] = 0.0; r[2] = 0.0; r[3] = 0.0;
	if (dp->mode == DIRECT_PATH_EVENT) {
		const double x_ev = fabs(ax_ev->lr);
		if (!dp->enable && ev_hold && !ev_unaligned && !ev_no_direct) {
			const double eb = (-0.45*x_ev+0.8)*x_ev*x_ev-(M_PI/9);
			if (ax_ev->cs <= eb) {
				if (ax->cs >= 0.0) ewma_set(&dp->zs, 1.0);
				dp->enable = 1;
			}
		}
		if (dp->enable) {
			const double y0 = (-0.05*x+0.17)*x*x-(M_PI/32);
			const double y1 = (-0.15*x+0.37)*x*x-(M_PI/12);
			if (ev_hold) {
				const double y1_ev = (-0.15*x_ev+0.37)*x_ev*x_ev-(M_PI/12);
				if (ax_ev->cs >= y1_ev || ev_unaligned) {
					if (ax->cs >= 0.0) goto direct_path_finish;
					else dp->enable = 2;
				}
				else if (dp->enable > 1 && ax_ev->cs < y1_ev && !ev_unaligned && !ev_no_direct)
					dp->enable = 1;
			}
			else if (ax->cs >= y0) {
				direct_path_finish:
				dp->enable = 0;
				ewma_set(&dp->zs, 0.0);
				return;
			}
			const double zs = ewma_run_scale(&dp->zs, (dp->enable == 1) ? 1.0 : 0.0, ev_ds_diff);
			if (dp->enable > 1 && zs < 1e-4) goto direct_path_finish;
			const double m = M_PI_2/(y1-y0);
			const double z = MINIMUM(MAXIMUM((ax->cs-y0)*m, 0.0), M_PI_2) * zs;
			r[0] = cos(z); r[1] = sin(z); r[3] = z*(1.0/M_PI_2);
			if (have_rears) {
				const double y2 = x*(-1.22)+(M_PI/16), y3 = -x-(M_PI/8);
				const double m2 = M_PI_2/(y3-y2), g = r[1];
				const double z2 = MINIMUM(MAXIMUM((ax->cs-y2)*m2, 0.0), M_PI_2);
				r[1] = g*cos(z2); r[2] = g*sin(z2);
			}
		}
	}
	else if (dp->mode == DIRECT_PATH_STATIC) {
		const double y0 = (-0.45*x+0.8)*x*x-(M_PI/11);
		const double y1 = (-0.52*x+0.93)*x*x-(M_PI/8);
		const double m = M_PI_2/(y1-y0);
		const double z = MINIMUM(MAXIMUM((ax->cs-y0)*m, 0.0), M_PI_2);
		r[0] = cos(z); r[1] = sin(z); r[3] = z*(1.0/M_PI_2);
		if (have_rears) {
			const double y2 = x*(-1.0/2.0)-(M_PI/66), y3 = x*(-1.0/3.0)-(M_PI/6);
			const double m2 = M_PI_2/(y3-y2), g = r[1];
			const double z2 = MINIMUM(MAXIMUM((ax->cs-y2)*m2, 0.0), M_PI_2);
			r[1] = g*cos(z2); r[2] = g*sin(z2);
		}
	}
}

static const char *surr_map_2_2[] = { "LS", "RS", "LSd", "RSd" };
static const char *surr_map_2_4[] = { "LS", "RS", "LR", "RR", "LSd", "RSd", "LRd", "RRd" };

const char * matrix4_common_channel_label(struct effect *e, enum channel_layout id, int c0, int c1, int ch, int out)
{
	if (ch == c0) return (out)?"L":"Lt";
	if (ch == c1) return (out)?"R":"Rt";
	if (out && ch >= e->istream.channels) {
		const int idx = ch - e->istream.channels;
		if (id == CHANNEL_LAYOUT_2_2 && idx < LENGTH(surr_map_2_2)) return surr_map_2_2[idx];
		if (id == CHANNEL_LAYOUT_2_4 && idx < LENGTH(surr_map_2_4)) return surr_map_2_4[idx];
	}
	return NULL;
}

#ifdef DSP_STATUSLINES
void draw_steering_bar(double a, int is_event, struct steering_bar *bar)
{
	memset(bar->s, ' ', 31);
	int i = lrint(a*(-15/M_PI_4))+15;
	if (i > 30) i = 30;
	else if (i < 0) i = 0;
	#if 0
		snprintf(&bar->s[32-6], 6, "%4ld%%", lrint(a/M_PI_4*100.0));
	#else
		bar->s[31] = '\0';
	#endif
	char cursor_c = '*', fill_c = '-';
	if (is_event) {
		cursor_c = '#';
		fill_c = '=';
		bar->e = i+1;
	}
	if (bar->e) bar->s[bar->e-1] = '\'';
	bar->s[i] = cursor_c;
	if (i > 15) memset(&bar->s[15], fill_c, i-15);
	else if (i < 15) memset(&bar->s[i+1], fill_c, 15-i);
}
#endif
