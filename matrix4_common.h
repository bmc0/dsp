/*
 * This file is part of dsp.
 *
 * Copyright (c) 2020-2025 Michael Barbour <barbour.michael.0@gmail.com>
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

#ifndef DSP_MATRIX4_COMMON_H
#define DSP_MATRIX4_COMMON_H

#include <float.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include "effect.h"
#include "ewma.h"
#include "biquad.h"
#include "capn.h"
#include "util.h"

#define EVENT_THRESH          1.8
#define EVENT_END_THRESH      0.2
#define ENV_SMOOTH_TIME      30.0
#define EVENT_SMOOTH_TIME    30.0
#define ACCOM_TIME          300.0
#define RISE_TIME_FAST       30.0
#define RISE_TIME_SLOW      100.0
#define NORM_TIME           160.0
#define NORM_CROSSFEED        0.1
#define ORD_FACTOR_DECAY     10.0
#define EVENT_SAMPLE_TIME    30.0
#define EVENT_MAX_HOLD_TIME 200.0
#define EVENT_MASK_TIME     100.0
#define ORD_SENS_ERR          2.0
#define ORD_SENS_WEIGHT       3.0
#define ORD_WEIGHT_THRESH     0.3
#define ORD_OFFSET_THRESH     0.6
#define ORD_NOTCH_FREQ_1      4.0
#define ORD_NOTCH_GAIN_1    -10.3
#define ORD_NOTCH_FREQ_2     12.0
#define ORD_NOTCH_GAIN_2    -10.3
#define ORD_NOTCH_SCALE_RT    2.0  /* seconds */
#define DIFF_SENS_WEIGHT      2.0
#define DIFF_WEIGHT_SCALE     2.5
#define ORD_DPWR_SENS_ERR     2.0
/* #define ORD_DPWR_FALL_SCALE   2.0 */
#define PWRCMP_RISE_TIME    160.0
#define PWRCMP_FALL_TIME     15.0
#define PWRCMP_FACTOR_MIN     0.1
#define OFFSET_BASE_SCALE     1.0

#define DELAY_EST_MAX_DELTA    0.8
#define DELAY_EST_SAMPLE_TIME 15.0
#define DELAY_EST_FRONT_BIAS   1
#define DELAY_EST_INDETERM     1.1
#define DELAY_EST_AVG_THRESH  -0.3
#define DELAY_EST_ALIGN_RESET  1
#define DELAY_EST_XBAND_SCALE  0.5

#define MATRIX_RS_DEFAULT          1.0
#define MATRIX_ADJ0_DEFAULT        0.5
#define MATRIX_ADJ1_DEFAULT        1.0
#define SURR_MULT_DEFAULT          M_SQRT1_2
#define SURR_MULT_REAR_DEFAULT     1.0
#define LOOKAHEAD_DEFAULT          0.5
#define LOOKAHEAD_MB_DEFAULT       0.5
#define SHELF_MULT_DEFAULT         M_SQRT1_2
#define SHELF_F0_DEFAULT         500.0
#define CT_PWRCMP_SHELF_DEFAULT    1.0
#define CT_PWRCMP_LP_DEFAULT       0.0
#define CT_PWRCMP_SENS_DEFAULT     0.1
#define LOWPASS_F0_DEFAULT      6000.0
#define LOWPASS_ORDER_DEFAULT      0.5
#define REAR_EVENT_MASK_DEFAULT    1.0
#define REAR_EVENT_MASK_MB_DEFAULT 0.0
#define DO_PHASE_FLIP_DEFAULT      0
#define USE_FIR_P_DEFAULT          0
#define DO_DPWR_DECOUPLE_DEFAULT   1
#define DIRECT_PATH_MODE_DEFAULT   DIRECT_PATH_NONE
#define UEV_ACTION_MB_DEFAULT      UNALIGNED_EVENT_ACTION_ALIGN
#define DO_XTC_MB_DEFAULT          0
#define XTC_GAIN_DEFAULT           0.2
#define XTC_ITD_DEFAULT          250.0
#define XTC_BP_FL_DEFAULT          0.0
#define XTC_BP_FH_DEFAULT       4000.0

#define FILTER_BANK_TYPE_DEFAULT CAPN_FILTER_ELLIPTIC

/* fade parameters when toggling effect via signal() */
#define FADE_TIME 500.0
/* 1 = linear; 2 = quarter sine; 3 = half sine; 4 = double-exponential sigmoid */
#define FADE_TYPE 3

#ifndef DOWNSAMPLE_FACTOR
	#define DOWNSAMPLE_FACTOR 1
#endif
#ifndef NORM_ACCOM_FACTOR
	#define NORM_ACCOM_FACTOR 0.9
#endif
#ifndef DIFF_OVERSHOOT
	#define DIFF_OVERSHOOT 1.001
#endif

/* 1 = linear; 2 = parabolic 2x; 3 = cubic B-spline; 4 = cubic Hermite; 5 = polyphase FIR (Blackman window) */
#ifndef CS_INTERP_TYPE
#if DOWNSAMPLE_FACTOR == 4 || DOWNSAMPLE_FACTOR == 2
	#define CS_INTERP_TYPE 5
#else
	#define CS_INTERP_TYPE 2
#endif
#endif

#define ENABLE_LOOKBACK 1
#define ORD_DPWR_USE_ABS_MAX 0
#define DEBUG_POWER_ERROR 0
#define MATRIX_PREEMPH 1

struct envs {
	double l, r, sum, diff;
};

struct smooth_state {
	struct ewma_state env[4], pwr_env[4];
};

struct axes {
	double lr, cs;
};

struct matrix_coefs {
	double ll, lr, rl, rr;
	double lsl, lsr, rsl, rsr;
};

struct svf_pk_state {
	double m0, m1, a0, alpha, beta;
};

struct delay_est_state {
	struct ewma_state agc[2], sm[2];
	double (*buf)[2], (*rot)[2], (*os)[2], (*ihc)[2];
	double *y, *w, *lr, *cs, *ym, *xy, *wn;
	double fs, tol, ra_tol, bin_tol, thresh, ws, tos;
	double ev_thr, max_abs_cs, lr_avg, area, width, ihc_norm[2];
	struct { double dt; size_t n; } bin[8];
	struct { struct axes ax; double ndt; ssize_t t_on; } prev[2];
	int p, len, os_len, idx, dt, ev_lag, n_bins, t_on_adj;
	ssize_t t_on;
};

struct delay_est_hist {
	struct ewma_state align_avg;
	struct delay_est_state *de;
	struct {
		char *mask;
		struct { double x, s; } *mat;
	} sim;
	int n;
};

struct event_state {
	struct ewma_state accom[6], norm[4], slow[2], smooth[2], avg[4];
	struct ewma_state drift[4], drift_scale[2], drift_err[4], offset[4];
	struct ewma_state pwrcmp_factor, ord_notch_scale, align_avg, rs_scale;
	struct biquad_state ord_lp[2];
	struct svf_pk_state ord_notch[4];
	struct axes dir, diff_last, align_max, *ord_buf, *ord_lp_buf;
#if ENABLE_LOOKBACK
	struct axes *diff_buf;
	double (*slope_buf)[2];
#endif
	double last[2], slope_last[2], clip_thresh, pcf_sens, max[2];
	double ord_factor, base_ord_ns, adj, ds_diff, off_thresh;
	double ds_ord_thresh, rts_off, align_dt;
	double *ds_ord_buf, *max_buf;
	ssize_t t, t_sample, t_delay_est, t_hold, t_end[2], t_off_ord;
	ssize_t ord_count, diff_count, early_count, ignore_count;
	int buf_len, buf_p, unaligned, realign;
	enum {
		EVENT_FLAG_L = 1<<0,
		EVENT_FLAG_R = 1<<1,
		EVENT_FLAG_USE_ORD = 1<<2,
		EVENT_FLAG_ALLOW_MASK = 1<<3,
		EVENT_FLAG_UNALIGNED = 1<<4,
		EVENT_FLAG_NO_DIRECT = 1<<5,
	} flags[2], sample_flags, off_flags;
};

enum unaligned_event_action {
	UNALIGNED_EVENT_ACTION_NONE = 0,
	UNALIGNED_EVENT_ACTION_NEUTRALIZE,
	UNALIGNED_EVENT_ACTION_ALIGN,
};

struct event_config {
	int sample_frames, max_hold_frames;
	enum unaligned_event_action uev_action;
	double ord_factor_c, diff_lim, rear_ev_mask, offset_scale_slope;
};

enum status_type {
	STATUS_TYPE_NONE = 0,
	STATUS_TYPE_BARS,
	STATUS_TYPE_TEXT,
};

struct cmc_params {
	double surr_mult[2], rs, adj;
};

union cmc_shelf_mult {
	double arg;
	struct { double front, surr; } ret;
};

enum channel_layout {
	CHANNEL_LAYOUT_2_2 = 0,
	CHANNEL_LAYOUT_2_4,
};

struct channel_layout_info {
	const char *name;
	enum channel_layout id;
	int nf, ns;
};

enum direct_path_mode {
	DIRECT_PATH_NONE = 0,
	DIRECT_PATH_EVENT,
	DIRECT_PATH_STATIC,
};

struct matrix4_config {
	int c0, c1, enable_signal, do_phase_flip, use_fir_p;
	int do_xtc, lookahead_frames, do_dpwr_decouple;
	double surr_mult[2], fb_stop[2], rear_ev_mask;
	double shelf_mult, shelf_f0, lowpass_f0, lowpass_order, contour_pwrcmp[3];
	double xtc_gain, xtc_itd, xtc_bp[2];
	enum status_type status_type;
	enum direct_path_mode dp_mode;
	enum capn_filter_type fb_type;
	enum unaligned_event_action uev_action;
	double matrix_rs, matrix_adj[2];
	const struct channel_layout_info *channel_layout;
	char fb_id[32];
#if DEBUG_POWER_ERROR
	FILE *pwr_err_file;
#endif
};

struct phase_flip_params {
	double c[2];
};

struct direct_path_state {
	struct ewma_state zs;
	int enable;
	enum direct_path_mode mode;
};

#define CALC_NORM_MULT(x) (1.0 / sqrt(1.0 + (x)*(x)))
#define TO_DEGREES(x) ((x)*M_1_PI*180.0)
#define TIME_TO_FRAMES(x, fs) lround((x)/1000.0 * (fs))
#define DOWNSAMPLED_FS(fs) (((double) (fs)) / DOWNSAMPLE_FACTOR)
#define CBUF_NEXT(x, len) (((x)+1<(len))?(x)+1:0)
#define CBUF_PREV(x, len) (((x)>0)?(x)-1:(len)-1)
#define CBUF_WRAP(x, len) (((x)<0)?(x)+(len):((x)>=(len))?(x)-(len):(x))

int matrix4_config_init(const struct effect_info *, const struct stream_info *, const char *,
	const char *, int, const char *const *, int, struct matrix4_config *);
void smooth_state_init(struct smooth_state *, double);
int delay_est_state_init(struct delay_est_state *, int, double, double, double, double, double, double, double);
void delay_est_state_cleanup(struct delay_est_state *);
int delay_est_hist_init(struct delay_est_hist *, struct delay_est_state *, int);
void delay_est_hist_cleanup(struct delay_est_hist *);
void phase_flip_init_params(struct phase_flip_params *, double);
void direct_path_state_init(struct direct_path_state *, double, enum direct_path_mode);
void event_state_cleanup(struct event_state *);
void calc_matrix_coefs(const struct axes *, const struct axes *, const struct cmc_params *,
	struct matrix_coefs *, union cmc_shelf_mult *, int);
void surr_direct_pan(struct direct_path_state *, const struct axes *, const struct axes *,
	int, double, int, int, int, double [4]);
const char * matrix4_common_channel_label(struct effect *, enum channel_layout, int, int, int, int);

#ifdef DSP_STATUSLINES
struct steering_bar {
	char s[32];
	int e;
};
void draw_steering_bar(double, int, struct steering_bar *);
#endif

/* private functions */
int event_state_init_priv(struct event_state *, double, double, double, double);
void event_config_init_priv(struct event_config *, double, double, double, enum unaligned_event_action);
void process_events_priv(struct event_state *, const struct event_config *, const struct envs *,
	const struct envs *, struct delay_est_state *, struct delay_est_hist *, double,
	double, struct axes *, struct axes *, struct axes *);

static inline double smoothstep_nc(double x)
{
	return x*x*(3.0-2.0*x);
}

static inline double smoothstep(double x)
{
	if (x >= 1.0) return 1.0;
	if (x <= 0.0) return 0.0;
	return smoothstep_nc(x);
}

static inline double event_thresh_adj(double min, double max, double x)
{
#if 0
	const double c0 = 4.97870683678639430e-02;  /* exp(-3) */
	const double c1 = 1.05239569649125595e+00;  /* 1/(1+exp(-3)) */
	return (exp(-3.0*x)-c0)*c1*(max-min)+min;
#else
	const double c0 = 1.35335283236612692e-01;  /* exp(-2) */
	const double c1 = 1.15651764274966565e+00;  /* 1/(1+exp(-2)) */
	return (exp(-2.0*x)-c0)*c1*(max-min)+min;
#endif
}

#ifndef DSP_MATRIX4_COMMON_H_NO_STATIC_FUNCTIONS
/* note: must call event_state_cleanup() even on failure */
static int event_state_init(struct event_state *ev, const struct stream_info *istream, double base_thresh_scale,
	double base_ord_notch_scale, double pwrcmp_factor_sens)
{
	return event_state_init_priv(ev, DOWNSAMPLED_FS(istream->fs), base_thresh_scale,
		base_ord_notch_scale, pwrcmp_factor_sens);
}

static void event_config_init(struct event_config *evc, const struct stream_info *istream,
	double rear_ev_mask, enum unaligned_event_action uev_action)
{
	event_config_init_priv(evc, DOWNSAMPLED_FS(istream->fs), rear_ev_mask, DIFF_OVERSHOOT, uev_action);
}

static void process_events(struct event_state *ev, const struct event_config *evc, const struct envs *env,
	const struct envs *pwr_env, struct delay_est_state *de, struct delay_est_hist *hist, double thresh_scale,
	struct axes *ax, struct axes *ax_ev, struct axes *ax_dpwr)
{
	process_events_priv(ev, evc, env, pwr_env, de, hist, NORM_ACCOM_FACTOR, thresh_scale, ax, ax_ev, ax_dpwr);
#if 0
	ax->lr = 0.0; ax->cs = 0.0;
	*ax_ev = *ax; *ax_dpwr = *ax;
	ewma_set(&ev->pwrcmp_factor, 1.0);
#endif
}

static inline double fade_mult(ssize_t pos, ssize_t n, int is_out)
{
	double fade = (double) (n-pos) / n;
	if (is_out) fade = 1.0 - fade;
#if FADE_TYPE == 1
	return fade;
#elif FADE_TYPE == 2
	return sin(fade*M_PI_2);
#elif FADE_TYPE == 3
	return (1.0 - cos(fade*M_PI)) * 0.5;
#elif FADE_TYPE == 4
	return (fade <= 0.5) ? 4.0 * fade*fade*fade : 1.0 - 4.0 * (1.0-fade)*(1.0-fade)*(1.0-fade);
#else
	#error "illegal FADE_TYPE"
#endif
}

static inline void calc_input_envs(struct smooth_state *sm, double l, double r, struct envs *env, struct envs *pwr_env)
{
	const double sum = l+r, diff = l-r;

	env->l = ewma_run(&sm->env[0], fabs(l));
	env->r = ewma_run(&sm->env[1], fabs(r));
	env->sum = ewma_run(&sm->env[2], fabs(sum));
	env->diff = ewma_run(&sm->env[3], fabs(diff));

	pwr_env->l = ewma_run(&sm->pwr_env[0], l*l);
	pwr_env->r = ewma_run(&sm->pwr_env[1], r*r);
	pwr_env->sum = ewma_run(&sm->pwr_env[2], sum*sum);
	pwr_env->diff = ewma_run(&sm->pwr_env[3], diff*diff);
}

static inline void delay_est_insert(struct delay_est_state *de, double l, double r)
{
	if (de->buf) {
		de->buf[de->p][0] = l;
		de->buf[de->p][1] = r;
		de->p = CBUF_NEXT(de->p, de->len);
	}
}

static inline double phase_flip_pos_rs(struct axes *ax, double rs)
{
	if (ax->cs >= 0.0) return 0.5;
	const double x = fabs(ax->lr);
	const double y = ax->cs*rs/((-0.45*x+0.8)*x*x-(M_PI/8));
	const double z = y*y*0.5+0.5;
	return MINIMUM(z, rs);
}

static inline double phase_flip_ap1_c0(const struct phase_flip_params *pf, double pos)
{
	return exp(pos*(pf->c[1]-pf->c[0])+pf->c[0])-1.0;
}

#if DOWNSAMPLE_FACTOR > 1
#if CS_INTERP_TYPE == 1
/* linear */
#define CS_INTERP_PEEK(s) ((s)->y[1])
#define CS_INTERP_DELAY_FRAMES (1*DOWNSAMPLE_FACTOR)
struct cs_interp_state {
	double c0, y[2];
};

static inline void cs_interp_insert(struct cs_interp_state *s, double x)
{
	double *y = s->y;
	y[0] = y[1];
	y[1] = x;
	s->c0 = y[1]-y[0];
}

static inline double cs_interp(const struct cs_interp_state *s, int x)
{
	const double t = x * (1.0/DOWNSAMPLE_FACTOR);
	return s->y[0] + t*s->c0;
}
#elif CS_INTERP_TYPE == 2
/* parabolic 2x -- Niemitalo, Olli, "Polynomial Interpolators for
 * High-Quality Resampling of Oversampled Audio," October 2001. */
#define CS_INTERP_PEEK(s) ((s)->y[2])
#define CS_INTERP_DELAY_FRAMES (3*DOWNSAMPLE_FACTOR)
struct cs_interp_state {
	double c[3];
	double y[4];
};

static void cs_interp_insert(struct cs_interp_state *s, double x)
{
	double *y = s->y, *c = s->c;
	memmove(y, y+1, sizeof(double)*3);
	y[3] = x;
	const double a = y[2]-y[0];
	c[0] = (1.0/2.0)*y[1] + (1.0/4.0)*(y[0]+y[2]);
	c[1] = (1.0/2.0)*a;
	c[2] = (1.0/4.0)*(y[3]-y[1]-a);
}

static inline double cs_interp(const struct cs_interp_state *s, int x)
{
	const double *c = s->c, t = x * (1.0/DOWNSAMPLE_FACTOR);
	return (c[2]*t+c[1])*t+c[0];
}
#elif CS_INTERP_TYPE == 3
/* cubic B-spline */
#define CS_INTERP_PEEK(s) ((s)->y[2])
#define CS_INTERP_DELAY_FRAMES (3*DOWNSAMPLE_FACTOR)
struct cs_interp_state {
	double c[4];
	double y[4];
};

static void cs_interp_insert(struct cs_interp_state *s, double x)
{
	double *y = s->y, *c = s->c;
	memmove(y, y+1, sizeof(double)*3);
	y[3] = x;
	const double a = y[0]+y[2];
	c[0] = (1.0/6.0)*a + (2.0/3.0)*y[1];
	c[1] = (1.0/2.0)*(y[2]-y[0]);
	c[2] = (1.0/2.0)*a - y[1];
	c[3] = (1.0/2.0)*(y[1]-y[2]) + (1.0/6.0)*(y[3]-y[0]);
}

static inline double cs_interp(const struct cs_interp_state *s, int x)
{
	const double *c = s->c, t = x * (1.0/DOWNSAMPLE_FACTOR);
	return ((c[3]*t+c[2])*t+c[1])*t+c[0];
}
#elif CS_INTERP_TYPE == 4
/* cubic Hermite */
#define CS_INTERP_PEEK(s) ((s)->y[2])
#define CS_INTERP_DELAY_FRAMES (3*DOWNSAMPLE_FACTOR)
struct cs_interp_state {
	double c[4];
	double y[4];
};

static void cs_interp_insert(struct cs_interp_state *s, double x)
{
	double *y = s->y, *c = s->c;
	memmove(y, y+1, sizeof(double)*3);
	y[3] = x;
	c[0] = y[1];
	c[1] = (1.0/2.0)*(y[2]-y[0]);
	c[2] = y[0] - (5.0/2.0)*y[1] + 2.0*y[2] - (1.0/2.0)*y[3];
	c[3] = (1.0/2.0)*(y[3]-y[0]) + (3.0/2.0)*(y[1]-y[2]);
}

static inline double cs_interp(const struct cs_interp_state *s, int x)
{
	const double *c = s->c, t = x * (1.0/DOWNSAMPLE_FACTOR);
	return ((c[3]*t+c[2])*t+c[1])*t+c[0];
}
#elif CS_INTERP_TYPE == 5
/* polyphase FIR (Blackman window) */
#define CS_INTERP_PEEK(s) ((s)->y[DOWNSAMPLE_FACTOR-1])
#if DOWNSAMPLE_FACTOR == 2
#define CS_INTERP_DELAY_FRAMES (4*DOWNSAMPLE_FACTOR-1)
struct cs_interp_state {
	double y[2], m[12];
	int p;
};

static void cs_interp_insert(struct cs_interp_state *state, double x)
{
	const double r[6] = {
		1.070924528086533e-02*x, 5.158730158730156e-02*x,
		1.349206349206349e-01*x, 2.499999999999999e-01*x,
		3.543701197984997e-01*x, 3.968253968253968e-01*x,
	};
	int p = state->p;
	double *m = state->m, *y = state->y;
	y[0]=m[p++]+r[0]; y[1]=m[p++]+r[1];
	memset(&m[state->p], 0, sizeof(double)*2);
	if (p==12) p=0;
	state->p = p;
	m[p++]+=r[2]; m[p++]+=r[3]; if (p==12) p=0;
	m[p++]+=r[4]; m[p++]+=r[5]; if (p==12) p=0;
	m[p++]+=r[4]; m[p++]+=r[3]; if (p==12) p=0;
	m[p++]+=r[2]; m[p++]+=r[1]; if (p==12) p=0;
	m[p++]+=r[0];
}
#elif DOWNSAMPLE_FACTOR == 4
#define CS_INTERP_DELAY_FRAMES (3*DOWNSAMPLE_FACTOR-1)
struct cs_interp_state {
	double y[4], m[16];
	int p;
};

static void cs_interp_insert(struct cs_interp_state *state, double x)
{
	const double r[8] = {
		8.707604904333586e-03*x, 3.955155321828940e-02*x,
		1.024343698348400e-01*x, 2.023809523809523e-01*x,
		3.302221271950125e-01*x, 4.604484467817105e-01*x,
		5.586358980658138e-01*x, 5.952380952380951e-01*x,
	};
	int p = state->p;
	double *m = state->m, *y = state->y;
	y[0]=m[p++]+r[0]; y[1]=m[p++]+r[1]; y[2]=m[p++]+r[2]; y[3]=m[p++]+r[3];
	memset(&m[state->p], 0, sizeof(double)*4);
	p &= 0xf;
	state->p = p;
	m[p++]+=r[4]; m[p++]+=r[5]; m[p++]+=r[6]; m[p++]+=r[7];
	p &= 0xf;
	m[p++]+=r[6]; m[p++]+=r[5]; m[p++]+=r[4]; m[p++]+=r[3];
	p &= 0xf;
	m[p++]+=r[2]; m[p++]+=r[1]; m[p++]+=r[0];
}
#elif DOWNSAMPLE_FACTOR == 8
#define CS_INTERP_DELAY_FRAMES (3*DOWNSAMPLE_FACTOR-1)
struct cs_interp_state {
	double y[8], m[32];
	int p;
};

static void cs_interp_insert(struct cs_interp_state *state, double x)
{
	const double r[16] = {
		2.093882380528402e-03*x, 8.707604904333586e-03*x,
		2.076182645115152e-02*x, 3.955155321828940e-02*x,
		6.642869577439980e-02*x, 1.024343698348400e-01*x,
		1.479431407089482e-01*x, 2.023809523809523e-01*x,
		2.640683323852150e-01*x, 3.302221271950125e-01*x,
		3.971252630479725e-01*x, 4.604484467817105e-01*x,
		5.156842147264761e-01*x, 5.586358980658138e-01*x,
		5.858946445253084e-01*x, 5.952380952380952e-01*x,
	};
	int p = state->p;
	double *m = state->m, *y = state->y;
	y[0]=m[p++]+r[0]; y[1]=m[p++]+r[1]; y[2]=m[p++]+r[2]; y[3]=m[p++]+r[3];
	y[4]=m[p++]+r[4]; y[5]=m[p++]+r[5]; y[6]=m[p++]+r[6]; y[7]=m[p++]+r[7];
	memset(&m[state->p], 0, sizeof(double)*8);
	p &= 0x1f;
	state->p = p;
	m[p++]+=r[8];  m[p++]+=r[9];  m[p++]+=r[10]; m[p++]+=r[11];
	m[p++]+=r[12]; m[p++]+=r[13]; m[p++]+=r[14]; m[p++]+=r[15];
	p &= 0x1f;
	m[p++]+=r[14]; m[p++]+=r[13]; m[p++]+=r[12]; m[p++]+=r[11];
	m[p++]+=r[10]; m[p++]+=r[9];  m[p++]+=r[8];  m[p++]+=r[7];
	p &= 0x1f;
	m[p++]+=r[6]; m[p++]+=r[5]; m[p++]+=r[4]; m[p++]+=r[3];
	m[p++]+=r[2]; m[p++]+=r[1]; m[p++]+=r[0];
}
#else
	#error "unsupported DOWNSAMPLE_FACTOR"
#endif
static inline double cs_interp(const struct cs_interp_state *state, int x)
{
	return state->y[x];
}
#else
	#error "illegal CS_INTERP_TYPE"
#endif
static inline void cs_interp_set(struct cs_interp_state *s, double x)
{
	for (int i = 0; i < LENGTH(s->y); ++i) cs_interp_insert(s, x);
}
#else
/* dummy definitions for DOWNSAMPLE_FACTOR=1 */
struct cs_interp_state {
	double m;
};
#define cs_interp_insert(s, x) do { (s)->m = x; } while(0)
#define cs_interp(s, x) ((s)->m)
#define cs_interp_set(s, x) cs_interp_insert(s, x)
#define CS_INTERP_PEEK(s) ((s)->m)
#define CS_INTERP_DELAY_FRAMES 0
#endif
#endif /* DSP_MATRIX4_COMMON_H_NO_STATIC_FUNCTIONS */

#endif
