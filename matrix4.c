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

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <float.h>
#include <math.h>
#include "matrix4.h"
#include "biquad.h"
#include "smf.h"
#include "allpass.h"
#include "util.h"

#define DOWNSAMPLE_FACTOR 32
#include "matrix4_common.h"

#define BASE_ORD_NOTCH_SCALE 0.7

struct dyn_shelf_state {
	sample_t c2, norm, sin_w0, cos_w0_p1;
	sample_t m0;
};

struct matrix4_state {
	int s, c0, c1;
	char disable, do_phase_flip, do_direct_path, do_dpwr_decouple, have_rears;
	enum status_type status_type;
	enum channel_layout layout_id;
	sample_t *bufs[2];
	struct biquad_state in_hp[2], in_lp[2];
	struct dyn_shelf_state surr_shelf[2], surr_lp[2], front_shelf[2], front_lp[2], sr_shelf[4];
	struct smooth_state sm;
	struct event_state ev;
	struct event_config evc;
	struct axes ax, ax_ev, ax_dpwr;
	struct smf_state bg_cs;
	struct {
		struct cs_interp_state ll, lr, rl, rr;
		struct cs_interp_state lsl, lsr, rsl, rsr;
		struct cs_interp_state g_surr_shelf, g_surr_lp, g_front_shelf, g_front_lp;
		struct cs_interp_state g_side_shelf, g_rear_shelf;
		struct cs_interp_state amb, sdir, rdir;
	} m_interp;
	struct cs_interp_state pf_ap_c0[2];
	struct ap1_state pf_ap[2];
	struct phase_flip_params pf_params;
	struct direct_path_state dp;
	double matrix_rs, matrix_adj[2];
	double surr_mult[2], shelf_mult, lowpass_mult, contour_pwrcmp[2];
	ssize_t len, p, fade_frames, fade_p;
#if DEBUG_POWER_ERROR
	struct {
		struct biquad_state lp[6], hp[6];
	} pwr_err_bp;
	struct ewma_state pwr_err[2];
	struct smf_state pwr_err_sm;
	FILE *pwr_err_file;
#endif
#ifdef DSP_STATUSLINES
	struct steering_bar lr_bar, cs_bar;
	struct statusline_state statusline;
	int statusline_registered;
#endif
};

static void dyn_shelf_init(struct dyn_shelf_state *state, double fs, double f0)
{
	const double w0 = 2*M_PI*f0 / fs;
	state->sin_w0 = sin(w0);
	state->cos_w0_p1 = cos(w0) + 1.0;
	state->norm = 1.0 / (state->sin_w0 + state->cos_w0_p1);
	state->c2 = (state->sin_w0 - state->cos_w0_p1) * state->norm;
	state->m0 = 0.0;
}

static sample_t dyn_shelf_run(struct dyn_shelf_state *state, sample_t s, sample_t g)
{
	const sample_t sn = s * state->norm;
	const sample_t gcp1 = g * state->cos_w0_p1;
	const sample_t c0s = (state->sin_w0 + gcp1) * sn;
	const sample_t c1s = (state->sin_w0 - gcp1) * sn;
	const sample_t r = c0s + state->m0;
	state->m0 = c1s - (state->c2 * r);
	return r;
}

static sample_t * matrix4_effect_run(struct effect *e, ssize_t *frames, sample_t *ibuf, sample_t *obuf)
{
	struct matrix4_state *state = (struct matrix4_state *) e->data;
	for (ssize_t i = 0; i < *frames; ++i) {
		const sample_t s0 = ibuf[i*e->istream.channels + state->c0];
		const sample_t s1 = ibuf[i*e->istream.channels + state->c1];
		const sample_t s0_bp = biquad(&state->in_lp[0], biquad(&state->in_hp[0], s0));
		const sample_t s1_bp = biquad(&state->in_lp[1], biquad(&state->in_hp[1], s1));

		struct envs env, pwr_env;
		calc_input_envs(&state->sm, s0_bp, s1_bp, &env, &pwr_env);

		#if DOWNSAMPLE_FACTOR > 1
		state->s = (state->s + 1 >= DOWNSAMPLE_FACTOR) ? 0 : state->s + 1;
		if (state->s == 0) {
		#else
		if (1) {
		#endif
			process_events(&state->ev, &state->evc, &env, &pwr_env, NULL, NULL,
				1.0, &state->ax, &state->ax_ev, &state->ax_dpwr);
			double matrix_adj = state->matrix_adj[0];
			if (state->do_direct_path) {
				double r_pan[4];
				surr_direct_pan(&state->dp, &state->ax, &state->ax_ev, !!state->ev.t_hold,
					state->ev.ds_diff, state->ev.unaligned, 0, state->have_rears, r_pan);
				cs_interp_insert(&state->m_interp.amb, r_pan[0]);
				cs_interp_insert(&state->m_interp.sdir, r_pan[1]);
				if (state->have_rears) cs_interp_insert(&state->m_interp.rdir, r_pan[2]);
				matrix_adj = state->matrix_adj[0]*(1.0-r_pan[3]) + state->matrix_adj[1]*r_pan[3];
			}

			double cur_fade_mult = 1.0;
			if (state->fade_p > 0) {
				cur_fade_mult = fade_mult(state->fade_p, state->fade_frames, state->disable);
				--state->fade_p;
			}
			else if (state->disable) cur_fade_mult = 0.0;

			const double w_step = smoothstep(state->ax.cs*(-2/M_PI_4));
			const double w = smf_asym_run(&state->bg_cs, w_step+1.0)-1.0;
			const double rs_scale = ewma_get_last(&state->ev.rs_scale), wct = w*rs_scale;
			const double sm_f[2] = { state->surr_mult[0]*cur_fade_mult, state->surr_mult[1]*cur_fade_mult };
			const double surr_mult_rear = rs_scale*sm_f[1] + (1.0-rs_scale)*sm_f[0];
			const double surr_mult = w*surr_mult_rear + (1.0-w)*sm_f[0];
			const double ct_pcf[2] = {
				state->contour_pwrcmp[0]*ewma_get_last(&state->ev.pwrcmp_factor),
				state->contour_pwrcmp[1]*ewma_get_last(&state->ev.pwrcmp_factor),
			};
			const double shelf_ct0 = wct + (1.0-wct)*state->shelf_mult;
			const double shelf_ct1 = (shelf_ct0-1.0)*ct_pcf[0] + 1.0;
			const double lp_ct0 = wct + (1.0-wct)*state->lowpass_mult;
			const double lp_ct1 = (lp_ct0-1.0)*ct_pcf[1] + 1.0;

			struct axes *ax_dpwr = (state->do_dpwr_decouple) ? &state->ax_dpwr : &state->ax;
			struct matrix_coefs m = {0};
			struct cmc_params cmc_p = {
				.surr_mult = { surr_mult, surr_mult_rear },
				.rs = state->matrix_rs*rs_scale,
				.adj = matrix_adj,
			};
			union cmc_shelf_mult r_shelf_mult[2] = {
				{ .arg = surr_mult*shelf_ct1 },
				{ .arg = surr_mult*lp_ct1 },
			};
			calc_matrix_coefs(&state->ax, ax_dpwr, &cmc_p, &m, r_shelf_mult, LENGTH(r_shelf_mult));

			cs_interp_insert(&state->m_interp.ll, m.ll);
			cs_interp_insert(&state->m_interp.lr, m.lr);
			cs_interp_insert(&state->m_interp.rl, m.rl);
			cs_interp_insert(&state->m_interp.rr, m.rr);

			cs_interp_insert(&state->m_interp.lsl, m.lsl);
			cs_interp_insert(&state->m_interp.lsr, m.lsr);
			cs_interp_insert(&state->m_interp.rsl, m.rsl);
			cs_interp_insert(&state->m_interp.rsr, m.rsr);

			cs_interp_insert(&state->m_interp.g_surr_shelf, shelf_ct0/shelf_ct1*r_shelf_mult[0].ret.surr);
			cs_interp_insert(&state->m_interp.g_surr_lp, lp_ct0/lp_ct1*r_shelf_mult[1].ret.surr);
			cs_interp_insert(&state->m_interp.g_front_shelf, r_shelf_mult[0].ret.front);
			cs_interp_insert(&state->m_interp.g_front_lp, r_shelf_mult[1].ret.front);

			if (state->have_rears) {
				const double rsw = smoothstep(state->ax.cs*(-2/M_PI_4)-1.0)*rs_scale;
				const double sg = rsw*0.316228 + (1.0-rsw);
				const double s_norm = CALC_NORM_MULT(sg)*M_SQRT2;
				cs_interp_insert(&state->m_interp.g_side_shelf, sg*s_norm);
				cs_interp_insert(&state->m_interp.g_rear_shelf, s_norm);
			}
			if (state->do_phase_flip) {
				const double pf_pos_rs = phase_flip_pos_rs(&state->ax, rs_scale);
				cs_interp_insert(&state->pf_ap_c0[0], phase_flip_ap1_c0(&state->pf_params, 1.0-pf_pos_rs));
				cs_interp_insert(&state->pf_ap_c0[1], phase_flip_ap1_c0(&state->pf_params, pf_pos_rs));
			}
		}

		const sample_t s0_d = state->bufs[0][state->p];
		const sample_t s1_d = state->bufs[1][state->p];
		sample_t out_l = s0_d*cs_interp(&state->m_interp.ll, state->s) + s1_d*cs_interp(&state->m_interp.lr, state->s);
		sample_t out_r = s0_d*cs_interp(&state->m_interp.rl, state->s) + s1_d*cs_interp(&state->m_interp.rr, state->s);
		sample_t out_ls = s0_d*cs_interp(&state->m_interp.lsl, state->s) + s1_d*cs_interp(&state->m_interp.lsr, state->s) + 1e-15;
		sample_t out_rs = s0_d*cs_interp(&state->m_interp.rsl, state->s) + s1_d*cs_interp(&state->m_interp.rsr, state->s) + 1e-15;

		if (state->shelf_mult != 1.0) {
			const sample_t g_surr_shelf = cs_interp(&state->m_interp.g_surr_shelf, state->s);
			const sample_t g_front_shelf = cs_interp(&state->m_interp.g_front_shelf, state->s);
			out_l = dyn_shelf_run(&state->front_shelf[0], out_l, 1.0/g_front_shelf)*g_front_shelf;
			out_r = dyn_shelf_run(&state->front_shelf[1], out_r, 1.0/g_front_shelf)*g_front_shelf;
			out_ls = dyn_shelf_run(&state->surr_shelf[0], out_ls, 1.0/g_surr_shelf)*g_surr_shelf;
			out_rs = dyn_shelf_run(&state->surr_shelf[1], out_rs, 1.0/g_surr_shelf)*g_surr_shelf;
		}
		if (state->lowpass_mult != 1.0) {
			const sample_t g_surr_lp = cs_interp(&state->m_interp.g_surr_lp, state->s);
			const sample_t g_front_lp = cs_interp(&state->m_interp.g_front_lp, state->s);
			out_l = dyn_shelf_run(&state->front_lp[0], out_l, g_front_lp);
			out_r = dyn_shelf_run(&state->front_lp[1], out_r, g_front_lp);
			out_ls = dyn_shelf_run(&state->surr_lp[0], out_ls, g_surr_lp);
			out_rs = dyn_shelf_run(&state->surr_lp[1], out_rs, g_surr_lp);
		}
		sample_t out_ls_pf = out_ls, out_rs_pf = out_rs;
		if (state->do_phase_flip) {
			state->pf_ap[0].c0 = cs_interp(&state->pf_ap_c0[0], state->s);
			state->pf_ap[1].c0 = cs_interp(&state->pf_ap_c0[1], state->s);
			out_ls_pf = ap1_run(&state->pf_ap[0], out_ls_pf);
			out_rs_pf = ap1_run(&state->pf_ap[1], out_rs_pf);
		}

	#if DEBUG_POWER_ERROR
	#ifdef DSP_STATUSLINES
		if (state->status_type || state->pwr_err_file) {
	#else
		if (state->pwr_err_file) {
	#endif
			const sample_t pe_l_in = biquad(&state->pwr_err_bp.hp[0], biquad(&state->pwr_err_bp.lp[0], s0_d));
			const sample_t pe_r_in = biquad(&state->pwr_err_bp.hp[1], biquad(&state->pwr_err_bp.lp[1], s1_d));
			const sample_t pe_l_out = biquad(&state->pwr_err_bp.hp[2], biquad(&state->pwr_err_bp.lp[2], out_l));
			const sample_t pe_r_out = biquad(&state->pwr_err_bp.hp[3], biquad(&state->pwr_err_bp.lp[3], out_r));
			const sample_t pe_ls_out = biquad(&state->pwr_err_bp.hp[4], biquad(&state->pwr_err_bp.lp[4], out_ls));
			const sample_t pe_rs_out = biquad(&state->pwr_err_bp.hp[5], biquad(&state->pwr_err_bp.lp[5], out_rs));
			const double pe_in = ewma_run(&state->pwr_err[0], pe_l_in*pe_l_in + pe_r_in*pe_r_in);
			const double pe_out = ewma_run(&state->pwr_err[1], pe_l_out*pe_l_out + pe_r_out*pe_r_out + pe_ls_out*pe_ls_out + pe_rs_out*pe_rs_out);
			const double pe_ratio = MAXIMUM(pe_out, DBL_MIN)/MAXIMUM(pe_in, DBL_MIN);
			const double pe_ratio_sm = smf_run(&state->pwr_err_sm, MINIMUM(pe_ratio, 10.0));
			if (state->s == 0 && state->pwr_err_file)
				fprintf(state->pwr_err_file, "%.15e\n", pe_ratio_sm);
		}
	#endif

		sample_t *ibuf_p = &ibuf[i*e->istream.channels], *obuf_p = &obuf[i*e->ostream.channels];
		for (int k = 0; k < e->istream.channels; ++k) {
			if (k == state->c0) obuf_p[k] = out_l;
			else if (k == state->c1) obuf_p[k] = out_r;
			else obuf_p[k] = ibuf_p[k];
		}
		obuf_p += e->istream.channels;
		out_ls -= 1e-15;
		out_rs -= 1e-15;
		sample_t out_lr = out_ls, out_rr = out_rs, out_lr_pf = 0.0, out_rr_pf = 0.0;
		if (state->have_rears) {
			const sample_t m_gss = cs_interp(&state->m_interp.g_side_shelf, state->s);
			const sample_t m_grs = cs_interp(&state->m_interp.g_rear_shelf, state->s);
			out_lr_pf = (dyn_shelf_run(&state->sr_shelf[2], out_ls_pf, m_grs)-1e-15)*M_SQRT1_2;
			out_rr_pf = (dyn_shelf_run(&state->sr_shelf[3], out_rs_pf, m_grs)-1e-15)*M_SQRT1_2;
			out_ls_pf = (dyn_shelf_run(&state->sr_shelf[0], out_ls_pf, m_gss)-1e-15)*M_SQRT1_2;
			out_rs_pf = (dyn_shelf_run(&state->sr_shelf[1], out_rs_pf, m_gss)-1e-15)*M_SQRT1_2;
		}
		else {
			out_ls_pf -= 1e-15;
			out_rs_pf -= 1e-15;
		}
		if (state->do_direct_path) {
			const sample_t m_amb = cs_interp(&state->m_interp.amb, state->s);
			const sample_t m_sdir = cs_interp(&state->m_interp.sdir, state->s);
			obuf_p[0] = out_ls_pf*m_amb;
			obuf_p[1] = out_rs_pf*m_amb;
			if (state->have_rears) {
				const sample_t m_rdir = cs_interp(&state->m_interp.rdir, state->s);
				obuf_p[2] = out_lr_pf*m_amb;
				obuf_p[3] = out_rr_pf*m_amb;
				obuf_p[4] = out_ls*m_sdir;
				obuf_p[5] = -out_rs*m_sdir;
				obuf_p[6] = out_lr*m_rdir;
				obuf_p[7] = -out_rr*m_rdir;
			}
			else {
				obuf_p[2] = out_ls*m_sdir;
				obuf_p[3] = -out_rs*m_sdir;
			}
		}
		else {
			obuf_p[0] = out_ls_pf;
			obuf_p[1] = out_rs_pf;
			if (state->have_rears) {
				obuf_p[2] = out_lr_pf;
				obuf_p[3] = out_rr_pf;
			}
		}

		state->bufs[0][state->p] = s0;
		state->bufs[1][state->p] = s1;

		state->p = CBUF_NEXT(state->p, state->len);
	}
#ifdef DSP_STATUSLINES
	if (state->status_type) {
		dsp_statuslines_acquire();
		if (!state->statusline_registered) {
			dsp_statusline_register(&state->statusline);
			state->statusline_registered = 1;
		}
		if (state->status_type == STATUS_TYPE_TEXT) {
			snprintf(state->statusline.s, LENGTH(state->statusline.s),
				"%s%s: lr: %+06.2f (%+06.2f); cs: %+06.2f (%+06.2f); "
				"adj: %05.3f; pwrcmp: %05.3f %05.3f; ord: %zd; diff: %zd; early: %zd; ign: %zd"
			#if DEBUG_POWER_ERROR
				"; pwr_err: %+05.2fdB"
			#endif
				, e->name, (state->disable) ? " [off]" : "",
				TO_DEGREES(state->ax.lr), TO_DEGREES(state->ax_ev.lr), TO_DEGREES(state->ax.cs), TO_DEGREES(state->ax_ev.cs),
				state->ev.adj, state->contour_pwrcmp[0]*ewma_get_last(&state->ev.pwrcmp_factor), state->contour_pwrcmp[1]*ewma_get_last(&state->ev.pwrcmp_factor),
				state->ev.ord_count, state->ev.diff_count, state->ev.early_count, state->ev.ignore_count
			#if DEBUG_POWER_ERROR
				, 10.0*log10(smf_get_last(&state->pwr_err_sm))
			#endif
			);
		}
		else {
			draw_steering_bar(state->ax.lr, !!state->ev.t_hold, &state->lr_bar);
			draw_steering_bar(state->ax.cs, !!state->ev.t_hold, &state->cs_bar);
			snprintf(state->statusline.s, LENGTH(state->statusline.s),
				"%s%s: L[%s]R; C[%s]S; ord: %zd; diff: %zd; ign: %zd"
			#if DEBUG_POWER_ERROR
				"; pwr_err: %+05.2fdB"
			#endif
				, e->name, (state->disable) ? " [off]" : "",
				state->lr_bar.s, state->cs_bar.s, state->ev.ord_count, state->ev.diff_count, state->ev.ignore_count
			#if DEBUG_POWER_ERROR
				, 10.0*log10(smf_get_last(&state->pwr_err_sm))
			#endif
			);
		}
		dsp_statuslines_release();
	}
#endif

	return obuf;
}

static void matrix4_effect_reset(struct effect *e)
{
	struct matrix4_state *state = (struct matrix4_state *) e->data;
	state->p = 0;
	memset(state->bufs[0], 0, state->len * sizeof(sample_t));
	memset(state->bufs[1], 0, state->len * sizeof(sample_t));
}

static void matrix4_effect_signal(struct effect *e)
{
	struct matrix4_state *state = (struct matrix4_state *) e->data;
	state->disable = !state->disable;
	state->fade_p = state->fade_frames - state->fade_p;
	if (!state->status_type)
		LOG_FMT(LL_NORMAL, "%s: %s", e->name, (state->disable) ? "disabled" : "enabled");
}

static void matrix4_effect_drain_samples(struct effect *e, ssize_t *drain_samples)
{
	struct matrix4_state *state = (struct matrix4_state *) e->data;
	drain_samples[state->c0] += state->len; drain_samples[state->c1] += state->len;
	for (int i = e->istream.channels; i < e->ostream.channels; ++i) drain_samples[i] += state->len;
}

static void matrix4_effect_destroy(struct effect *e)
{
	struct matrix4_state *state = (struct matrix4_state *) e->data;
	free(state->bufs[0]);
	free(state->bufs[1]);
	event_state_cleanup(&state->ev);
#if DEBUG_POWER_ERROR
	if (state->pwr_err_file)
		fclose(state->pwr_err_file);
#endif
#ifdef DSP_STATUSLINES
	if (state->statusline_registered) {
		dsp_statuslines_acquire();
		dsp_statusline_unregister(&state->statusline);
		dsp_statuslines_release();
	}
#endif
	free(state);
}

static void matrix4_effect_channel_offsets(struct effect *e, ssize_t *latency, ssize_t *req_delay)
{
	struct matrix4_state *state = (struct matrix4_state *) e->data;
	latency[state->c0] += state->len; latency[state->c1] += state->len;
	for (int i = e->istream.channels; i < e->ostream.channels; ++i) latency[i] += state->len;
}

static const char * matrix4_effect_channel_label(struct effect *e, int ch, int out)
{
	struct matrix4_state *state = (struct matrix4_state *) e->data;
	return matrix4_common_channel_label(e, state->layout_id, state->c0, state->c1, ch, out);
}

struct effect * matrix4_effect_init(const struct effect_info *ei, const struct stream_info *istream, const char *channel_selector, const char *dir, int argc, const char *const *argv)
{
	struct effect *e = NULL;
	struct matrix4_state *state = NULL;
	struct matrix4_config config = {0};

	if (matrix4_config_init(ei, istream, channel_selector, dir, argc, argv, 0, &config))
		goto fail;  /* may need to close config.pwr_err_file */

	e = calloc(1, sizeof(struct effect));
	if (check_alloc(ei->name, e)) goto fail;
	e->name = ei->name;
	e->istream.fs = e->ostream.fs = istream->fs;
	e->istream.channels = istream->channels;
	e->ostream.channels = istream->channels - 2 + config.channel_layout->nf
		+ config.channel_layout->ns*((config.dp_mode)?2:1);
	if (effect_set_channel_selector(e, channel_selector)) goto fail;
	e->run = matrix4_effect_run;
	e->reset = matrix4_effect_reset;
	e->drain_samples = matrix4_effect_drain_samples;
	e->channel_offsets = matrix4_effect_channel_offsets;
	e->channel_label = matrix4_effect_channel_label;

	state = calloc(1, sizeof(struct matrix4_state));
	if (check_alloc(ei->name, state)) goto fail;
	e->data = state;
	e->destroy = matrix4_effect_destroy;

	state->c0 = config.c0;
	state->c1 = config.c1;
	state->status_type = config.status_type;
	state->layout_id = config.channel_layout->id;
	state->do_phase_flip = !!config.do_phase_flip;
	state->do_direct_path = !!config.dp_mode;
	state->do_dpwr_decouple = !!config.do_dpwr_decouple;
	state->have_rears = (config.channel_layout->ns >= 4);
	state->matrix_rs = config.matrix_rs;
	state->matrix_adj[0] = config.matrix_adj[0];
	state->matrix_adj[1] = config.matrix_adj[1];
	e->signal = (config.enable_signal) ? matrix4_effect_signal : NULL;
#if DEBUG_POWER_ERROR
	state->pwr_err_file = config.pwr_err_file;
#endif

	for (int i = 0; i < 2; ++i) {
		biquad_init_using_type(&state->in_hp[i], BIQUAD_HIGHPASS, istream->fs,  500.0, 0.5, 0, 0, BIQUAD_WIDTH_Q);
		biquad_init_using_type(&state->in_lp[i], BIQUAD_LOWPASS,  istream->fs, 5000.0, 0.5, 0, 0, BIQUAD_WIDTH_Q);
		dyn_shelf_init(&state->surr_shelf[i],  istream->fs, config.shelf_f0);
		dyn_shelf_init(&state->surr_lp[i],     istream->fs, config.lowpass_f0);
		dyn_shelf_init(&state->front_shelf[i], istream->fs, config.shelf_f0);
		dyn_shelf_init(&state->front_lp[i],    istream->fs, config.lowpass_f0);
		cs_interp_set(&state->m_interp.g_surr_shelf, 1.0);  /* FIXME */
		cs_interp_set(&state->m_interp.g_surr_lp, 1.0);
		cs_interp_set(&state->m_interp.g_front_shelf, 1.0);
		cs_interp_set(&state->m_interp.g_front_lp, 1.0);
	}
	for (int i = 0; i < 4; ++i) dyn_shelf_init(&state->sr_shelf[i], istream->fs, config.shelf_f0);
	smf_asym_init(&state->bg_cs, DOWNSAMPLED_FS(istream->fs), SMF_RISE_TIME(ACCOM_TIME*2.0), 0.01, 1e-6);
	smf_set(&state->bg_cs, 1.0);
	ap1_reset(&state->pf_ap[0]);
	ap1_reset(&state->pf_ap[1]);
	cs_interp_set(&state->m_interp.amb, 1.0);
	cs_interp_set(&state->m_interp.sdir, 0.0);
	cs_interp_set(&state->m_interp.rdir, 0.0);
	direct_path_state_init(&state->dp, DOWNSAMPLED_FS(istream->fs), config.dp_mode);
	smooth_state_init(&state->sm, istream->fs);
	if (event_state_init(&state->ev, istream, 1.0, BASE_ORD_NOTCH_SCALE, config.contour_pwrcmp[2])) goto fail;
	phase_flip_init_params(&state->pf_params, istream->fs);
	const double pf_pos_rs = phase_flip_pos_rs(&state->ax, ewma_get_last(&state->ev.rs_scale));
	cs_interp_set(&state->pf_ap_c0[0], phase_flip_ap1_c0(&state->pf_params, 1.0-pf_pos_rs));
	cs_interp_set(&state->pf_ap_c0[1], phase_flip_ap1_c0(&state->pf_params, pf_pos_rs));
#if DEBUG_POWER_ERROR
	for (int i = 0; i < 6; ++i) {
		biquad_init_using_type(&state->pwr_err_bp.lp[i], BIQUAD_LOWPASS, istream->fs, 14000.0, 0.5, 0, 0, BIQUAD_WIDTH_Q);
		biquad_init_using_type(&state->pwr_err_bp.hp[i], BIQUAD_HIGHPASS, istream->fs, 180.0, 0.4, 0, 0, BIQUAD_WIDTH_Q);
	}
	ewma_init(&state->pwr_err[0], istream->fs, EWMA_RISE_TIME(ENV_SMOOTH_TIME));
	ewma_init(&state->pwr_err[1], istream->fs, EWMA_RISE_TIME(ENV_SMOOTH_TIME));
	smf_init(&state->pwr_err_sm, istream->fs, SMF_RISE_TIME(300.0), 0.1);
#endif

	state->len = config.lookahead_frames;
#if DOWNSAMPLE_FACTOR > 1
	state->len += CS_INTERP_DELAY_FRAMES;
#endif
	state->bufs[0] = calloc(state->len, sizeof(sample_t));
	if (check_alloc(ei->name, state->bufs[0])) goto fail;
	state->bufs[1] = calloc(state->len, sizeof(sample_t));
	if (check_alloc(ei->name, state->bufs[1])) goto fail;
	state->surr_mult[0] = config.surr_mult[0]*config.shelf_mult;
	state->surr_mult[1] = config.surr_mult[1];
	state->shelf_mult = 1.0/config.shelf_mult;
	state->contour_pwrcmp[0] = config.contour_pwrcmp[0];
	state->contour_pwrcmp[1] = config.contour_pwrcmp[1];
	if (config.lowpass_f0 > 0.0) {
		const double lp_f = (istream->fs+config.lowpass_f0)/2.0;
		state->lowpass_mult = pow(1.0/(1.0+(lp_f*lp_f/(config.lowpass_f0*config.lowpass_f0))), config.lowpass_order/2.0);
	}
	else state->lowpass_mult = 1.0;
	state->fade_frames = TIME_TO_FRAMES(FADE_TIME, DOWNSAMPLED_FS(istream->fs));
	event_config_init(&state->evc, istream, config.rear_ev_mask, UNALIGNED_EVENT_ACTION_NONE);

	return e;

	fail:
#if DEBUG_POWER_ERROR
	if (!state && config.pwr_err_file)
		fclose(state->pwr_err_file);
#endif
	destroy_effect(e);
	return NULL;
}
