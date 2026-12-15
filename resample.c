/*
 * This file is part of dsp.
 *
 * Copyright (c) 2014-2026 Michael Barbour <barbour.michael.0@gmail.com>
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
#include <math.h>
#include <complex.h>
#include <fftw3.h>
#include "resample.h"
#include "window.h"
#include "util.h"

/* Tunables */
#define DEFAULT_BANDWIDTH 0.939
#define DEFAULT_ALIAS     0.0

#define window(x) window_albrecht9c3(x)
#define M_FACT 17.7822
#define STOP_FREQ 4.3  /* above fc in units of transition band width */

struct resample_state {
	struct {
		int n, d;
	} ratio;
	int sinc_fr_len, tmp_fr_len, in_len, out_len;
	int in_buf_pos, out_buf_pos, drain_pos, drain_frames, out_delay;
	fftw_complex *sinc_fr;
	fftw_complex *tmp_fr, *tmp_fr_2;
	sample_t **input, **output, **overlap;
	fftw_plan *r2c_plan, *c2r_plan;
	int has_output, is_draining;
};

static sample_t * resample_effect_run(struct effect *e, ssize_t *frames, sample_t *ibuf, sample_t *obuf)
{
	struct resample_state *state = (struct resample_state *) e->data;
	ssize_t iframes = 0, oframes = 0;
	const ssize_t max_oframes = ratio_mult_ceil(*frames, state->ratio.n, state->ratio.d);

	while (iframes < *frames) {
		while (state->in_buf_pos < state->in_len && iframes < *frames) {
			for (int i = 0; i < e->ostream.channels; ++i)
				state->input[i][state->in_buf_pos] = ibuf[iframes * e->ostream.channels + i];
			++iframes;
			++state->in_buf_pos;
		}

		while (state->out_buf_pos < state->out_len && oframes < max_oframes && state->has_output) {
			for (int i = 0; i < e->ostream.channels; ++i)
				obuf[oframes * e->ostream.channels + i] = state->output[i][state->out_buf_pos];
			++oframes;
			++state->out_buf_pos;
		}

		if (state->in_buf_pos == state->in_len && (!state->has_output || state->out_buf_pos == state->out_len)) {
			for (int i = 0; i < e->ostream.channels; ++i) {
				/* FFT(state->input[i]) -> state->tmp_fr */
				fftw_execute(state->r2c_plan[i]);
				memset(state->tmp_fr_2, 0, state->tmp_fr_len * sizeof(fftw_complex));
				/* convolve input with sinc filter */
				state->tmp_fr_2[0] = state->tmp_fr[0] * state->sinc_fr[0];
				for (int k = 1, j = 1, l = 1, d1 = 1, d2 = 1;; ++k) {
					fftw_complex s = (d1 == 1) ? state->tmp_fr[j] : conj(state->tmp_fr[j]);
					state->tmp_fr_2[l] += (d2 == 1) ? s * state->sinc_fr[k] : conj(s * state->sinc_fr[k]);
					if (k + 1 == state->sinc_fr_len) break;
					if (l == state->out_len)
						state->tmp_fr_2[l] += s * state->sinc_fr[k];
					else if (l == 0)
						state->tmp_fr_2[l] += conj(s * state->sinc_fr[k]);
					j += d1;
					l += d2;
					if (j == 0) d1 = 1;
					else if (j == state->in_len) d1 = -1;
					if (l == 0) d2 = 1;
					else if (l == state->out_len) d2 = -1;
				}
				/* IFFT(state->tmp_fr_2) -> state->output[i] */
				fftw_execute(state->c2r_plan[i]);
				/* normalize */
				for (int k = 0; k < state->out_len * 2; ++k)
					state->output[i][k] /= state->in_len * 2;
				/* handle overlap */
				for (int k = 0; k < state->out_len; ++k) {
					state->output[i][k] += state->overlap[i][k];
					state->overlap[i][k] = state->output[i][k + state->out_len];
				}
			}
			state->in_buf_pos = state->out_buf_pos = 0;
			if (state->has_output == 0) {
				state->out_buf_pos = state->out_delay;
				state->has_output = 1;
			}
		}
	}
	*frames = oframes;
	return obuf;
}

static void resample_effect_reset(struct effect *e)
{
	struct resample_state *state = (struct resample_state *) e->data;
	state->in_buf_pos = state->out_buf_pos = 0;
	state->has_output = 0;
	for (int i = 0; i < e->ostream.channels; ++i)
		memset(state->overlap[i], 0, state->out_len * sizeof(sample_t));
}

static sample_t * resample_effect_drain2(struct effect *e, ssize_t *frames, sample_t *buf1, sample_t *buf2)
{
	struct resample_state *state = (struct resample_state *) e->data;
	sample_t *rbuf = buf1;
	if (!state->has_output && state->in_buf_pos == 0)
		*frames = -1;
	else {
		if (!state->is_draining) {
			if (state->has_output) {
				state->drain_frames += state->out_delay;  /* filter delay */
				state->drain_frames += state->out_len - state->out_buf_pos;  /* pending output frames */
			}
			state->drain_frames += ratio_mult_ceil(state->in_buf_pos, state->ratio.n, state->ratio.d);  /* pending input frames */
			state->is_draining = 1;
		}
		if (state->drain_pos < state->drain_frames) {
			memset(buf1, 0, *frames * e->ostream.channels * sizeof(sample_t));
			rbuf = resample_effect_run(e, frames, buf1, buf2);
			state->drain_pos += *frames;
			*frames -= (state->drain_pos > state->drain_frames) ? state->drain_pos - state->drain_frames : 0;
		}
		else
			*frames = -1;
	}
	return rbuf;
}

static void resample_effect_destroy(struct effect *e)
{
	struct resample_state *state = (struct resample_state *) e->data;
	fftw_free(state->sinc_fr);
	fftw_free(state->tmp_fr);
	fftw_free(state->tmp_fr_2);
	for (int i = 0; i < e->ostream.channels; ++i) {
		if (state->input) fftw_free(state->input[i]);
		if (state->output) fftw_free(state->output[i]);
		if (state->overlap) fftw_free(state->overlap[i]);
		if (state->r2c_plan && state->r2c_plan[i])
			fftw_destroy_plan(state->r2c_plan[i]);
		if (state->c2r_plan && state->c2r_plan[i])
			fftw_destroy_plan(state->c2r_plan[i]);
	}
	free(state->input);
	free(state->output);
	free(state->overlap);
	free(state->r2c_plan);
	free(state->c2r_plan);
	free(state);
}

struct effect * resample_effect_init(const struct effect_info *ei, const struct stream_info *istream, const char *channel_selector, const char *dir, int argc, const char *const *argv)
{
	double bw = DEFAULT_BANDWIDTH, alias = DEFAULT_ALIAS;
	struct dsp_getopt_state g = DSP_GETOPT_STATE_INITIALIZER;
	const char *rate_arg = NULL, *bw_arg = NULL;
	sample_t *sinc = NULL;
	int opt, rate;
	char *endptr;

	while ((opt = dsp_getopt(&g, argc-1, argv, "b:a::")) != -1) {
		switch (opt) {
		case 'b':
			bw = strtod(g.arg, &endptr);
			CHECK_ENDPTR(g.arg, endptr, "bandwidth", return NULL);
			CHECK_RANGE(bw >= 0.0 && bw <= 0.999, "bandwidth", return NULL);
			break;
		case 'a':
			if (g.arg) {
				alias = strtod(g.arg, &endptr);
				CHECK_ENDPTR(g.arg, endptr, "alias", return NULL);
				CHECK_RANGE(alias >= 0.0 && alias <= 1.0, "alias", return NULL);
			}
			else alias = 1.0;
			break;
		default:
			dsp_getopt_print_error(&g, opt, argv[0]);
			goto print_usage;
		}
	}
	if (g.ind < argc-2) {
		print_usage:
		print_effect_usage(ei);
		return NULL;
	}
	if (g.ind == argc-2) {
		bw_arg = argv[g.ind];
		rate_arg = argv[g.ind+1];
	}
	else rate_arg = argv[g.ind];
	if (bw_arg) {
		LOG_FMT(LL_ERROR, "%s: warning: bandwidth arg deprecated; please use '-b' option instead", argv[0]);
		bw = strtod(bw_arg, &endptr);
		CHECK_ENDPTR(bw_arg, endptr, "bandwidth", return NULL);
		CHECK_RANGE(bw >= 0.0 && bw <= 0.999, "bandwidth", return NULL);
	}
	if (rate_arg[0] == 'x') {
		rate = istream->fs * strtol(rate_arg+1, &endptr, 10);
		CHECK_ENDPTR(rate_arg, endptr, "fs multiplier", return NULL);
	}
	else if (rate_arg[0] == '/') {
		const int rate_div = strtol(rate_arg+1, &endptr, 10);
		CHECK_ENDPTR(rate_arg, endptr, "fs divisor", return NULL);
		if (istream->fs % rate_div != 0) {
			LOG_FMT(LL_ERROR, "%s: error: %d is not a factor of %d", argv[0], rate_div, istream->fs);
			return NULL;
		}
		rate = istream->fs / rate_div;
	}
	else {
		rate = lround(parse_freq(rate_arg, &endptr));
		CHECK_ENDPTR(rate_arg, endptr, "fs", return NULL);
	}
	CHECK_RANGE(rate > 0, "rate", return NULL);

	struct effect *e = calloc(1, sizeof(struct effect));
	if (check_alloc(ei->name, e)) return NULL;
	if (rate == istream->fs) {
		LOG_FMT(LL_VERBOSE, "%s: info: sample rates match; no proccessing will be done", argv[0]);
		return e;  /* Note: the effect will not be used because run() is unset */
	}
	e->name = ei->name;
	e->istream.fs = istream->fs;
	e->ostream.fs = rate;
	e->istream.channels = e->ostream.channels = istream->channels;
	e->flags |= EFFECT_FLAG_CH_DEPS_IDENTITY;
	e->run = resample_effect_run;
	e->reset = resample_effect_reset;
	e->drain2 = resample_effect_drain2;

	struct resample_state *state = calloc(1, sizeof(struct resample_state));
	if (check_alloc(ei->name, state)) goto fail;
	e->data = state;
	e->destroy = resample_effect_destroy;

	const int max_rate = MAXIMUM(rate, istream->fs);
	const int min_rate = MINIMUM(rate, istream->fs);
	const int gcd = find_gcd(rate, istream->fs);
	state->ratio.n = rate / gcd;
	state->ratio.d = istream->fs / gcd;
	const int max_factor = MAXIMUM(state->ratio.n, state->ratio.d);

	/* derived filter specs */
	const double width = 0.5*min_rate*(1.0-bw)*(1.0+alias);
	const double fc = 0.5*(min_rate-width*(1.0-alias));

	/* array lengths */
	int len_mult = ceil((max_rate*M_FACT/width+1.0)/max_factor);
	if (len_mult > 16) {  /* 17 is the first slow size */
		const int fast_len_mult = next_fast_fftw_len(len_mult);
		if (fast_len_mult != len_mult
				&& (state->ratio.n <= 16 || state->ratio.d <= 16
					|| next_fast_fftw_len(state->ratio.n) == state->ratio.n
					|| next_fast_fftw_len(state->ratio.d) == state->ratio.d))
			len_mult = fast_len_mult;
	}
	state->in_len = state->ratio.d * len_mult;
	state->out_len = state->ratio.n * len_mult;
	state->tmp_fr_len = max_factor * len_mult + 1;
	const int sinc_len = lrint(2.0*max_factor*len_mult*(fc+width*STOP_FREQ)/max_rate);
	state->sinc_fr_len = sinc_len + 1;
	state->out_delay = lrint(0.5*rate*M_FACT/width);

	/* filter parameters */
	const double sinc_rate = (double) max_rate*sinc_len / (max_factor*len_mult);
	const double norm_fc = 2.0*fc/sinc_rate;
	const double m = sinc_rate*M_FACT/width;
	if (state->out_delay*sinc_rate/rate - 0.5*m < -1.0) ++state->out_delay;
	const double offset = state->out_delay*sinc_rate/rate - 0.5*m;
	if (offset < -1.0 || m+offset > sinc_len)  /* should never happen */
		LOG_FMT(LL_ERROR, "%s: BUG: offset out of range: %g", argv[0], offset);

	/* allocate arrays, construct fftw plans */
	state->input = calloc(e->ostream.channels, sizeof(sample_t *));
	state->output = calloc(e->ostream.channels, sizeof(sample_t *));
	state->overlap = calloc(e->ostream.channels, sizeof(sample_t *));
	state->r2c_plan = calloc(e->ostream.channels, sizeof(fftw_plan));
	state->c2r_plan = calloc(e->ostream.channels, sizeof(fftw_plan));
	state->tmp_fr = fftw_malloc(state->tmp_fr_len * sizeof(fftw_complex));
	state->tmp_fr_2 = fftw_malloc(state->tmp_fr_len * sizeof(fftw_complex));
	sinc = fftw_malloc(sinc_len * 2 * sizeof(sample_t));
	state->sinc_fr = fftw_malloc(state->sinc_fr_len * sizeof(fftw_complex));
	if (!state->input || !state->output || !state->overlap || !state->r2c_plan || !state->c2r_plan
			|| !state->tmp_fr || !state->tmp_fr_2 || !sinc || !state->sinc_fr) {
		dsp_perror(DSP_ENOMEM, ei->name, NULL);
		goto fail;
	}

	dsp_fftw_acquire();
	const int planner_flags = (dsp_fftw_load_wisdom()) ? FFTW_MEASURE : FFTW_ESTIMATE;
	fftw_plan sinc_plan = fftw_plan_dft_r2c_1d(sinc_len * 2, sinc, state->sinc_fr, FFTW_ESTIMATE);
	dsp_fftw_release();
	if (check_alloc(ei->name, sinc_plan)) goto fail;
	for (int i = 0; i < e->ostream.channels; ++i) {
		state->input[i] = fftw_malloc(state->in_len * 2 * sizeof(sample_t));
		state->output[i] = fftw_malloc(state->out_len * 2 * sizeof(sample_t));
		state->overlap[i] = fftw_malloc(state->out_len * sizeof(sample_t));
		dsp_fftw_acquire();
		state->r2c_plan[i] = fftw_plan_dft_r2c_1d(state->in_len * 2, state->input[i], state->tmp_fr, planner_flags);
		state->c2r_plan[i] = fftw_plan_dft_c2r_1d(state->out_len * 2, state->tmp_fr_2, state->output[i], planner_flags);
		dsp_fftw_release();
		if (!state->input[i] || !state->output[i] || !state->overlap[i] || !state->r2c_plan[i] || !state->c2r_plan[i]) {
			fftw_destroy_plan(sinc_plan);
			dsp_perror(DSP_ENOMEM, ei->name, NULL);
			goto fail;
		}
		memset(state->input[i], 0, state->in_len * 2 * sizeof(sample_t));
		memset(state->output[i], 0, state->out_len * 2 * sizeof(sample_t));
		memset(state->overlap[i], 0, state->out_len * sizeof(sample_t));
	}
	memset(sinc, 0, sinc_len * 2 * sizeof(sample_t));
	memset(state->sinc_fr, 0, state->sinc_fr_len * sizeof(fftw_complex));
	memset(state->tmp_fr, 0, state->tmp_fr_len * sizeof(fftw_complex));
	memset(state->tmp_fr_2, 0, state->tmp_fr_len * sizeof(fftw_complex));

	/* generate windowed sinc function */
	for (int i = 0; i < sinc_len; ++i)
		sinc[i] = norm_sinc((i-offset)-0.5*m, norm_fc) * window((i-offset)/m);

	fftw_execute(sinc_plan);
	fftw_destroy_plan(sinc_plan);
	fftw_free(sinc);

	LOG_FMT(LL_VERBOSE, "%s: info: gcd=%d ratio=%d/%d width=%gHz fc=%gHz m=%g filter_len=%d in_len=%d out_len=%d",
		argv[0], gcd, state->ratio.n, state->ratio.d, width, fc, m, sinc_len, state->in_len, state->out_len);

	return e;

	fail:
	fftw_free(sinc);
	destroy_effect(e);
	return NULL;
}
