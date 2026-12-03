/*
 * gyro_cal.c
 *
 * Gyro bias calibration from still windows. See gyro_cal.h.
 *
 * Sums are int32_t: |sum| <= window * 32768 <= 65535 * 32768 < 2^31, so no
 * window size the uint16_t field can hold overflows them (and adding half the
 * window for rounding still fits).
 */

#include <stddef.h>
#include "gyro_cal.h"

/* sum / n rounded to the nearest integer, halves away from zero. n > 0. */
static int16_t round_mean(int32_t sum, uint16_t n) {
	int32_t half = (int32_t) (n / 2u);
	if (sum >= 0) {
		return (int16_t) ((sum + half) / (int32_t) n);
	}
	return (int16_t) -((-sum + half) / (int32_t) n);
}

static void window_start(gyro_cal_t *c) {
	c->n = 0;
	for (int i = 0; i < 3; i++) {
		c->sum[i] = 0;
		c->min[i] = INT16_MAX;
		c->max[i] = INT16_MIN;
	}
}

/* Any axis's |mean| over the limit. int32_t, so -32768 has an absolute value. */
static int over_limit(const int16_t mean[3], int16_t limit) {
	for (int i = 0; i < 3; i++) {
		int32_t m = mean[i];
		if ((m < 0 ? -m : m) > (int32_t) limit) {
			return 1;
		}
	}
	return 0;
}

static void finish(gyro_cal_t *c, gyro_cal_status_t status,
		const int16_t offset[3]) {
	for (int i = 0; i < 3; i++) {
		c->offset[i] = offset ? offset[i] : 0;
	}
	c->status = status;
}

void gyro_cal_init(gyro_cal_t *c, uint16_t window, int16_t span_lsb,
		uint32_t timeout_samples) {
	c->window = window ? window : 1;
	c->span_lsb = span_lsb;
	c->max_offset_lsb = GYRO_CAL_MAX_OFFSET_LSB;
	c->timeout = timeout_samples;
	c->elapsed = 0;
	c->have_best = 0;
	c->best_span = 0;
	for (int i = 0; i < 3; i++) {
		c->best_mean[i] = 0;
		c->offset[i] = 0;
	}
	c->status = GYRO_CAL_RUNNING;
	window_start(c);
}

void gyro_cal_set_max_offset(gyro_cal_t *c, int16_t max_offset_lsb) {
	c->max_offset_lsb = max_offset_lsb;
}

gyro_cal_status_t gyro_cal_step(gyro_cal_t *c, const int16_t raw[3]) {
	if (c->status != GYRO_CAL_RUNNING) {
		return c->status;
	}

	for (int i = 0; i < 3; i++) {
		c->sum[i] += raw[i];
		if (raw[i] < c->min[i]) {
			c->min[i] = raw[i];
		}
		if (raw[i] > c->max[i]) {
			c->max[i] = raw[i];
		}
	}
	c->n++;
	c->elapsed++;

	if (c->n >= c->window) {
		/* Window full: still if the spread is small on every axis. Otherwise
		 * keep it only if it is the quietest so far, and start a new one. */
		int32_t span = 0;
		int16_t mean[3];
		for (int i = 0; i < 3; i++) {
			int32_t s = (int32_t) c->max[i] - (int32_t) c->min[i];
			if (s > span) {
				span = s;
			}
			mean[i] = round_mean(c->sum[i], c->n);
		}
		if (span <= c->span_lsb) {
			finish(c, GYRO_CAL_OK, mean);
			return c->status;
		}
		if (!c->have_best || span < c->best_span) {
			c->have_best = 1;
			c->best_span = span;
			for (int i = 0; i < 3; i++) {
				c->best_mean[i] = mean[i];
			}
		}
		window_start(c);
	}

	if (c->elapsed >= c->timeout) {
		/* No still window. The quietest one is kept only if its means look
		 * like a bias: means of hundreds of LSB come from motion, and
		 * subtracting them would be worse than no calibration. */
		if (c->have_best && over_limit(c->best_mean, c->max_offset_lsb)) {
			finish(c, GYRO_CAL_REJECTED, NULL);
		} else if (c->have_best) {
			finish(c, GYRO_CAL_DEGRADED, c->best_mean);
		} else {
			finish(c, GYRO_CAL_FAILED, NULL);
		}
	}
	return c->status;
}

void gyro_cal_result(const gyro_cal_t *c, int16_t offset[3]) {
	for (int i = 0; i < 3; i++) {
		offset[i] = c->status == GYRO_CAL_RUNNING ? 0 : c->offset[i];
	}
}
