/*
 * gyro_cal.h
 *
 * Gyro bias (offset) calibration at power-on. Pure functions only (no HAL, no
 * FreeRTOS, no globals), same pattern as spin_logic.h, so the host test in
 * tests/test_gyro_cal.c can compile gyro_cal.c with the PC's gcc.
 *
 * Feed it one raw BMI088 gyro sample (x, y, z in LSB) per call. Samples are
 * taken in windows; a window is "still" when, on every axis, max - min is
 * within the span. The first still window gives the offsets (its per-axis
 * means). Stillness is the spread of the readings, not their size, so any
 * bias passes as long as the board is not moving.
 *
 * If no window is still before the timeout, the quietest window is used
 * (DEGRADED), unless one of its means is larger than the offset limit: a
 * board moved through the whole calibration can give means of hundreds of
 * LSB, far worse than no correction, so those are REJECTED (offsets 0).
 * A still window is never rejected, whatever its bias.
 *
 * Streaming: no sample arrays, 68 bytes of state, so it can run on
 * master_task's configMINIMAL_STACK_SIZE stack.
 */

#ifndef UTILS_INC_GYRO_CAL_H_
#define UTILS_INC_GYRO_CAL_H_

#include <stdint.h>

/* Defaults, used by gyro_offset_cali() in bsp_imu.c; the robot config can
 * override them. One sample per ms (configTICK_RATE_HZ = 1000), so the
 * counts below are also about ms.
 * Units: the gyro runs at +/-500 deg/s, so 1 LSB = 500 / 32768 = 0.0153 deg/s
 * = 2.66e-4 rad/s (BMI088_GYRO_500_SEN). 200 LSB is about 3 deg/s of
 * peak-to-peak spread. The span is a first guess: set it from the at-rest
 * spread measured on the bench. */
#ifndef GYRO_CAL_WINDOW
#define GYRO_CAL_WINDOW		500		// samples per window (~0.5 s)
#endif
#ifndef GYRO_CAL_SPAN_LSB
#define GYRO_CAL_SPAN_LSB	200		// max - min allowed on every axis, LSB
#endif
#ifndef GYRO_CAL_TIMEOUT
#define GYRO_CAL_TIMEOUT	3000	// give up after this many samples (~3 s)
#endif
/* Largest |mean| on any axis a DEGRADED result may keep. 100 LSB is about
 * 1.5 deg/s; the bench board's bias was under 10 LSB on every axis (29 Oct),
 * and a board moved at boot gave 9 / -499 / -110. A first guess: check it
 * on the real robot. */
#ifndef GYRO_CAL_MAX_OFFSET_LSB
#define GYRO_CAL_MAX_OFFSET_LSB	100
#endif

/* The values are what g_gyro_cal_status shows (bsp_imu.c), where 255 is
 * GYRO_CAL_NOT_RUN (G_OFFSET_CALI not defined). */
typedef enum {
	GYRO_CAL_RUNNING,	// 0: still collecting
	GYRO_CAL_OK,		// 1: a still window was found; offsets are its means
	GYRO_CAL_DEGRADED,	// 2: timed out; offsets are the quietest window's means
	GYRO_CAL_FAILED,	// 3: timed out before one full window; offsets are 0
	GYRO_CAL_REJECTED	// 4: timed out, a mean over the limit; offsets are 0
} gyro_cal_status_t;

typedef struct {
	uint16_t window;		// samples per window
	int16_t span_lsb;		// largest max - min allowed on every axis
	int16_t max_offset_lsb;	// largest |mean| a DEGRADED result may keep
	uint32_t timeout;		// samples before giving up
	uint32_t elapsed;		// samples fed so far
	uint16_t n;				// samples in the current window
	int32_t sum[3];			// current window, per axis
	int16_t min[3], max[3];	// current window, per axis
	uint8_t have_best;		// at least one full window has been seen
	int32_t best_span;		// worst-axis span of the quietest window so far
	int16_t best_mean[3];	// that window's per-axis means
	int16_t offset[3];		// result, valid once status is not RUNNING
	gyro_cal_status_t status;
} gyro_cal_t;

/* window 0 counts as 1. A timeout shorter than the window always FAILs.
 * The offset limit starts at this header's GYRO_CAL_MAX_OFFSET_LSB (100):
 * gyro_cal.c does not see the robot config, so a caller with an override
 * must pass it to gyro_cal_set_max_offset(). */
void gyro_cal_init(gyro_cal_t *c, uint16_t window, int16_t span_lsb,
		uint32_t timeout_samples);

/* Change the offset limit (after gyro_cal_init, before the first sample). */
void gyro_cal_set_max_offset(gyro_cal_t *c, int16_t max_offset_lsb);

/* Add one sample. Returns RUNNING until done, then the final status; further
 * calls change nothing. */
gyro_cal_status_t gyro_cal_step(gyro_cal_t *c, const int16_t raw[3]);

/* The offsets to subtract from the raw readings (0 while RUNNING). */
void gyro_cal_result(const gyro_cal_t *c, int16_t offset[3]);

#endif /* UTILS_INC_GYRO_CAL_H_ */
