/*
 * test_pitch_damping.c - the pitch output with gyro-rate damping
 * (pitch_damped_output() in darkstd/Core/utils/Src/pitch_logic.c), used by
 * calculate_direct_pitch() in gimbal_control_task.c (PITCH_SINGLE_PID_LOOP):
 *     u = pid_out + gravity_ff - pitch_gyro_kd * gyro_raw_pitch, +/-20000
 */

#include <math.h>
#include <stdint.h>

#include "test.h"
#include "pitch_logic.h"

#define LIMIT	20000.0f	// the clamp in calculate_direct_pitch()

/* calculate_direct_pitch() before this change (main at 8f2892c) */
static float today(float pid_out, float ff) {
	float u = pid_out + ff;
	if (u < -20000.0f) u = -20000.0f;
	if (u >  20000.0f) u =  20000.0f;
	return u;
}

static void test_kg_zero_is_today(void) {
	static const float pid[] = { 0.0f, 1234.5f, -987.25f, 19999.0f, -25000.0f, 30000.0f, 1e-7f };
	static const float ff[] = { 0.0f, 3000.0f, 2121.32f, -500.0f };
	static const float gyro[] = { 0.0f, 0.37f, -5.0f, 34.9f };

	for (unsigned i = 0; i < sizeof pid / sizeof pid[0]; i++) {
		for (unsigned j = 0; j < sizeof ff / sizeof ff[0]; j++) {
			for (unsigned k = 0; k < sizeof gyro / sizeof gyro[0]; k++) {
				CHECK(pitch_damped_output(pid[i], ff[j], gyro[k], 0.0f, LIMIT)
						== today(pid[i], ff[j]));
			}
		}
	}
	/* a bad gyro reading changes nothing while kg is 0 */
	CHECK(pitch_damped_output(1000.0f, 3000.0f, INFINITY, 0.0f, LIMIT) == 4000.0f);
	CHECK(pitch_damped_output(1000.0f, 3000.0f, NAN, 0.0f, LIMIT) == 4000.0f);
}

static void test_sign_opposes_motion(void) {
	/* barrel rising (gyro_raw_pitch > 0, same sign as d pit/dt): less lift */
	CHECK_NEAR(pitch_damped_output(1000.0f, 3000.0f, 2.0f, 500.0f, LIMIT), 3000.0f, 1e-3);
	/* barrel falling: more lift */
	CHECK_NEAR(pitch_damped_output(1000.0f, 3000.0f, -2.0f, 500.0f, LIMIT), 5000.0f, 1e-3);
	/* at rest: no change */
	CHECK(pitch_damped_output(1000.0f, 3000.0f, 0.0f, 500.0f, LIMIT) == 4000.0f);
	/* proportional to the rate */
	CHECK_NEAR(pitch_damped_output(0.0f, 0.0f, 1.0f, 800.0f, LIMIT), -800.0f, 1e-3);
	CHECK_NEAR(pitch_damped_output(0.0f, 0.0f, 3.0f, 800.0f, LIMIT), -2400.0f, 1e-3);
}

static void test_clamp(void) {
	/* the damping term is inside the clamp, like the rest of the output */
	CHECK(pitch_damped_output(19000.0f, 3000.0f, 0.0f, 500.0f, LIMIT) == LIMIT);
	CHECK(pitch_damped_output(19000.0f, 3000.0f, -10.0f, 500.0f, LIMIT) == LIMIT);
	CHECK(pitch_damped_output(-15000.0f, 0.0f, 20.0f, 500.0f, LIMIT) == -LIMIT);
	/* damping can bring a saturated output back inside */
	CHECK_NEAR(pitch_damped_output(19000.0f, 3000.0f, 10.0f, 500.0f, LIMIT), 17000.0f, 1e-3);
	/* exactly at the limit is kept */
	CHECK(pitch_damped_output(17000.0f, 3000.0f, 0.0f, 500.0f, LIMIT) == LIMIT);
	CHECK(pitch_damped_output(-20000.0f, 0.0f, 0.0f, 500.0f, LIMIT) == -LIMIT);
}

int main(void) {
	test_kg_zero_is_today();
	test_sign_opposes_motion();
	test_clamp();
	return TEST_RESULT();
}
