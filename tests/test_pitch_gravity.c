/*
 * test_pitch_gravity.c - the two-term pitch gravity feedforward
 * (pitch_gravity_ff() in darkstd/Core/utils/Src/pitch_logic.c), used by
 * calculate_direct_pitch() in gimbal_control_task.c:
 *     gravity_ff = PITCH_GRAVITY_FF_COS * cos(pit) + PITCH_GRAVITY_FF_SIN * sin(pit)
 */

#include <math.h>
#include <stdint.h>

#include "test.h"
#include "pitch_logic.h"

#define K_COS	9850.0f		// PITCH_GRAVITY_FF_COS, fit 14 Nov
#define K_SIN	-8260.0f	// PITCH_GRAVITY_FF_SIN, fit 14 Nov
#define HALF_PI	1.57079632679f

static void test_level_is_cos(void) {
	/* pit 0: sin term vanishes, the result is the cos gain */
	CHECK(pitch_gravity_ff(0.0f, K_COS, K_SIN) == K_COS);
	CHECK(pitch_gravity_ff(0.0f, 3000.0f, 0.0f) == 3000.0f);
	CHECK(pitch_gravity_ff(0.0f, -1234.0f, 5678.0f) == -1234.0f);
}

static void test_vertical_is_sin(void) {
	/* pit pi/2: cos term vanishes (cosf(pi/2) ~ -4e-8 in float) */
	CHECK_NEAR(pitch_gravity_ff(HALF_PI, K_COS, K_SIN), K_SIN, 1e-2);
	CHECK_NEAR(pitch_gravity_ff(-HALF_PI, K_COS, K_SIN), -K_SIN, 1e-2);
	CHECK_NEAR(pitch_gravity_ff(HALF_PI, 0.0f, 500.0f), 500.0f, 1e-3);
}

static void test_zero_gains_are_zero(void) {
	static const float pit[] = { 0.0f, 0.3f, -0.35f, 0.686f, 1.2f, -3.0f };

	for (unsigned i = 0; i < sizeof pit / sizeof pit[0]; i++) {
		CHECK(pitch_gravity_ff(pit[i], 0.0f, 0.0f) == 0.0f);
	}
}

static void test_matches_old_and_bench(void) {
	static const float pit[] = { 0.0f, 0.1f, -0.35f, 0.686f, 0.5f, -0.2f };

	for (unsigned i = 0; i < sizeof pit / sizeof pit[0]; i++) {
		/* k_sin 0 is the old single-term PITCH_GRAVITY_FF * cosf(pit) */
		CHECK_NEAR(pitch_gravity_ff(pit[i], 3000.0f, 0.0f),
				3000.0f * cosf(pit[i]), 1e-3);
		/* the 14 Nov bench edit: 9850 * cos(pit) - 8260 * sin(pit) */
		CHECK_NEAR(pitch_gravity_ff(pit[i], K_COS, K_SIN),
				9850.0f * cosf(pit[i]) - 8260.0f * sinf(pit[i]), 1e-2);
	}
}

static void test_fit_pushes_up_over_travel(void) {
	/* PITCH_MIN_ANG -0.35 .. PITCH_MAX_ANG 0.686: always lifts, hardest low */
	float prev = INFINITY;

	for (int i = 0; i <= 100; i++) {
		float pit = -0.35f + (0.686f + 0.35f) * (float) i / 100.0f;
		float ff = pitch_gravity_ff(pit, K_COS, K_SIN);
		CHECK(ff > 0.0f);
		CHECK(ff < prev);
		prev = ff;
	}
	CHECK_NEAR(pitch_gravity_ff(-0.35f, K_COS, K_SIN), 12085.0f, 5.0);
	CHECK_NEAR(pitch_gravity_ff(0.686f, K_COS, K_SIN), 2390.0f, 5.0);
}

int main(void) {
	test_level_is_cos();
	test_vertical_is_sin();
	test_zero_gains_are_zero();
	test_matches_old_and_bench();
	test_fit_pushes_up_over_travel();
	return TEST_RESULT();
}
