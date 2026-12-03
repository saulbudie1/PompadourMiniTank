/*
 * test_launcher_heat.c - heat dead-reckoning between two 0x0202 frames
 * (launcher_ammo_estimate() in darkstd/Core/utils/Src/launcher_logic.c),
 * used by check_overheat() in launcher_control_task.c.
 *
 * est = floor(A0 + cooling * dt / heat_per_shot - shots_per_min / 60 * dt)
 * The expected values below were worked out by hand and checked in float32.
 */

#include <stdint.h>

#include "test.h"
#include "launcher_logic.h"

#define HEAT_17		10		// heat per 17 mm projectile
#define COOLING		40		// heat / s
#define RATE		1200	// projectiles / min (FEEDER_SPEED)
#define MS			1000u	// us
#define S			1000000u	// us

static void test_no_time_returns_frame_value(void) {
	CHECK(launcher_ammo_estimate(7, 0, COOLING, HEAT_17, RATE) == 7);
	CHECK(launcher_ammo_estimate(-3, 0, COOLING, HEAT_17, RATE) == -3);
}

static void test_cooling_only(void) {
	/* 40 heat/s for 1 s = 4 projectiles: 5 + 4 */
	CHECK(launcher_ammo_estimate(5, 1 * S, COOLING, HEAT_17, 0) == 9);
	/* 300 ms: 5 + 1.2 floors to 6; 100 ms: 5 + 0.4 floors to 5.
	 * The old integer maths added 40 * dt / 1e6 heat (0 at both) as if it
	 * were projectiles. */
	CHECK(launcher_ammo_estimate(5, 300 * MS, COOLING, HEAT_17, 0) == 6);
	CHECK(launcher_ammo_estimate(5, 100 * MS, COOLING, HEAT_17, 0) == 5);
}

static void test_firing_only(void) {
	/* Start from ammo_at_frame = 0, no cooling, 1200 / min = 20 / s for 1 s */
	CHECK(launcher_ammo_estimate(0, 1 * S, 0, HEAT_17, RATE) == -20);
	/* 75 ms = 1.5 projectiles: floor gives -2 (rounding toward zero would
	 * give -1, one shot too many) */
	CHECK(launcher_ammo_estimate(0, 75 * MS, 0, HEAT_17, RATE) == -2);
}

static void test_old_overflow_regime(void) {
	/* The old code computed FEEDER_SPEED * time_diff in uint32_t, which
	 * wrapped after 2^32 / 1200 us = 3.58 s. 4 s: 100 + 16 - 80 */
	CHECK(launcher_ammo_estimate(100, 4 * S, COOLING, HEAT_17, RATE) == 36);
}

static void test_net_loss(void) {
	/* 2 s: 50 + 8 - 40 */
	CHECK(launcher_ammo_estimate(50, 2 * S, COOLING, HEAT_17, RATE) == 18);
}

static void test_zero_heat_per_shot(void) {
	/* no divide by zero: returns the frame value unchanged */
	CHECK(launcher_ammo_estimate(42, 1 * S, COOLING, 0, RATE) == 42);
	CHECK(launcher_ammo_estimate(42, UINT32_MAX, COOLING, 0, RATE) == 42);
}

static void test_max_interval(void) {
	/* dt = UINT32_MAX (~71.6 min): finite, within the clamp, and negative
	 * while firing (100 + 17179.87 - 85899.35 = -68619.48, floor -68620) */
	int32_t est = launcher_ammo_estimate(100, UINT32_MAX, COOLING, HEAT_17, RATE);
	CHECK(est < 0);
	CHECK(est >= -(int32_t) LAUNCHER_AMMO_EST_MAX);
	CHECK(est == -68620);

	/* Rates big enough to hit the clamp on both sides */
	CHECK(launcher_ammo_estimate(0, UINT32_MAX, 0, HEAT_17, UINT16_MAX)
			== -(int32_t) LAUNCHER_AMMO_EST_MAX);
	CHECK(launcher_ammo_estimate(0, UINT32_MAX, UINT16_MAX, 1, 0)
			== (int32_t) LAUNCHER_AMMO_EST_MAX);
}

int main(void) {
	test_no_time_returns_frame_value();
	test_cooling_only();
	test_firing_only();
	test_old_overflow_regime();
	test_net_loss();
	test_zero_heat_per_shot();
	test_max_interval();
	return TEST_RESULT();
}
