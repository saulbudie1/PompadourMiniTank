/*
 * test_launcher_switch.c - todo 6, DR16 switches -> launcher command
 * (darkstd/Core/utils/Src/launcher_logic.c).
 *
 * The switch values are written as raw DR16 numbers on purpose (1 = up,
 * 3 = middle, 2 = down), not the ge_LSW_* names, because mixing up the names
 * and the physical positions is the mistake this test is here to catch.
 */

#include "test.h"
#include "launcher_logic.h"

#define UP		1
#define MIDDLE	3
#define DOWN	2

#define RSW_UP		1	// shutdown
#define RSW_MIDDLE	3	// gimbal only
#define RSW_DOWN	2	// all on

static launcher_cmd_t step(launcher_switch_state_t *s, int8_t left, int8_t right) {
	return launcher_switch_command(s, left, right);
}

static int is_off(launcher_cmd_t c) {
	return c.enabled == 0 && c.override == 0 && c.firing == 0;
}

static int is_wheels_only(launcher_cmd_t c) {
	return c.enabled == 1 && c.override == 1 && c.firing == 0;
}

static int is_firing(launcher_cmd_t c) {
	return c.enabled == 1 && c.override == 1 && c.firing == LAUNCHER_FIRE_MULT;
}

static void test_values_match_dr16_positions(void) {
	CHECK(LAUNCHER_LSW_UP == UP);
	CHECK(LAUNCHER_LSW_MIDDLE == MIDDLE);
	CHECK(LAUNCHER_LSW_DOWN == DOWN);
	CHECK(LAUNCHER_RSW_SHUTDOWN == RSW_UP);
}

static void test_mapping_once_armed(void) {
	const int8_t right[] = { RSW_DOWN, RSW_MIDDLE };
	for (unsigned i = 0; i < sizeof right / sizeof right[0]; i++) {
		launcher_switch_state_t s = { 0 };
		CHECK(is_off(step(&s, DOWN, right[i])));			// down: off (and arms)
		CHECK(is_wheels_only(step(&s, MIDDLE, right[i])));	// middle: wheels only
		CHECK(is_firing(step(&s, UP, right[i])));			// up: fire
		CHECK(is_wheels_only(step(&s, MIDDLE, right[i])));	// release: wheels stay on
		CHECK(is_off(step(&s, DOWN, right[i])));
	}
}

static void test_right_shutdown_is_always_off(void) {
	const int8_t left[] = { UP, MIDDLE, DOWN };
	for (unsigned i = 0; i < sizeof left / sizeof left[0]; i++) {
		launcher_switch_state_t s = { 1 };
		CHECK(is_off(step(&s, left[i], RSW_UP)));
		CHECK(s.fire_armed == 0);
	}
}

static void test_up_at_power_on_does_not_fire(void) {
	launcher_switch_state_t s = { 0 };		// boot / after control_reset()
	for (int i = 0; i < 50; i++) {
		CHECK(is_off(step(&s, UP, RSW_DOWN)));	// held up: nothing, not even wheels
	}
	CHECK(is_wheels_only(step(&s, MIDDLE, RSW_DOWN)));	// cycle out of up
	CHECK(is_firing(step(&s, UP, RSW_DOWN)));
}

static void test_shutdown_while_up_disarms(void) {
	launcher_switch_state_t s = { 0 };
	step(&s, MIDDLE, RSW_DOWN);
	CHECK(is_firing(step(&s, UP, RSW_DOWN)));
	step(&s, UP, RSW_UP);						// right switch to shutdown
	CHECK(is_off(step(&s, UP, RSW_DOWN)));		// back on with left still up
	CHECK(is_off(step(&s, DOWN, RSW_DOWN)));
	CHECK(is_firing(step(&s, UP, RSW_DOWN)));	// down counts as leaving up
}

static void test_reset_disarms(void) {
	/* control_reset() zeroes the state, e.g. on a remote timeout */
	launcher_switch_state_t s = { 0 };
	step(&s, MIDDLE, RSW_DOWN);
	CHECK(is_firing(step(&s, UP, RSW_DOWN)));
	s = (launcher_switch_state_t) { 0 };
	CHECK(is_off(step(&s, UP, RSW_DOWN)));
}

static void test_bad_switch_value_is_off(void) {
	const int8_t bad[] = { 0, 4, -1 };
	for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		launcher_switch_state_t s = { 1 };
		CHECK(is_off(step(&s, bad[i], RSW_DOWN)));
		CHECK(s.fire_armed == 0);
		CHECK(is_off(step(&s, UP, RSW_DOWN)));	// and it stays disarmed
	}
}

int main(void) {
	test_values_match_dr16_positions();
	test_mapping_once_armed();
	test_right_shutdown_is_always_off();
	test_up_at_power_on_does_not_fire();
	test_shutdown_while_up_disarms();
	test_reset_disarms();
	test_bad_switch_value_is_off();
	return TEST_RESULT();
}
