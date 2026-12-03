/*
 * test_launcher_keyboard.c - keyboard-mode launcher gate, README finding 17
 * (launcher_keyboard_command() in darkstd/Core/utils/Src/launcher_logic.c).
 *
 * Raw DR16 switch values on purpose (1 = up, 3 = middle, 2 = down), as in
 * test_launcher_switch.c.
 */

#include "test.h"
#include "launcher_logic.h"

#define UP		1
#define MIDDLE	3
#define DOWN	2

#define RSW_UP		1	// shutdown
#define RSW_MIDDLE	3	// gimbal only
#define RSW_DOWN	2	// all on

static int is_off(launcher_cmd_t c) {
	return c.enabled == 0 && c.override == 0 && c.firing == 0;
}

static int is_wheels_standby(launcher_cmd_t c) {
	return c.enabled == 1 && c.override == 0 && c.firing == 0;
}

static int is_firing(launcher_cmd_t c) {
	return c.enabled == 1 && c.override == 0 && c.firing == LAUNCHER_FIRE_MULT;
}

/* The mapping, in both right-switch positions that reach keyboard mode. */
static void test_mapping(void) {
	const int8_t rsw[] = { RSW_MIDDLE, RSW_DOWN };
	for (unsigned i = 0; i < sizeof rsw / sizeof rsw[0]; i++) {
		CHECK(is_off(launcher_keyboard_command(DOWN, rsw[i], 0)));
		CHECK(is_off(launcher_keyboard_command(DOWN, rsw[i], 1)));
		CHECK(is_wheels_standby(launcher_keyboard_command(MIDDLE, rsw[i], 0)));
		CHECK(is_wheels_standby(launcher_keyboard_command(MIDDLE, rsw[i], 1)));
		CHECK(is_wheels_standby(launcher_keyboard_command(UP, rsw[i], 0)));
		CHECK(is_firing(launcher_keyboard_command(UP, rsw[i], 1)));
		CHECK(is_firing(launcher_keyboard_command(UP, rsw[i], 255)));	// any non-zero
	}
}

/* Right switch up (shutdown): off whatever the left switch and mouse do. */
static void test_right_shutdown_is_off(void) {
	const int8_t lsw[] = { UP, MIDDLE, DOWN };
	for (unsigned i = 0; i < sizeof lsw / sizeof lsw[0]; i++) {
		CHECK(is_off(launcher_keyboard_command(lsw[i], RSW_UP, 0)));
		CHECK(is_off(launcher_keyboard_command(lsw[i], RSW_UP, 1)));
	}
}

/* 0 or a corrupted left-switch value: off, even with the mouse pressed. */
static void test_bad_left_switch_is_off(void) {
	const int8_t bad[] = { 0, 4, -1, 127 };
	for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		CHECK(is_off(launcher_keyboard_command(bad[i], RSW_DOWN, 0)));
		CHECK(is_off(launcher_keyboard_command(bad[i], RSW_DOWN, 1)));
	}
}

/* Before the fix, keyboard mode fired in every left-switch position. Now
 * only "up" fires: exactly one of the 6 left x mouse combinations below
 * (left up, mouse pressed) gives firing, per right-switch position. */
static void test_only_up_fires(void) {
	const int8_t lsw[] = { UP, MIDDLE, DOWN };
	int fires = 0;
	for (unsigned i = 0; i < sizeof lsw / sizeof lsw[0]; i++) {
		for (uint8_t m = 0; m <= 1; m++) {
			if (launcher_keyboard_command(lsw[i], RSW_DOWN, m).firing != 0) {
				fires++;
			}
		}
	}
	CHECK(fires == 1);
}

int main(void) {
	test_mapping();
	test_right_shutdown_is_off();
	test_bad_left_switch_is_off();
	test_only_up_fires();
	return TEST_RESULT();
}
