/*
 * test_spin_phase3_off.c - every Phase 3 flag off (the default build): the
 * Phase 3 inputs must not change spin_command() (spec rule 5).
 */

#include "test.h"
#include "spin_test_util.h"

static void test_kb_map_off(void) {
	/* Ctrl doesn't slow the spin and C doesn't toggle anything */
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q | SPIN_KEY_CTRL);
	CHECK_NEAR(frame(&s, &in, 0).rate,
			fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION, 1e-6);
	in = keyboard_in(SPIN_KEY_C);
	frame(&s, &in, 0);
	CHECK(s.var_off == 0);
	CHECK(s.c_was_down == 0);
}

static void test_dial_any_switch_off(void) {
	/* dial spin only in STANDBY */
	spin_state_t s = { 0 };
	spin_inputs_t in = remote_in(0);
	in.left_switch = LSW_UNSAFE;
	frame(&s, &in, 0);
	in.side_dial = 660;
	CHECK(frame(&s, &in, 0).active == 0);
}

static void test_variable_off(void) {
	/* the random input never changes the rate */
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	for (uint32_t t = 0; t < 5000; t += 14) {
		in.rand_u32 = t * 2654435761u;
		CHECK_NEAR(frame(&s, &in, t).rate,
				fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION, 1e-6);
	}
	CHECK(s.var_u == 0.0f);
}

static void test_power_aware_off(void) {
	/* empty buffer and no referee frames: spin rate unchanged */
	spin_state_t s = { 0 };
	spin_inputs_t in = keyboard_in(SPIN_KEY_Q);
	in.buffer_energy = 0.0f;
	in.power_txno = 0;
	CHECK_NEAR(frame(&s, &in, 10000).rate,
			fminf(SPIN_KB_FRAC * SPIN_RATE_MAX, SPIN_RATE_MAX) * SPIN_DIRECTION, 1e-6);
	CHECK(s.pwr_seen == 0);
}

static void test_auto_on_hit_off(void) {
	/* projectile hits don't start a spin */
	spin_state_t s = { 0 };
	spin_inputs_t in = remote_in(0);
	for (uint32_t n = 0; n < 5; n++) {
		in.dmg_txno = n;
		in.dmg_type = 0;
		CHECK(frame(&s, &in, 100u * n).active == 0);
	}
	CHECK(s.hit_on == 0);
	CHECK(s.dmg_seen == 0);
}

int main(void) {
	test_kb_map_off();
	test_dial_any_switch_off();
	test_variable_off();
	test_power_aware_off();
	test_auto_on_hit_off();
	return TEST_RESULT();
}
