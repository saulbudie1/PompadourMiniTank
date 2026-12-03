/*
 * test_spin_hit.c - SPIN_AUTO_ON_HIT (spec Phase 3 item 7).
 * Built with -DSPIN_AUTO_ON_HIT -DSPIN_KB_FRAC=0.5f, so the hit spin rate
 * (SPIN_KB_FRAC x cap = 0.1) differs from a full dial spin (the cap,
 * SPIN_RATE_MAX = 0.2).
 * SPIN_HIT_MS is the default 3000.
 */

#include "test.h"
#include "spin_test_util.h"

#ifndef SPIN_AUTO_ON_HIT
#error "build this test with -DSPIN_AUTO_ON_HIT"
#endif

#define HIT_RATE	(0.1f * SPIN_DIRECTION)

/* Remote frame, dial at rest, with the damage counter and type. */
static spin_cmd_t dmg_frame(spin_state_t *s, uint32_t txno, uint8_t type,
		uint32_t t) {
	spin_inputs_t in = remote_in(0);
	in.dmg_txno = txno;
	in.dmg_type = type;
	return frame(s, &in, t);
}

static void test_hit_spins_for_hit_ms(void) {
	spin_state_t s = { 0 };
	CHECK(dmg_frame(&s, 0, 0, 0).active == 0);
	CHECK(dmg_frame(&s, 0, 0, 500).active == 0);

	/* projectile hit at t = 1000 */
	spin_cmd_t cmd = dmg_frame(&s, 1, 0, 1000);
	CHECK(cmd.active == 1);
	CHECK(cmd.entered == 1);
	CHECK_NEAR(cmd.rate, HIT_RATE, 1e-6);
	CHECK(dmg_frame(&s, 1, 0, 3999).active == 1);
	cmd = dmg_frame(&s, 1, 0, 4000);
	CHECK(cmd.active == 0);
	CHECK(cmd.exited == 1);
}

static void test_hit_rate_follows_live_cap(void) {
	/* hit spin is SPIN_KB_FRAC of rate_max (0.5 x 0.4 = 0.2 here) */
	spin_state_t s = { 0 };
	spin_inputs_t in = remote_in(0);
	in.rate_max = 0.4f;
	frame(&s, &in, 0);
	in.dmg_txno = 1;
	spin_cmd_t cmd = frame(&s, &in, 100);
	CHECK(cmd.active == 1);
	CHECK_NEAR(cmd.rate, SPIN_KB_FRAC * 0.4f * SPIN_DIRECTION, 1e-6);
	/* cap 0 during a hit spin: still on, rate 0 */
	in.rate_max = 0.0f;
	CHECK(frame(&s, &in, 200).rate == 0.0f);
}

static void test_further_hit_extends(void) {
	spin_state_t s = { 0 };
	dmg_frame(&s, 0, 0, 0);
	dmg_frame(&s, 1, 0, 1000);			// until 4000
	CHECK(dmg_frame(&s, 2, 0, 3000).active == 1);	// until 6000
	CHECK(dmg_frame(&s, 2, 0, 5999).active == 1);
	CHECK(dmg_frame(&s, 2, 0, 6000).active == 0);
}

static void test_other_damage_types_ignored(void) {
	/* 1 = module offline, 2.. = other reasons: no spin */
	spin_state_t s = { 0 };
	dmg_frame(&s, 0, 0, 0);
	for (uint8_t type = 1; type < 6; type++) {
		CHECK(dmg_frame(&s, type, type, 100u * type).active == 0);
	}
}

static void test_first_frame_only_records(void) {
	/* after a reset the counter is already non-zero: not a hit */
	spin_state_t s = { 0 };
	CHECK(dmg_frame(&s, 5, 0, 0).active == 0);
	CHECK(dmg_frame(&s, 5, 0, 100).active == 0);
	CHECK(dmg_frame(&s, 6, 0, 200).active == 1);
}

static void test_operator_overrides(void) {
	/* dial turned during a hit spin: the operator's rate, and centring the
	 * dial ends it (the hit spin doesn't come back) */
	spin_state_t s = { 0 };
	dmg_frame(&s, 0, 0, 0);
	CHECK_NEAR(dmg_frame(&s, 1, 0, 100).rate, HIT_RATE, 1e-6);
	spin_inputs_t in = remote_in(660);
	in.dmg_txno = 1;
	spin_cmd_t cmd = frame(&s, &in, 200);
	CHECK(cmd.active == 1);
	CHECK_NEAR(cmd.rate, SPIN_RATE_MAX * SPIN_DIAL_INVERT * SPIN_DIRECTION,
			1e-6);
	CHECK(cmd.entered == 0);	// still spinning, no edge
	CHECK(dmg_frame(&s, 1, 0, 300).active == 0);

	/* hits while the operator is spinning are ignored */
	spin_state_t o = { 0 };
	in = remote_in(0);
	frame(&o, &in, 0);	// arm
	in.side_dial = 400;
	in.dmg_txno = 1;	// hit while spinning
	CHECK(frame(&o, &in, 100).active == 1);
	CHECK(dmg_frame(&o, 1, 0, 200).active == 0);

	/* keyboard E ends a hit spin */
	spin_state_t k = { 0 };
	spin_inputs_t kb = keyboard_in(0);
	frame(&k, &kb, 0);
	kb.dmg_txno = 1;
	CHECK(frame(&k, &kb, 100).active == 1);
	kb = keyboard_in(SPIN_KEY_E);
	kb.dmg_txno = 1;
	CHECK(frame(&k, &kb, 200).active == 0);
	kb = keyboard_in(0);
	kb.dmg_txno = 1;
	CHECK(frame(&k, &kb, 300).active == 0);
}

static void test_disable_and_interlock_end_it(void) {
	/* chassis off during a hit spin -> ends, and doesn't resume */
	spin_state_t s = { 0 };
	dmg_frame(&s, 0, 0, 0);
	CHECK(dmg_frame(&s, 1, 0, 100).active == 1);
	spin_inputs_t off = remote_in(0);
	off.right_switch = RSW_SHUTDOWN;
	off.dmg_txno = 1;
	CHECK(frame(&s, &off, 200).active == 0);
	CHECK(dmg_frame(&s, 1, 0, 300).active == 0);

	/* yaw motor offline during a hit spin -> ends, and doesn't resume */
	spin_state_t y = { 0 };
	dmg_frame(&y, 0, 0, 0);
	CHECK(dmg_frame(&y, 1, 0, 100).active == 1);
	const spin_interlocks_t yaw_off = { 1, 1, 0 };
	spin_inputs_t in = remote_in(0);
	in.dmg_txno = 1;
	spin_cmd_t cmd = spin_command(&y, &in, &yaw_off, 200);
	CHECK(cmd.active == 0);
	CHECK(cmd.lock_bits == SPIN_LOCK_YAW_OFFLINE);
	CHECK(dmg_frame(&y, 1, 0, 300).active == 0);

	/* a hit while the chassis is off doesn't start a spin later */
	spin_state_t h = { 0 };
	off.dmg_txno = 0;
	frame(&h, &off, 0);
	off.dmg_txno = 1;
	frame(&h, &off, 100);
	CHECK(dmg_frame(&h, 1, 0, 200).active == 0);
}

int main(void) {
	test_hit_spins_for_hit_ms();
	test_hit_rate_follows_live_cap();
	test_further_hit_extends();
	test_other_damage_types_ignored();
	test_first_frame_only_records();
	test_operator_overrides();
	test_disable_and_interlock_end_it();
	return TEST_RESULT();
}
