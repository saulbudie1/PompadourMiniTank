/*
 * sim_drift.c - host simulation of the spin drift lead (spec 2.2, 2.6).
 *
 * The chassis spins CCW at 4.3 rad/s while the gimbal holds its world heading
 * (0), and the operator drives straight ahead at 1 m/s in the gimbal frame.
 * Every 5 ms the chassis task rotates the drive vector into the chassis frame
 * by spin_lead_angle(theta, omega_rel, td), as chassis_motion_control() does.
 * The wheels produce that chassis-frame velocity T_TRUE = 40 ms later (the
 * lag the lead is meant to cancel), held for one 5 ms step. Meanwhile the
 * chassis keeps turning, so a lag the lead doesn't cover rotates the path.
 *
 * Asserts, after 3 m of travel: td = 0 -> lateral offset > 0.3 m;
 * td = T_TRUE -> < 0.05 m.
 */

#include "test.h"
#include <math.h>
#include "spin_logic.h"
#include "darknus_2026_spin.h"

#define DT			0.005f		// CHASSIS_DELAY
#define T_TRUE		0.04f		// wheel response delay, s
#define DELAY_STEPS	8			// T_TRUE / DT
#define SUBSTEPS	20			// position integration steps per DT
#define OMEGA_S		4.3f		// chassis spin, rad/s, CCW
#define SPEED		1.0f		// m/s, straight ahead in the gimbal frame
#define WARMUP		100			// steps before measuring (fills the delay line)
#define TRAVEL		3.0f		// m

/* Returns the lateral offset (m) after TRAVEL metres with drift lead td. */
static float run(float td) {
	float cmd_x[DELAY_STEPS + 1] = { 0 };	// chassis-frame commands, ring
	float cmd_y[DELAY_STEPS + 1] = { 0 };
	float x = 0.0f, y = 0.0f;
	float x0 = 0.0f, y0 = 0.0f;
	float omega_rel_filt = -OMEGA_S;	// low-pass already settled
	const int measure_steps = (int) (TRAVEL / SPEED / DT + 0.5f);

	for (int k = 0; k < WARMUP + measure_steps; k++) {
		float t = k * DT;
		float psi = OMEGA_S * t;	// chassis world heading

		/* chassis task: theta = gimbal (heading 0) relative to the chassis,
		 * omega_rel = d(theta)/dt = -OMEGA_S, low-passed as in the firmware */
		float theta = spin_lead_angle(-psi, 0.0f, 0.0f);	// wrap only
		float omega_rel = lpf1_step(&omega_rel_filt, -OMEGA_S, DT,
				SPIN_LEAD_TAU);
		float rel = spin_lead_angle(theta, omega_rel, td);

		/* gimbal-frame (SPEED, 0) into the chassis frame */
		int slot = k % (DELAY_STEPS + 1);
		cmd_x[slot] = SPEED * cosf(rel);
		cmd_y[slot] = SPEED * sinf(rel);

		/* wheels: the command from DELAY_STEPS ago (nothing before that) */
		float vx = 0.0f, vy = 0.0f;
		if (k >= DELAY_STEPS) {
			int old = (k - DELAY_STEPS) % (DELAY_STEPS + 1);
			vx = cmd_x[old];
			vy = cmd_y[old];
		}

		if (k == WARMUP) {
			x0 = x;
			y0 = y;
		}

		/* chassis frame -> world, while the chassis keeps turning */
		const float h = DT / SUBSTEPS;
		for (int i = 0; i < SUBSTEPS; i++) {
			float p = OMEGA_S * (t + (i + 0.5f) * h);
			x += (cosf(p) * vx - sinf(p) * vy) * h;
			y += (sinf(p) * vx + cosf(p) * vy) * h;
		}
	}

	float dx = x - x0, dy = y - y0;
	printf("td %.3f s: travelled %.3f m forward, %.3f m sideways\n",
			(double) td, (double) dx, (double) dy);
	return fabsf(dy);
}

int main(void) {
	float off_none = run(0.0f);
	float off_lead = run(T_TRUE);

	CHECK(off_none > 0.3f);
	CHECK(off_lead < 0.05f);
	return TEST_RESULT();
}
