/*
 * sim_gimbal.c - host simulation of the yaw feedforward (spec 2.1, 2.6).
 *
 * Plant: the GM6020 yaw motor in voltage mode, with the chassis turning
 * under it at omega_c. The motor sees the joint rate (omega_g - omega_c):
 *
 *     J * d(omega_g)/dt = KT_R * (V - KE * (omega_g - omega_c))
 *                         - B * (omega_g - omega_c)
 *
 * V is the yaw command in output counts (+/-25000 full scale), so KT_R is
 * torque per count and KE is counts of back-EMF per rad/s.
 *
 * Controller: the real yaw loop on this robot is a P loop on the IMU heading
 * error (YAW_SINGLE_PID_LOOP, YAWRPM_KP 6000, KI = KD = 0), clamped to
 * YAW_MAX_CURRENT, run every 2 ms. The feedforward uses the same functions as
 * the firmware: spin_omega_rel() on an integer rpm, spin_chassis_rate(),
 * lpf1_step() with YAW_FF_TAU, spin_yaw_ff().
 *
 * omega_c steps from 0 to 4.3 rad/s (0.55 normalised spin) at t = 0.5 s.
 * Asserts: FF off -> steady heading error ~ V_ff / KP (about 0.5 rad, within
 * 30%); FF on with the model gain -> |error| < 0.02 rad.
 */

#include "test.h"
#include <math.h>
#include "spin_logic.h"
#include "darknus_2026_spin.h"

#define SIM_PI		3.14159265f

/* Motor model. Guesses, stated here, not measured:
 * KE   from the GM6020 no-load speed of about 320 rpm at 25000 counts:
 *      25000 / (320 * 2 pi / 60) = 746 counts per rad/s
 * KT_R from about 1.2 N m stall torque at 25000 counts: 4.8e-5 N m per count
 * J    yaw turret (gimbal + barrel + launcher) inertia, 0.02 kg m^2
 * B    viscous friction at the yaw bearing, 0.002 N m s/rad */
#define KE			(25000.0f / (320.0f * 2.0f * SIM_PI / 60.0f))
#define KT_R		(1.2f / 25000.0f)
#define J			0.02f
#define B			0.002f

/* The feedforward gain that exactly cancels the chassis rate in this model:
 * steady state needs V = (KE + B / KT_R) * (omega_g - omega_c). */
#define MODEL_FF_GAIN	(KE + B / KT_R)

/* Controller, copied from darknus_2026_config.h (not includable on the host) */
#define KP			6000.0f		// YAWRPM_KP
#define V_MAX		20000.0f	// YAW_MAX_CURRENT

#define DT			0.002f		// GIMBAL_DELAY
#define SUBSTEPS	20			// physics steps per control step
#define T_STEP		0.5f		// when the chassis starts spinning, s
#define T_END		10.0f
#define T_MEASURE	1.0f		// average the error over the last second
#define OMEGA_C		4.3f		// chassis spin rate, rad/s

static float clampf(float x, float lim) {
	return x > lim ? lim : (x < -lim ? -lim : x);
}

/* Round to the nearest whole rpm, as the GM6020 reports it. */
static float quantise_rpm(float rpm) {
	return (float) (int) (rpm + (rpm >= 0.0f ? 0.5f : -0.5f));
}

/* Runs one simulation. Returns the mean heading error over the last
 * T_MEASURE seconds; *peak gets the largest |error|. */
static float run(float ff_gain, uint8_t ff_on, float *peak) {
	float theta_g = 0.0f;	// gimbal world heading, rad (target 0)
	float omega_g = 0.0f;	// gimbal world rate, rad/s
	float filt = 0.0f;		// lpf1 state for omega_c
	float err_sum = 0.0f;
	int err_n = 0;
	*peak = 0.0f;

	const int steps = (int) (T_END / DT);
	for (int k = 0; k < steps; k++) {
		float t = k * DT;
		float omega_c = (t >= T_STEP) ? OMEGA_C : 0.0f;

		/* sensors: gimbal gyro (world yaw rate) and the yaw encoder rpm */
		float rpm = quantise_rpm((omega_g - omega_c) * 60.0f / (2.0f * SIM_PI)
				* YAW_REL_SIGN);
		float omega_rel = spin_omega_rel(rpm, 1.0f);
		float omega_meas_g = gimbal_vertical_rate(omega_g, 0.0f, 0.0f, 0);
		float omega_c_raw = spin_chassis_rate(omega_meas_g, omega_rel);
		float omega_c_filt = lpf1_step(&filt, omega_c_raw, DT, YAW_FF_TAU);

		/* controller */
		float err = 0.0f - theta_g;
		float v = clampf(KP * err, V_MAX);
		if (ff_on) {
			v = clampf(v + spin_yaw_ff(omega_c_filt, ff_gain), V_MAX);
		}

		/* plant */
		const float h = DT / SUBSTEPS;
		for (int i = 0; i < SUBSTEPS; i++) {
			float joint = omega_g - omega_c;
			float torque = KT_R * (v - KE * joint) - B * joint;
			omega_g += torque / J * h;
			theta_g += omega_g * h;
		}

		if (fabsf(err) > *peak) {
			*peak = fabsf(err);
		}
		if (t >= T_END - T_MEASURE) {
			err_sum += err;
			err_n++;
		}
	}
	return err_sum / (float) err_n;
}

int main(void) {
	float peak_off, peak_on;
	const float v_ff = MODEL_FF_GAIN * OMEGA_C;
	const float expect_off = v_ff / KP;

	float err_off = run(MODEL_FF_GAIN, 0, &peak_off);
	float err_on = run(MODEL_FF_GAIN, 1, &peak_on);

	printf("model: KE %.0f counts/(rad/s), FF gain %.0f, V_ff %.0f counts\n",
			(double) KE, (double) MODEL_FF_GAIN, (double) v_ff);
	printf("FF off: steady error %.4f rad (V_ff/KP %.4f), peak %.3f rad\n",
			(double) err_off, (double) expect_off, (double) peak_off);
	printf("FF on:  steady error %.4f rad, peak %.3f rad\n", (double) err_on,
			(double) peak_on);

	/* FF off: the P loop needs a standing error of V_ff / KP to make the
	 * voltage that holds the gimbal against the chassis */
	CHECK(fabsf(fabsf(err_off) - expect_off) < 0.3f * expect_off);
	CHECK(fabsf(fabsf(err_off) - 0.5f) < 0.3f * 0.5f);
	/* FF on with the model gain: the feedforward makes that voltage instead */
	CHECK(fabsf(err_on) < 0.02f);
	/* and it never makes the transient worse */
	CHECK(peak_on <= peak_off);
	return TEST_RESULT();
}
