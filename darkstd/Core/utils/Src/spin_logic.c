/*
 * spin_logic.c
 *
 * Spinspin decision and maths helpers. Design: docs/SPINSPIN_SPEC.md
 *
 * CONVENTIONS
 * - Seen from above, positive chassis yaw is counter-clockwise (CCW).
 * - theta = yaw_motor.angle_data.adj_ang (rad, wrapped to +/-pi): gimbal angle
 *   relative to the chassis nose, CCW-positive. (Assumed; confirmed by the 90
 *   degree test on the robot. If wrong, flip with a define, never inline.)
 * - omega_rel = d(theta)/dt in rad/s, from the yaw motor encoder.
 * - omega_c = chassis yaw rate in the world, rad/s, CCW-positive.
 * - omega_g = gimbal yaw rate in the world about the vertical, rad/s.
 * - Identity: omega_c = omega_g - omega_rel.
 * - Chassis commands (chassis_ctrl_data.forward/horizontal/yaw) are
 *   normalised: 1.0 = top wheel speed. 1.0 yaw is top rim speed / WHEEL_CIRC
 *   of chassis rotation, about 7.2 rad/s with the DM3519 wheels (7.8 rad/s
 *   with M3508); do not hard-code that number here.
 * - Times are seconds (float) inside this file; ticks/ms only at the task
 *   boundary.
 * - Every physical sign is its own define (SPIN_DIRECTION, SPIN_DIAL_INVERT,
 *   YAW_REL_SIGN, YAW_FF_PROJ_X_SIGN). No bare '-' added to fix a direction.
 *
 * Floats only: float types, f-suffixed literals, sinf/cosf/fabsf. The F407 FPU
 * is single precision; double maths becomes slow software calls.
 */

#include "spin_logic.h"
#include "darknus_2026_spin.h"

#include <math.h>
#include <stddef.h>

#define SPIN_PI		3.14159265f	// float pi; arm_math.h's PI is not available on the host

/* Dial spin is allowed in this left-switch position (template behaviour:
 * STANDBY only; SPIN_DIAL_ANY_SWITCH allows every position). */
static uint8_t dial_spin_allowed(int8_t left_switch) {
#ifdef SPIN_DIAL_ANY_SWITCH
	(void) left_switch;
	return 1;
#else
	return left_switch == SPIN_LSW_STANDBY;
#endif
}

/* Keyboard spin rate magnitude: SPIN_KB_FRAC of the cap. With SPIN_KB_MAP,
 * holding Shift spins at the full cap and holding Ctrl drops to a slow
 * patrol; Ctrl wins if both are held. cap is already through
 * spin_rate_cap(). */
static float kb_spin_rate(uint16_t keys, float cap) {
	float rate = SPIN_KB_FRAC * cap;
#ifdef SPIN_KB_MAP
	if (keys & SPIN_KEY_CTRL) {
		rate = SPIN_KB_PATROL * cap;
	} else if (keys & SPIN_KEY_SHIFT) {
		rate = cap;
	}
#else
	(void) keys;
#endif
	return fminf(rate, cap);
}

#ifdef SPIN_VARIABLE_ENABLE
/* Variable spin multiplier: uniform in [SPIN_VAR_MIN, SPIN_VAR_MAX], held for
 * a random SPIN_VAR_T_MIN_MS..SPIN_VAR_T_MAX_MS, then a new one. The top 16
 * bits of r pick the multiplier, the bottom 16 the hold time. Never negative,
 * so the spin never changes direction; the chassis yaw ramp smooths the
 * steps. */
static float variable_mult(spin_state_t *s, uint32_t r, uint32_t now_ms) {
	if (s->var_u <= 0.0f || (int32_t) (now_ms - s->var_next_ms) >= 0) {
		float frac = (float) (r >> 16) / 65535.0f;
		s->var_u = SPIN_VAR_MIN + (SPIN_VAR_MAX - SPIN_VAR_MIN) * frac;
		uint32_t span = SPIN_VAR_T_MAX_MS - SPIN_VAR_T_MIN_MS + 1;
		s->var_next_ms = now_ms + SPIN_VAR_T_MIN_MS + (r & 0xFFFFu) % span;
	}
	return fmaxf(s->var_u, 0.0f);
}
#endif

/* Which interlocks are missing. NULL means nothing is known, so all are. */
static uint8_t spin_lock_bits(const spin_interlocks_t *lock) {
	if (lock == NULL) {
		return SPIN_LOCK_GIMBAL_OFF | SPIN_LOCK_NOT_IMU | SPIN_LOCK_YAW_OFFLINE;
	}
	uint8_t bits = 0;
	if (!lock->gimbal_enabled) {
		bits |= SPIN_LOCK_GIMBAL_OFF;
	}
	if (!lock->gimbal_imu_mode) {
		bits |= SPIN_LOCK_NOT_IMU;
	}
	if (!lock->yaw_motor_online) {
		bits |= SPIN_LOCK_YAW_OFFLINE;
	}
	return bits;
}

spin_cmd_t spin_command(spin_state_t *s, const spin_inputs_t *in,
		const spin_interlocks_t *lock, uint32_t now_ms) {
	(void) now_ms;	// only the timed Phase 3 features use it
	spin_cmd_t cmd = { 0 };
	cmd.lock_bits = spin_lock_bits(lock);
	const float rate_cap = spin_rate_cap(in->rate_max);	// 0 = no spin

#ifdef SPIN_KB_MAP
	/* C toggles variable spin, once per press (edge, not level). The edge is
	 * tracked every keyboard frame so a C held through a disable doesn't
	 * toggle again when the chassis comes back. */
	uint8_t c_down = in->keyboard_mode && (in->keys & SPIN_KEY_C);
	if (c_down && !s->c_was_down && !cmd.lock_bits
			&& in->right_switch == SPIN_RSW_ALL_ON) {
		s->var_off = !s->var_off;
	}
	s->c_was_down = c_down;
#endif

	if (cmd.lock_bits) {
		/* Spin needs the gimbal holding its heading in IMU mode and a yaw
		 * encoder to measure theta. Without them, forget both latches too:
		 * when the fault clears, the operator has to ask for spin again
		 * (re-centre the dial or press Q) rather than it restarting alone. */
		s->armed = 0;
		s->kb_spin = 0;
	} else if (in->right_switch != SPIN_RSW_ALL_ON) {
		/* Chassis off: forget both latches, so turning it back on never
		 * starts a spin by itself. */
		s->armed = 0;
		s->kb_spin = 0;
	} else if (in->keyboard_mode) {
		/* Todo 5: Q latches spin on, E latches it off (Q wins if both). */
		if (in->keys & SPIN_KEY_Q) {
			s->kb_spin = 1;
		} else if (in->keys & SPIN_KEY_E) {
			s->kb_spin = 0;
		}
		if (s->kb_spin) {
			cmd.rate = kb_spin_rate(in->keys, rate_cap) * SPIN_DIRECTION;
			cmd.active = 1;
		}
	} else if (!dial_spin_allowed(in->left_switch)) {
		/* The dial has to come back to centre before it can spin again, so
		 * flipping into STANDBY with the dial turned doesn't start a spin. */
		s->armed = 0;
	} else {
		/* Todo 4: side dial sets the spin rate. Ignored until it has been
		 * seen inside the deadband once (arming latch). The latch looks at
		 * the dial position, not the rate, so a cap of 0 doesn't arm it
		 * with the dial turned. */
		float dial_rate = spin_dial_map(in->side_dial, SPIN_DIAL_DEADBAND,
				rate_cap);
		if (!s->armed) {
			if (spin_dial_map(in->side_dial, SPIN_DIAL_DEADBAND, 1.0f)
					== 0.0f) {
				s->armed = 1;
			}
		} else if (dial_rate != 0.0f) {
			cmd.rate = dial_rate * SPIN_DIAL_INVERT * SPIN_DIRECTION;
			cmd.active = 1;
		}
	}

#ifdef SPIN_AUTO_ON_HIT
	/* Spin for SPIN_HIT_MS after a projectile hit (0x0206 type 0, Referee
	 * Protocol V1.9.0 Table 2-12); each further hit restarts the time. The
	 * operator always wins: spinning by dial or Q, or pressing E, ends the
	 * hit spin, and hits are ignored while the operator is spinning. The
	 * first frame after a reset only records the counter. */
	uint8_t hit = s->dmg_seen && in->dmg_txno != s->dmg_txno
			&& in->dmg_type == 0;
	s->dmg_txno = in->dmg_txno;
	s->dmg_seen = 1;
	uint8_t chassis_ok = !cmd.lock_bits && in->right_switch == SPIN_RSW_ALL_ON;
	uint8_t operator_stop = in->keyboard_mode && (in->keys & SPIN_KEY_E);

	if (!chassis_ok || cmd.active || operator_stop) {
		s->hit_on = 0;
	} else if (hit) {
		s->hit_on = 1;
		s->hit_until_ms = now_ms + SPIN_HIT_MS;
	}
	if (s->hit_on && (int32_t) (now_ms - s->hit_until_ms) >= 0) {
		s->hit_on = 0;
	}
	if (s->hit_on) {
		cmd.active = 1;
		cmd.rate = fminf(SPIN_KB_FRAC * rate_cap, rate_cap) * SPIN_DIRECTION;
	}
#endif

#ifdef SPIN_VARIABLE_ENABLE
	if (cmd.active && !s->var_off) {
		cmd.rate *= variable_mult(s, in->rand_u32, now_ms);
	} else {
		s->var_u = 0.0f;	// the next spin starts with a fresh multiplier
	}
#endif

#ifdef SPIN_POWER_AWARE
	/* Lower the spin cap as the referee buffer energy drops. 0x0202 comes at
	 * 10 Hz; if none has arrived for SPIN_PWR_STALE_MS (or ever), assume the
	 * worst and use the floor.
	 * The first call after a reset only records the counter: a zeroed
	 * pwr_txno would make any non-zero count look new, and if the referee
	 * link has stopped, that count and buffer_energy are frozen and old. So
	 * after a reset spin stays at the floor until the next 0x0202 frame
	 * (<= 100 ms with a live referee). */
	if (!s->pwr_init) {
		s->pwr_txno = in->power_txno;
		s->pwr_init = 1;
	} else if (in->power_txno != s->pwr_txno) {
		s->pwr_txno = in->power_txno;
		s->pwr_ms = now_ms;
		s->pwr_seen = 1;
	}
	uint8_t fresh = s->pwr_seen
			&& (uint32_t) (now_ms - s->pwr_ms) <= SPIN_PWR_STALE_MS;
	float cap = rate_cap * (fresh ?
			spin_power_scale(in->buffer_energy, SPIN_PWR_Z_MIN, SPIN_PWR_Z_FULL,
					SPIN_PWR_FLOOR) : SPIN_PWR_FLOOR);
	cmd.rate = fmaxf(-cap, fminf(cmd.rate, cap));
#endif

	cmd.entered = cmd.active && !s->was_active;
	cmd.exited = !cmd.active && s->was_active;
	s->was_active = cmd.active;
	return cmd;
}

/* The spin cap to use for a requested one (g_spin_rate_max): NaN or <= 0
 * gives 0 (no spin; there is no fallback to SPIN_RATE_MAX), anything above
 * SPIN_RATE_HARD_MAX gives SPIN_RATE_HARD_MAX, the rest passes through. */
float spin_rate_cap(float x) {
	if (!(x > 0.0f)) {	// also catches NaN
		return 0.0f;
	}
	return fminf(x, SPIN_RATE_HARD_MAX);
}

/* rate = sgn(d) * (|d| - db) / (660 - db) * max_rate: 0 up to and including
 * the deadband, no jump at its edge, +/-max_rate at full dial. */
float spin_dial_map(int16_t dial, int16_t deadband, float max_rate) {
	int32_t mag = dial < 0 ? -(int32_t) dial : dial;
	if (mag > SPIN_DIAL_RANGE) {
		mag = SPIN_DIAL_RANGE;
	}
	if (deadband < 0 || deadband >= SPIN_DIAL_RANGE || mag <= deadband) {
		return 0.0f;
	}
	float rate = (float) (mag - deadband) / (float) (SPIN_DIAL_RANGE - deadband)
			* max_rate;
	return dial < 0 ? -rate : rate;
}

/* One step of a rate-limited ramp from current toward target (rates in units
 * per second). Speeding up (|current| growing) moves at up_rate; slowing down
 * or reversing moves at brake_rate. A reversal stops at 0 for that step and
 * speeds up the other way from the next one. Never overshoots the target and
 * never jumps straight to 0. */
float spin_ramp(float target, float current, float up_rate, float brake_rate,
		float dt) {
	float diff = target - current;
	if (diff == 0.0f) {
		return current;
	}
	uint8_t braking = (current > 0.0f && diff < 0.0f)
			|| (current < 0.0f && diff > 0.0f);
	float step = (braking ? brake_rate : up_rate) * dt;
	float next = current + (diff > 0.0f ? step : -step);

	if ((diff > 0.0f && next > target) || (diff < 0.0f && next < target)) {
		next = target;
	}
	if (braking && ((current > 0.0f && next < 0.0f)
			|| (current < 0.0f && next > 0.0f))) {
		next = 0.0f;
	}
	return next;
}

/* Wrap an angle to [-pi, pi]. Angles already in range come back unchanged. */
float spin_wrap_pi(float a) {
	while (a > SPIN_PI) {
		a -= 2.0f * SPIN_PI;
	}
	while (a < -SPIN_PI) {
		a += 2.0f * SPIN_PI;
	}
	return a;
}

/* The chassis face (multiple of pi/2: front, left, back, right) nearest to
 * theta, wrapped to [-pi, pi]. For SPIN_EXIT_NEAREST_FACE. */
float spin_nearest_face(float theta) {
	const float quarter = 0.5f * SPIN_PI;
	return spin_wrap_pi(roundf(theta / quarter) * quarter);
}

/* Drift lead: the angle the gimbal will be at td seconds from now, when the
 * wheels actually produce the commanded translation. td = 0 returns theta. */
float spin_lead_angle(float theta, float omega_rel, float td) {
	return spin_wrap_pi(theta + omega_rel * td);
}

/* First-order low-pass, alpha = dt / (tau + dt). tau <= 0 passes x through. */
float lpf1_step(float *state, float x, float dt, float tau) {
	if (tau <= 0.0f) {
		*state = x;
		return x;
	}
	float alpha = dt / (tau + dt);
	*state += alpha * (x - *state);
	return *state;
}

/* Gimbal yaw rate about the world vertical. project = 0 uses gyro_z as is
 * (Dev C does not pitch with the barrel). project = 1 tilts the board's z/x
 * rates back to the vertical by the pitch angle. */
float gimbal_vertical_rate(float gyro_z, float gyro_x, float pitch,
		uint8_t project) {
	if (!project) {
		return gyro_z;
	}
	return cosf(pitch) * gyro_z - YAW_FF_PROJ_X_SIGN * sinf(pitch) * gyro_x;
}

/* Yaw motor speed (rpm at the motor shaft) to omega_rel, rad/s,
 * CCW-positive via YAW_REL_SIGN. gear_ratio is motor turns per gimbal turn
 * (1 for direct drive). */
float spin_omega_rel(float motor_rpm, float gear_ratio) {
	return motor_rpm * (2.0f * SPIN_PI / 60.0f) / gear_ratio * YAW_REL_SIGN;
}

float spin_chassis_rate(float omega_g, float omega_rel) {
	return omega_g - omega_rel;
}

/* Feedforward for the yaw motor: drive the joint at -omega_c so the gimbal
 * stays still in the world while the chassis turns under it. gain is yaw
 * output units per rad/s of joint rate (YAW_FF_GAIN). */
float spin_yaw_ff(float omega_c, float gain) {
	return gain * -omega_c;
}

/* Keep the spin when a wheel would saturate: if some |trans + yaw| > limit,
 * scale only the translation terms, by the largest factor that brings the
 * worst wheel exactly to the limit. If the yaw terms alone already reach the
 * limit, translation goes to 0 and yaw is scaled down to the limit instead.
 * Units are the caller's (normalised wheel speed in the chassis task). */
void wheel_desaturate_spin_priority(float trans[4], float yaw[4],
		float limit) {
	float worst = 0.0f, worst_yaw = 0.0f;
	for (int i = 0; i < 4; i++) {
		worst = fmaxf(worst, fabsf(trans[i] + yaw[i]));
		worst_yaw = fmaxf(worst_yaw, fabsf(yaw[i]));
	}
	if (worst <= limit) {
		return;
	}

	if (worst_yaw >= limit) {
		float k_yaw = limit / worst_yaw;
		for (int i = 0; i < 4; i++) {
			trans[i] = 0.0f;
			yaw[i] *= k_yaw;
		}
		return;
	}

	/* Per wheel, the largest k with |k * t + y| <= limit. |y| < limit, so
	 * k = 0 always fits and the bound is on the side t pushes towards. */
	float k = 1.0f;
	for (int i = 0; i < 4; i++) {
		float t = trans[i], y = yaw[i];
		if (t > 0.0f) {
			k = fminf(k, (limit - y) / t);
		} else if (t < 0.0f) {
			k = fminf(k, (-limit - y) / t);
		}
	}
	k = fmaxf(k, 0.0f);
	for (int i = 0; i < 4; i++) {
		trans[i] *= k;
	}
}

/* Spin cap multiplier from the referee buffer energy: floor_scale at or below
 * z_min, 1 at or above z_full, linear in between. */
float spin_power_scale(float buffer_j, float z_min, float z_full,
		float floor_scale) {
	if (z_full <= z_min) {
		return buffer_j >= z_full ? 1.0f : floor_scale;
	}
	float frac = (buffer_j - z_min) / (z_full - z_min);
	frac = fmaxf(0.0f, fminf(frac, 1.0f));
	return floor_scale + (1.0f - floor_scale) * frac;
}
