/*
 * test_wheel_mix.c - todo 8, the WHEELS_MECANUM_45 tables in
 * darknus_2026_wheels.h against the 45 degree mecanum kinematics.
 *
 * The header picks one table at compile time, so the Makefile builds this
 * twice: test_wheel_mix_a (MECANUM_45_HAND_A) and test_wheel_mix_b (_B).
 *
 * Geometry (chassis frame x right, y forward, W counter-clockwise; wheel i at
 * angle t_i from +x; s = +1 hand A, -1 hand B; w = W R):
 *   u_i = (-vx sin t_i + vy cos t_i) + s (vx cos t_i + vy sin t_i) + w
 * The three columns of that 4x3 matrix G are orthogonal with |column|^2 = 4,
 * so the chassis motion four wheel speeds produce is G^T u / 4, and it is a
 * clean motion (no wheel fighting the others) when G v = u exactly.
 *
 * Wheel order is positional, FR, FL, BL, BR, as in chassis_motion_control().
 */

#include "test.h"
#include "darknus_2026_wheels.h"

#include <math.h>

#ifndef WHEELS_MECANUM_45
#error "build with -DWHEELS_MECANUM_45"
#endif

#define PI_F	3.14159265f
#define TOL		1e-5f

static const float ANGLE_DEG[4] = { 45.0f, 135.0f, 225.0f, 315.0f };
static const float VX[4] = { FR_VX_MULT, FL_VX_MULT, BL_VX_MULT, BR_VX_MULT };
static const float VY[4] = { FR_VY_MULT, FL_VY_MULT, BL_VY_MULT, BR_VY_MULT };
static const float YAW[4] = { FR_YAW_MULT, FL_YAW_MULT, BL_YAW_MULT,
		BR_YAW_MULT };

static float own_hand(void) {
	return MECANUM_45_HAND == MECANUM_45_HAND_A ? 1.0f : -1.0f;
}

// row i of G for hand s: coefficients of vx, vy, w
static void geom_row(int i, float s, float row[3]) {
	float t = ANGLE_DEG[i] * PI_F / 180.0f;
	row[0] = -sinf(t) + s * cosf(t);
	row[1] = cosf(t) + s * sinf(t);
	row[2] = 1.0f;
}

// wheel speeds the table gives for one command
static void table_mix(float fwd, float hor, float yaw, float u[4]) {
	for (int i = 0; i < 4; i++) {
		u[i] = fwd * VY[i] + hor * VX[i] + yaw * YAW[i];
	}
}

// chassis motion (vx, vy, w) that wheels of hand s make from wheel speeds u
static void chassis_motion(const float u[4], float s, float v[3]) {
	v[0] = v[1] = v[2] = 0.0f;
	for (int i = 0; i < 4; i++) {
		float row[3];
		geom_row(i, s, row);
		for (int k = 0; k < 3; k++) {
			v[k] += row[k] * u[i] / 4.0f;
		}
	}
}

// largest |G v - u|: 0 when all four wheels agree on the motion v
static float residual(const float u[4], float s, const float v[3]) {
	float worst = 0.0f;
	for (int i = 0; i < 4; i++) {
		float row[3];
		geom_row(i, s, row);
		float e = row[0] * v[0] + row[1] * v[1] + row[2] * v[2] - u[i];
		worst = fmaxf(worst, fabsf(e));
	}
	return worst;
}

static void test_geometry_columns_orthogonal(void) {
	for (int h = 0; h < 2; h++) {
		float s = h ? -1.0f : 1.0f;
		float g[3][3] = { { 0 } };
		for (int i = 0; i < 4; i++) {
			float row[3];
			geom_row(i, s, row);
			for (int a = 0; a < 3; a++) {
				for (int b = 0; b < 3; b++) {
					g[a][b] += row[a] * row[b];
				}
			}
		}
		for (int a = 0; a < 3; a++) {
			for (int b = 0; b < 3; b++) {
				CHECK_NEAR(g[a][b], a == b ? 4.0f : 0.0f, TOL);
			}
		}
	}
}

/* Each command gives the geometric wheel speeds up to one sign for the
 * whole column: a pure chassis motion, which the bench can then fix by
 * negating that column. */
static void test_forward_is_pure_forward(void) {
	float u[4], v[3];
	table_mix(1.0f, 0.0f, 0.0f, u);
	chassis_motion(u, own_hand(), v);
	CHECK_NEAR(fabsf(v[1]), 1.0f, TOL);	// unit command = unit chassis speed
	CHECK_NEAR(v[0], 0.0f, TOL);
	CHECK_NEAR(v[2], 0.0f, TOL);
	CHECK_NEAR(residual(u, own_hand(), v), 0.0f, TOL);
}

static void test_right_is_pure_sideways(void) {
	float u[4], v[3];
	table_mix(0.0f, 1.0f, 0.0f, u);
	chassis_motion(u, own_hand(), v);
	CHECK_NEAR(fabsf(v[0]), 1.0f, TOL);
	CHECK_NEAR(v[1], 0.0f, TOL);
	CHECK_NEAR(v[2], 0.0f, TOL);
	CHECK_NEAR(residual(u, own_hand(), v), 0.0f, TOL);
}

static void test_spin_is_pure_rotation(void) {
	float u[4], v[3];
	table_mix(0.0f, 0.0f, 1.0f, u);
	chassis_motion(u, own_hand(), v);
	CHECK_NEAR(fabsf(v[2]), MECANUM_45_K, TOL);
	CHECK_NEAR(v[0], 0.0f, TOL);
	CHECK_NEAR(v[1], 0.0f, TOL);
	CHECK_NEAR(residual(u, own_hand(), v), 0.0f, TOL);
}

// translation entries are 0 or +/-sqrt(2), two wheels per pure translation
static void test_translation_magnitude_sqrt2(void) {
	int n_vx = 0, n_vy = 0;
	for (int i = 0; i < 4; i++) {
		CHECK(VX[i] == 0.0f || fabsf(fabsf(VX[i]) - sqrtf(2.0f)) < TOL);
		CHECK(VY[i] == 0.0f || fabsf(fabsf(VY[i]) - sqrtf(2.0f)) < TOL);
		CHECK(VX[i] == 0.0f || VY[i] == 0.0f);
		n_vx += VX[i] != 0.0f;
		n_vy += VY[i] != 0.0f;
	}
	CHECK(n_vx == 2);
	CHECK(n_vy == 2);
}

// one yaw unit = top rim speed / WHEEL_CIRC of rotation, as in MECANUM_RECT
static void test_yaw_magnitude_k(void) {
	for (int i = 0; i < 4; i++) {
		CHECK_NEAR(YAW[i], MECANUM_45_K, TOL);
	}
	CHECK_NEAR(MECANUM_45_K * WHEEL_CIRC / MECANUM_45_R, 1.0f, TOL);
	// tripwire: R = 25.33 cm from CAD, so K ~= 0.530. Update this check
	// together with MECANUM_45_R if the tape check (B10) changes it.
	CHECK_NEAR(MECANUM_45_K, 25.33f / 47.75f, 0.01f);
}

/* This table on wheels of the other hand: forward drives sideways and right
 * drives forward, still as clean motions. Negating columns only changes the
 * signs of v, so no sign flip can make it drive forward - switch the hand. */
static void test_wrong_hand_goes_sideways(void) {
	float other = -own_hand();
	float u[4], v[3];

	table_mix(1.0f, 0.0f, 0.0f, u);
	chassis_motion(u, other, v);
	CHECK_NEAR(fabsf(v[0]), 1.0f, TOL);
	CHECK_NEAR(v[1], 0.0f, TOL);
	CHECK_NEAR(v[2], 0.0f, TOL);
	CHECK_NEAR(residual(u, other, v), 0.0f, TOL);

	table_mix(0.0f, 1.0f, 0.0f, u);
	chassis_motion(u, other, v);
	CHECK_NEAR(fabsf(v[1]), 1.0f, TOL);
	CHECK_NEAR(v[0], 0.0f, TOL);
	CHECK_NEAR(v[2], 0.0f, TOL);

	// spin is the same for both hands
	table_mix(0.0f, 0.0f, 1.0f, u);
	chassis_motion(u, other, v);
	CHECK_NEAR(fabsf(v[2]), MECANUM_45_K, TOL);
	CHECK_NEAR(v[0], 0.0f, TOL);
	CHECK_NEAR(v[1], 0.0f, TOL);
}

int main(void) {
	printf("hand %c\n", MECANUM_45_HAND == MECANUM_45_HAND_A ? 'A' : 'B');
	test_geometry_columns_orthogonal();
	test_forward_is_pure_forward();
	test_right_is_pure_sideways();
	test_spin_is_pure_rotation();
	test_translation_magnitude_sqrt2();
	test_yaw_magnitude_k();
	test_wrong_hand_goes_sideways();
	return TEST_RESULT();
}
