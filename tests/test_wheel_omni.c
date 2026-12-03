/*
 * test_wheel_omni.c - todo 8, the WHEELS_OMNI table in darknus_2026_wheels.h
 * against the 45 degree omni kinematics.
 *
 * Geometry (wheel i at angle t_i counter-clockwise from the chassis's right,
 * FR 45, FL 135, BL 225, BR 315; W counter-clockwise; w = W R). An omni wheel
 * drives only along its tangent, so its rim speed is
 *   u_i = forward * cos t_i + left * sin t_i + w
 * The VX column is fed rel_horizontal, which is +left in
 * chassis_motion_control(), hence "left" here.
 * The three columns of that 4x3 matrix G are orthogonal with |column|^2 =
 * 2, 2, 4, so the chassis motion four wheel speeds produce is
 * (G^T u) / (2, 2, 4), and it is a clean motion when G v = u exactly.
 *
 * Wheel order is positional, FR, FL, BL, BR, as in chassis_motion_control().
 */

#include "test.h"
#include "darknus_2026_wheels.h"

#include <math.h>

#ifndef WHEELS_OMNI
#error "build with -DWHEELS_OMNI"
#endif

#define PI_F	3.14159265f
#define TOL		1e-5f

static const float ANGLE_DEG[4] = { 45.0f, 135.0f, 225.0f, 315.0f };
static const float VX[4] = { FR_VX_MULT, FL_VX_MULT, BL_VX_MULT, BR_VX_MULT };
static const float VY[4] = { FR_VY_MULT, FL_VY_MULT, BL_VY_MULT, BR_VY_MULT };
static const float YAW[4] = { FR_YAW_MULT, FL_YAW_MULT, BL_YAW_MULT,
		BR_YAW_MULT };

// row i of G: coefficients of forward, left, w
static void geom_row(int i, float row[3]) {
	float t = ANGLE_DEG[i] * PI_F / 180.0f;
	row[0] = cosf(t);
	row[1] = sinf(t);
	row[2] = 1.0f;
}

// wheel speeds the table gives for one command (horizontal = rel_horizontal)
static void table_mix(float fwd, float hor, float yaw, float u[4]) {
	for (int i = 0; i < 4; i++) {
		u[i] = fwd * VY[i] + hor * VX[i] + yaw * YAW[i];
	}
}

// chassis motion (forward, left, w) four wheel speeds make
static void chassis_motion(const float u[4], float v[3]) {
	static const float NORM[3] = { 2.0f, 2.0f, 4.0f };
	v[0] = v[1] = v[2] = 0.0f;
	for (int i = 0; i < 4; i++) {
		float row[3];
		geom_row(i, row);
		for (int k = 0; k < 3; k++) {
			v[k] += row[k] * u[i] / NORM[k];
		}
	}
}

// largest |G v - u|: 0 when all four wheels agree on the motion v
static float residual(const float u[4], const float v[3]) {
	float worst = 0.0f;
	for (int i = 0; i < 4; i++) {
		float row[3];
		geom_row(i, row);
		float e = row[0] * v[0] + row[1] * v[1] + row[2] * v[2] - u[i];
		worst = fmaxf(worst, fabsf(e));
	}
	return worst;
}

static void test_geometry_columns_orthogonal(void) {
	static const float NORM[3] = { 2.0f, 2.0f, 4.0f };
	float g[3][3] = { { 0 } };
	for (int i = 0; i < 4; i++) {
		float row[3];
		geom_row(i, row);
		for (int a = 0; a < 3; a++) {
			for (int b = 0; b < 3; b++) {
				g[a][b] += row[a] * row[b];
			}
		}
	}
	for (int a = 0; a < 3; a++) {
		for (int b = 0; b < 3; b++) {
			CHECK_NEAR(g[a][b], a == b ? NORM[a] : 0.0f, TOL);
		}
	}
}

// forward command: unit forward speed, nothing else, all wheels agree
static void test_forward_is_pure_forward(void) {
	float u[4], v[3];
	table_mix(1.0f, 0.0f, 0.0f, u);
	chassis_motion(u, v);
	CHECK_NEAR(v[0], 1.0f, TOL);	// sign too: forward, not backward
	CHECK_NEAR(v[1], 0.0f, TOL);
	CHECK_NEAR(v[2], 0.0f, TOL);
	CHECK_NEAR(residual(u, v), 0.0f, TOL);
}

// rel_horizontal is +left, so +1 must move the chassis left at unit speed
static void test_horizontal_is_pure_left(void) {
	float u[4], v[3];
	table_mix(0.0f, 1.0f, 0.0f, u);
	chassis_motion(u, v);
	CHECK_NEAR(v[1], 1.0f, TOL);
	CHECK_NEAR(v[0], 0.0f, TOL);
	CHECK_NEAR(v[2], 0.0f, TOL);
	CHECK_NEAR(residual(u, v), 0.0f, TOL);
}

// +yaw spins counter-clockwise, w = K (one yaw unit = u_max / WHEEL_CIRC)
static void test_spin_is_pure_ccw_rotation(void) {
	float u[4], v[3];
	table_mix(0.0f, 0.0f, 1.0f, u);
	chassis_motion(u, v);
	CHECK_NEAR(v[2], OMNI_K, TOL);
	CHECK_NEAR(v[0], 0.0f, TOL);
	CHECK_NEAR(v[1], 0.0f, TOL);
	CHECK_NEAR(residual(u, v), 0.0f, TOL);
}

// all four wheels drive every translation, each at 1/sqrt(2)
static void test_translation_magnitude(void) {
	for (int i = 0; i < 4; i++) {
		CHECK_NEAR(fabsf(VX[i]), 1.0f / sqrtf(2.0f), TOL);
		CHECK_NEAR(fabsf(VY[i]), 1.0f / sqrtf(2.0f), TOL);
	}
}

// straight-line driving at full command never saturates a wheel
static void test_full_forward_does_not_saturate(void) {
	float u[4];
	table_mix(1.0f, 0.0f, 0.0f, u);
	for (int i = 0; i < 4; i++) {
		CHECK(fabsf(u[i]) < 1.0f);
	}
}

static void test_yaw_magnitude_k(void) {
	for (int i = 0; i < 4; i++) {
		CHECK_NEAR(YAW[i], OMNI_K, TOL);
	}
	CHECK_NEAR(OMNI_K * WHEEL_CIRC / OMNI_R, 1.0f, TOL);
	// tripwire: measured 12 Nov 2026, d = 154 mm, R = 21.8 cm, K ~= 0.451.
	// Update together with OMNI_WHEEL_DIA / OMNI_R if they are re-measured.
	CHECK_NEAR(WHEEL_CIRC, PI_F * 15.4f, 0.01f);
	CHECK_NEAR(OMNI_K, 21.8f / (PI_F * 15.4f), 0.001f);
}

int main(void) {
	printf("omni, K = %.4f\n", (double) OMNI_K);
	test_geometry_columns_orthogonal();
	test_forward_is_pure_forward();
	test_horizontal_is_pure_left();
	test_spin_is_pure_ccw_rotation();
	test_translation_magnitude();
	test_full_forward_does_not_saturate();
	test_yaw_magnitude_k();
	return TEST_RESULT();
}
