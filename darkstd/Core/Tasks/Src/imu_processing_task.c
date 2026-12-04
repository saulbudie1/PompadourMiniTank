/*
 * imu_processing_task.c
 *
 *  Created on: 9 Jan 2022
 *      Author: wx
 */
#include "board_lib.h"
#include "imu_processing_task.h"
#include "master_task.h"
#include <math.h>

void imu_proc_task_notif();
void imu_processing_task(void *argument);
void init_quaternion(void);
void imu_ahrs_update(void);
void imu_attitude_update(void);

float imu_test[6];
static volatile float q0 = 1.0f;
static volatile float q1 = 0.0f;
static volatile float q2 = 0.0f;
static volatile float q3 = 0.0f;
static volatile float exInt, eyInt, ezInt; /* error integral */
static volatile float gx, gy, gz, ax, ay, az, mx, my, mz;
#define AHRSKp 0.1f                                              /*
 * proportional gain governs rate of
 * convergence to accelerometer/magnetometer
																*/
#define AHRSKi 0.0f                                             /*
 * integral gain governs rate of
 * convergence of gyroscope biases
*/

void quat_startup();

orientation_data_t imu_heading;
static accel_data_t accel_proc_data;
static gyro_data_t gyro_proc_data;
static mag_data_t mag_proc_data;
static uint32_t last_proc_times[2];
static uint8_t update_flag = 0;

#ifdef IMU_GYRO_CORRECTION
/* ---------------------------------------------------------------------------
 * Gyro correction (see IMU GYRO CORRECTION in the robot config):
 *  - learns the gyro bias while the robot is still and subtracts it, so the
 *    heading does not drift;
 *  - lowers the accelerometer's pull on the attitude while the robot drives,
 *    and ignores it during hard acceleration/braking or fast turns, so those
 *    do not tilt the pitch estimate.
 * ------------------------------------------------------------------------- */
gyro_corr_t gyro_corr;
static float gyro_uncorr[3];				// latest gyro reading before bias removal, rad/s
static volatile uint8_t ref_robot_still;	// from the gimbal task: nothing on the robot is moving
static volatile float ref_yaw_enc;			// yaw motor encoder angle, rad
static float lp_rate[3];					// smoothed bias-corrected rate, for the stillness test
static float win_time;						// length of the current still window, s
static float win_gyro[3];					// gyro integrated over the window, rad
static float win_enc0;						// yaw encoder angle at the start of the window, rad
static float corr_uptime;					// time since the filter started, s
static float gyro_corr_update(float ax, float ay, float az, float dt);
#endif

void imu_proc_task_notif() {
	//resets the flags
	update_flag = 0b000;
	BaseType_t xHigherPriorityTaskWoken;
	xHigherPriorityTaskWoken = pdFALSE;
	vTaskNotifyGiveFromISR(imu_processing_task_handle, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken)
}

void gyro_data_ready(gyro_data_t gyro_data) {
#if IMU_ORIENTATION == 2
	//flip roll with yaw
	gyro_proc_data.gx = gyro_data.gz;
	gyro_proc_data.gy = gyro_data.gy;
	gyro_proc_data.gz = -gyro_data.gx;
#elif IMU_ORIENTATION == 3
	//flip roll with yaw
	gyro_proc_data.gx = gyro_data.gx;
	gyro_proc_data.gy = gyro_data.gz;
	gyro_proc_data.gz = gyro_data.gy;
#elif IMU_ORIENTATION == 4
	//
	gyro_proc_data.gx = gyro_data.gz;
	gyro_proc_data.gy = gyro_data.gx;
	gyro_proc_data.gz = gyro_data.gy;
#elif IMU_ORIENTATION == 5
	//
	gyro_proc_data.gx = gyro_data.gz;
	gyro_proc_data.gy = gyro_data.gx;
	gyro_proc_data.gz = gyro_data.gy;

#elif IMU_ORIENTATION == 7
	gyro_proc_data.gx = -gyro_data.gy; //flip neg as needed
	gyro_proc_data.gy = gyro_data.gx;
	gyro_proc_data.gz = gyro_data.gz;

#else
	gyro_proc_data.gx = gyro_data.gx;
	gyro_proc_data.gy = gyro_data.gy;
	gyro_proc_data.gz = gyro_data.gz;
#endif

#ifdef IMU_GYRO_CORRECTION
	// keep the uncorrected reading for the bias estimate, then remove the bias
	gyro_uncorr[0] = gyro_proc_data.gx;
	gyro_uncorr[1] = gyro_proc_data.gy;
	gyro_uncorr[2] = gyro_proc_data.gz;
	gyro_proc_data.gx -= gyro_corr.bias[0];
	gyro_proc_data.gy -= gyro_corr.bias[1];
	gyro_proc_data.gz -= gyro_corr.bias[2];
#endif

	// raw gyro, rad/s
	imu_heading.gyro_raw_roll = gyro_proc_data.gx * IMU_ROLL_INVERT;
	imu_heading.gyro_raw_pitch = -gyro_proc_data.gy * IMU_PITCH_INVERT;
	imu_heading.gyro_raw_yaw = -gyro_proc_data.gz * IMU_YAW_INVERT;

	gyro_proc_data.last_gyro_update = gyro_data.last_gyro_update;
	imu_test[3] = gyro_data.gx;
	imu_test[4] = gyro_data.gy;
	imu_test[5] = gyro_data.gz;
	update_flag |= 1; //sets bit 0 to true
	//only allows task to be run when all the data is new
	if (update_flag == 0b111|| update_flag == 0b011) {
		imu_proc_task_notif();
	}
}

void accel_data_ready(accel_data_t accel_data) {
#if IMU_ORIENTATION == 2
		accel_proc_data.ax = accel_data.az;
		accel_proc_data.ay = accel_data.ay;
		accel_proc_data.az = -accel_data.ax;
#elif IMU_ORIENTATION == 3
		accel_proc_data.ax = accel_data.ax;
		accel_proc_data.ay = accel_data.az;
		accel_proc_data.az = accel_data.ay;
#elif IMU_ORIENTATION == 4
		accel_proc_data.ax = accel_data.az;
		accel_proc_data.ay = accel_data.ax;
		accel_proc_data.az = accel_data.ay;
#elif IMU_ORIENTATION == 5
		accel_proc_data.ax = accel_data.az;
		accel_proc_data.ay = accel_data.ax;
		accel_proc_data.az = accel_data.ay;
#elif IMU_ORIENTATION == 7
        accel_proc_data.ax = -accel_data.ay; //flip neg as needed
        accel_proc_data.ay = accel_data.ax;
        accel_proc_data.az = accel_data.az;
#else
		accel_proc_data.ax = accel_data.ax;
		accel_proc_data.ay = accel_data.ay;
		accel_proc_data.az = accel_data.az;

#endif
#ifdef ZERO_ROLL
	accel_proc_data.ay = 0;
#endif
	accel_proc_data.last_accel_update = accel_data.last_accel_update;
	imu_test[0] = accel_data.ax;
	imu_test[1] = accel_data.ay;
	imu_test[2] = accel_data.az;
	update_flag |= 1 << 1; //sets bit 1 to true
	//only allows task to be run when accel and gyro data are new
	if (update_flag == 0b111 || update_flag == 0b011) {
		imu_proc_task_notif();
	}
}

void mag_data_ready(mag_data_t mag_data) {
	mag_proc_data.mx = mag_data.mx;
	mag_proc_data.my = mag_data.my;
	mag_proc_data.mz = mag_data.mz;
	mag_proc_data.last_mag_update = mag_data.last_mag_update;

	update_flag |= 1 << 2;
	if (update_flag == 0b111) {
		//disabled as magnetometer data is not used
		//imu_proc_task_notif();
	}
}

void imu_processing_task(void *argument) {
	imu_start_ints();
	init_quaternion();
	/* Start both timestamps at "now" so the first imu_ahrs_update() gets a
	 * sensible time step instead of the whole time since power-on. */
	last_proc_times[0] = get_microseconds();
	last_proc_times[1] = last_proc_times[0];
	ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	imu_ahrs_update();
	imu_attitude_update();
//	quat_startup();
	while (1) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		imu_ahrs_update();
		imu_attitude_update();
	}
}

void init_quaternion(void) {
	int16_t hx, hy; //hz;

	hx = mag_proc_data.mx;
	hy = mag_proc_data.my;
//	hz = mag_proc_data.mz;

#ifdef BOARD_DOWN
	if (hx < 0 && hy < 0)
	{
		if (fabs(hx / hy) >= 1)
		{
			q0 = -0.005;
			q1 = -0.199;
			q2 = 0.979;
			q3 = -0.0089;
		}
		else
		{
			q0 = -0.008;
			q1 = -0.555;
			q2 = 0.83;
			q3 = -0.002;
		}

	}
	else if (hx < 0 && hy > 0)
	{
		if (fabs(hx / hy)>=1)
		{
			q0 = 0.005;
			q1 = -0.199;
			q2 = -0.978;
			q3 = 0.012;
		}
		else
		{
			q0 = 0.005;
			q1 = -0.553;
			q2 = -0.83;
			q3 = -0.0023;
		}

	}
	else if (hx > 0 && hy > 0)
	{
		if (fabs(hx / hy) >= 1)
		{
			q0 = 0.0012;
			q1 = -0.978;
			q2 = -0.199;
			q3 = -0.005;
		}
		else
		{
			q0 = 0.0023;
			q1 = -0.83;
			q2 = -0.553;
			q3 = 0.0023;
		}

	}
	else if (hx > 0 && hy < 0)
	{
		if (fabs(hx / hy) >= 1)
		{
			q0 = 0.0025;
			q1 = 0.978;
			q2 = -0.199;
			q3 = 0.008;
		}
		else
		{
			q0 = 0.0025;
			q1 = 0.83;
			q2 = -0.56;
			q3 = 0.0045;
		}
	}
	#else
	if (hx < 0 && hy < 0) {
		if (fabs(hx / hy) >= 1) {
			q0 = 0.195;
			q1 = -0.015;
			q2 = 0.0043;
			q3 = 0.979;
		} else {
			q0 = 0.555;
			q1 = -0.015;
			q2 = 0.006;
			q3 = 0.829;
		}

	} else if (hx < 0 && hy > 0) {
		if (fabs(hx / hy) >= 1) {
			q0 = -0.193;
			q1 = -0.009;
			q2 = -0.006;
			q3 = 0.979;
		} else {
			q0 = -0.552;
			q1 = -0.0048;
			q2 = -0.0115;
			q3 = 0.8313;
		}

	} else if (hx > 0 && hy > 0) {
		if (fabs(hx / hy) >= 1) {
			q0 = -0.9785;
			q1 = 0.008;
			q2 = -0.02;
			q3 = 0.195;
		} else {
			q0 = -0.9828;
			q1 = 0.002;
			q2 = -0.0167;
			q3 = 0.5557;
		}

	} else if (hx > 0 && hy < 0) {
		if (fabs(hx / hy) >= 1) {
			q0 = -0.979;
			q1 = 0.0116;
			q2 = -0.0167;
			q3 = -0.195;
		} else {
			q0 = -0.83;
			q1 = 0.014;
			q2 = -0.012;
			q3 = -0.556;
		}
	}
#endif
}

void quat_startup() {
	float norm;
	float hx, hy, hz, bx, bz;
	float vx, vy, vz, wx, wy, wz;
	float ex, ey, ez;
	float tempq0, tempq1, tempq2, tempq3;

	float q0q0 = q0 * q0;
	float q0q1 = q0 * q1;
	float q0q2 = q0 * q2;
	float q0q3 = q0 * q3;
	float q1q1 = q1 * q1;
	float q1q2 = q1 * q2;
	float q1q3 = q1 * q3;
	float q2q2 = q2 * q2;
	float q2q3 = q2 * q3;
	float q3q3 = q3 * q3;

	gx = gyro_proc_data.gx;
	gy = gyro_proc_data.gy;
	gz = gyro_proc_data.gz;
	ax = accel_proc_data.ax;
	ay = accel_proc_data.ay;
	az = accel_proc_data.az;
	mx = mag_proc_data.mx;
	my = mag_proc_data.my;
	mz = mag_proc_data.mz;

	last_proc_times[0] = get_microseconds(); //us
	last_proc_times[1] = last_proc_times[0];

	/* Fast inverse square-root */
	norm = inv_sqrt(ax * ax + ay * ay + az * az);
	ax = ax * norm;
	ay = ay * norm;
	az = az * norm;

#ifdef IST8310
		mx = mag_proc_data.mx;
		my = mag_proc_data.my;
		mz = mag_proc_data.mz;
		norm = inv_sqrt(mx*mx + my*my + mz*mz);
		mx = mx * norm;
		my = my * norm;
		mz = mz * norm;
	#else
	mx = 0;
	my = 0;
	mz = 0;
#endif
	/* compute reference direction of flux */
	hx = 2.0f * mx * (0.5f - q2q2 - q3q3) + 2.0f * my * (q1q2 - q0q3) + 2.0f * mz * (q1q3 + q0q2);
	hy = 2.0f * mx * (q1q2 + q0q3) + 2.0f * my * (0.5f - q1q1 - q3q3) + 2.0f * mz * (q2q3 - q0q1);
	hz = 2.0f * mx * (q1q3 - q0q2) + 2.0f * my * (q2q3 + q0q1) + 2.0f * mz * (0.5f - q1q1 - q2q2);
	bx = sqrt((hx * hx) + (hy * hy));
	bz = hz;

	/* estimated direction of gravity and flux (v and w) */
	vx = 2.0f * (q1q3 - q0q2);
	vy = 2.0f * (q0q1 + q2q3);
	vz = q0q0 - q1q1 - q2q2 + q3q3;
	wx = 2.0f * bx * (0.5f - q2q2 - q3q3) + 2.0f * bz * (q1q3 - q0q2);
	wy = 2.0f * bx * (q1q2 - q0q3) + 2.0f * bz * (q0q1 + q2q3);
	wz = 2.0f * bx * (q0q2 + q1q3) + 2.0f * bz * (0.5f - q1q1 - q2q2);

	/*
	 * error is sum of cross product between reference direction
	 * of fields and direction measured by sensors
	 */
	ex = (ay * vz - az * vy) + (my * wz - mz * wy);
	ey = (az * vx - ax * vz) + (mz * wx - mx * wz);
	ez = (ax * vy - ay * vx) + (mx * wy - my * wx);

	/* PI */
	if (ex != 0.0f && ey != 0.0f && ez != 0.0f) {

		gx = 1*ex;
		gy = 1*ey;
		gz = 1*ez ;
	}

	tempq0 = q0 + (-q1 * gx - q2 * gy - q3 * gz) * 1;
	tempq1 = q1 + (q0 * gx + q2 * gz - q3 * gy) * 1;
	tempq2 = q2 + (q0 * gy - q1 * gz + q3 * gx) * 1;
	tempq3 = q3 + (q0 * gz + q1 * gy - q2 * gx) * 1;

	/* normalise quaternion */
	norm = inv_sqrt(tempq0 * tempq0 + tempq1 * tempq1 + tempq2 * tempq2 + tempq3 * tempq3);
	q0 = tempq0 * norm;
	q1 = tempq1 * norm;
	q2 = tempq2 * norm;
	q3 = tempq3 * norm;
}

void imu_ahrs_update(void) {
	float norm;
	float hx, hy, hz, bx, bz;
	float vx, vy, vz, wx, wy, wz;
	float ex, ey, ez, halfT;
	float tempq0, tempq1, tempq2, tempq3;

	float q0q0 = q0 * q0;
	float q0q1 = q0 * q1;
	float q0q2 = q0 * q2;
	float q0q3 = q0 * q3;
	float q1q1 = q1 * q1;
	float q1q2 = q1 * q2;
	float q1q3 = q1 * q3;
	float q2q2 = q2 * q2;
	float q2q3 = q2 * q3;
	float q3q3 = q3 * q3;

	gx = gyro_proc_data.gx;
	gy = gyro_proc_data.gy;
	gz = gyro_proc_data.gz;
	ax = accel_proc_data.ax;
	ay = accel_proc_data.ay;
	az = accel_proc_data.az;
	mx = mag_proc_data.mx;
	my = mag_proc_data.my;
	mz = mag_proc_data.mz;

	/* The time step must come from the microsecond timer, not HAL_GetTick():
	 * the IMU updates about every 1 ms, so a 1 ms clock often gives a time
	 * step of 0 and that reading's rotation is lost. */
	last_proc_times[0] = get_microseconds(); //us
	halfT = ((float) (last_proc_times[0] - last_proc_times[1]) / 2000000.0f);
	last_proc_times[1] = last_proc_times[0];

#ifdef IMU_GYRO_CORRECTION
	/* After a debugger pause (or any stall) this gap is seconds long, and
	 * integrating one gyro reading over it throws the attitude off by
	 * several degrees. Use a normal 1 ms step for that one update instead. */
	if (halfT > 0.01f) {
		halfT = 0.0005f;
	}
	// learn the gyro bias and decide how far to trust the accelerometer
	float acc_weight = gyro_corr_update(ax, ay, az, 2.0f * halfT);
#else
	float acc_weight = 1.0f;
#endif

	/* Fast inverse square-root */
	norm = inv_sqrt(ax * ax + ay * ay + az * az);
	ax = ax * norm;
	ay = ay * norm;
	az = az * norm;

#ifdef IST8310
		norm = inv_sqrt(mx*mx + my*my + mz*mz);
		mx = mx * norm;
		my = my * norm;
		mz = mz * norm;
	#else
	mx = 0;
	my = 0;
	mz = 0;
#endif
	/* compute reference direction of flux */
	hx = 2.0f * mx * (0.5f - q2q2 - q3q3) + 2.0f * my * (q1q2 - q0q3) + 2.0f * mz * (q1q3 + q0q2);
	hy = 2.0f * mx * (q1q2 + q0q3) + 2.0f * my * (0.5f - q1q1 - q3q3) + 2.0f * mz * (q2q3 - q0q1);
	hz = 2.0f * mx * (q1q3 - q0q2) + 2.0f * my * (q2q3 + q0q1) + 2.0f * mz * (0.5f - q1q1 - q2q2);
	bx = sqrt((hx * hx) + (hy * hy));
	bz = hz;

	/* estimated direction of gravity and flux (v and w) */
	vx = 2.0f * (q1q3 - q0q2);
	vy = 2.0f * (q0q1 + q2q3);
	vz = q0q0 - q1q1 - q2q2 + q3q3;
	wx = 2.0f * bx * (0.5f - q2q2 - q3q3) + 2.0f * bz * (q1q3 - q0q2);
	wy = 2.0f * bx * (q1q2 - q0q3) + 2.0f * bz * (q0q1 + q2q3);
	wz = 2.0f * bx * (q0q2 + q1q3) + 2.0f * bz * (0.5f - q1q1 - q2q2);

	/*
	 * error is sum of cross product between reference direction
	 * of fields and direction measured by sensors
	 */
	ex = (ay * vz - az * vy) + (my * wz - mz * wy);
	ey = (az * vx - ax * vz) + (mz * wx - mx * wz);
	ez = (ax * vy - ay * vx) + (mx * wy - my * wx);

	/* PI */
	if (ex != 0.0f && ey != 0.0f && ez != 0.0f) {
		exInt = exInt + ex * AHRSKi * halfT;
		eyInt = eyInt + ey * AHRSKi * halfT;
		ezInt = ezInt + ez * AHRSKi * halfT;

		gx = gx + AHRSKp * acc_weight * ex + exInt;
		gy = gy + AHRSKp * acc_weight * ey + eyInt;
		gz = gz + AHRSKp * acc_weight * ez + ezInt;
	}

	tempq0 = q0 + (-q1 * gx - q2 * gy - q3 * gz) * halfT;
	tempq1 = q1 + (q0 * gx + q2 * gz - q3 * gy) * halfT;
	tempq2 = q2 + (q0 * gy - q1 * gz + q3 * gx) * halfT;
	tempq3 = q3 + (q0 * gz + q1 * gy - q2 * gx) * halfT;

	/* normalise quaternion */
	norm = inv_sqrt(tempq0 * tempq0 + tempq1 * tempq1 + tempq2 * tempq2 + tempq3 * tempq3);
	q0 = tempq0 * norm;
	q1 = tempq1 * norm;
	q2 = tempq2 * norm;
	q3 = tempq3 * norm;
}

void imu_attitude_update(void) {
//	if (IMU_ORIENTATION == 0 || IMU_ORIENTATION == 2) {
#if IMU_ORIENTATION == 5
	/* yaw    -pi----pi */
	imu_heading.yaw = -atan2(2 * q1 * q2 + 2 * q0 * q3,
			-2 * q2 * q2 - 2 * q3 * q3 + 1) * IMU_YAW_INVERT;
	/* pitch  -pi/2----pi/2 */
	imu_heading.rol = -asin(-2 * q1 * q3 + 2 * q0 * q2) * IMU_ROLL_INVERT;
	/* roll   -pi----pi  */
	imu_heading.pit = atan2(2 * q2 * q3 + 2 * q0 * q1,
			-2 * q1 * q1 - 2 * q2 * q2 + 1) * IMU_PITCH_INVERT;
#else
		/* yaw    -pi----pi */
		imu_heading.yaw = -atan2(2 * q1 * q2 + 2 * q0 * q3,
				-2 * q2 * q2 - 2 * q3 * q3 + 1) * IMU_YAW_INVERT;
		/* pitch  -pi/2----pi/2 */
		imu_heading.pit = -asin(-2 * q1 * q3 + 2 * q0 * q2) * IMU_PITCH_INVERT;
		/* roll   -pi----pi  */
		imu_heading.rol = atan2(2 * q2 * q3 + 2 * q0 * q1,
				-2 * q1 * q1 - 2 * q2 * q2 + 1) * IMU_ROLL_INVERT;
#endif
//	} else {
//		//flip pitch and roll when board is rotated 90 degrees
//		/* yaw    -pi----pi */
//		imu_heading.yaw = -atan2(2 * q1 * q2 + 2 * q0 * q3,
//				-2 * q2 * q2 - 2 * q3 * q3 + 1) * IMU_YAW_INVERT;
//		/* roll   -pi----pi  */
//		imu_heading.pit = atan2(2 * q2 * q3 + 2 * q0 * q1,
//				-2 * q1 * q1 - 2 * q2 * q2 + 1) * IMU_PITCH_INVERT;
//		/* pitch  -pi/2----pi/2 */
//		imu_heading.rol = -asin(-2 * q1 * q3 + 2 * q0 * q2) * IMU_ROLL_INVERT;
//
//	}
}

#ifdef IMU_GYRO_CORRECTION
static float corr_wrap_pi(float a) {
	while (a > PI) {
		a -= 2.0f * PI;
	}
	while (a < -PI) {
		a += 2.0f * PI;
	}
	return a;
}

void imu_set_motion_ref(uint8_t robot_still, float yaw_enc_ang) {
	ref_robot_still = robot_still;
	ref_yaw_enc = yaw_enc_ang;
}

/* Learn the gyro bias while the robot is still, and return how far to trust
 * the accelerometer this update (multiplies AHRSKp).
 * ax, ay, az: accelerometer, m/s^2 (before normalising). dt: time step, s. */
static float gyro_corr_update(float ax, float ay, float az, float dt) {
	if (dt <= 0.0f || dt > 0.05f) {
		return 1.0f;	// first update or a stall: no usable time step
	}
	corr_uptime += dt;

	// bias-corrected turn rate, smoothed so sensor noise does not break the stillness test
	float k_lp = dt / (IMU_STILL_LPF_S + dt);
	float rate_sq = 0.0f;
	for (uint8_t i = 0; i < 3; i++) {
		lp_rate[i] += k_lp * ((gyro_uncorr[i] - gyro_corr.bias[i]) - lp_rate[i]);
		rate_sq += lp_rate[i] * lp_rate[i];
	}
	float rate = sqrtf(rate_sq);
	float acc_dev = fabsf(sqrtf(ax * ax + ay * ay + az * az) - IMU_GRAVITY) / IMU_GRAVITY;

	float still_rate = gyro_corr.calibrated ? IMU_STILL_RATE : IMU_STILL_RATE_UNCAL;
	uint8_t still = ref_robot_still && (rate < still_rate) && (acc_dev < IMU_STILL_ACC_TOL);
	gyro_corr.still = still;

	if (!still) {
		win_time = 0.0f;	// anything moved: start a fresh window next time
	} else {
		if (win_time == 0.0f) {
			win_enc0 = ref_yaw_enc;
			win_gyro[0] = win_gyro[1] = win_gyro[2] = 0.0f;
		}
		win_time += dt;
		for (uint8_t i = 0; i < 3; i++) {
			win_gyro[i] += gyro_uncorr[i] * dt;
		}
		if (win_time >= IMU_BIAS_WINDOW_S) {
			/* True rates over the window. Roll and pitch: the gimbal is not
			 * moving, so 0. Yaw: the yaw loop may be turning the gimbal slowly
			 * to follow drift, so take the true rate from the yaw encoder
			 * (valid because the chassis is still). */
			float true_rate[3] = {0.0f, 0.0f, 0.0f};
			true_rate[2] = IMU_YAW_ENC_DIR * corr_wrap_pi(ref_yaw_enc - win_enc0) / win_time;

			// first window sets the bias; later ones blend in slowly (warm-up drift)
			float k = gyro_corr.calibrated ? (win_time / IMU_BIAS_TAU_S) : 1.0f;
			if (k > 1.0f) {
				k = 1.0f;
			}
			for (uint8_t i = 0; i < 3; i++) {
				float sample = win_gyro[i] / win_time - true_rate[i];
				gyro_corr.bias[i] += k * (sample - gyro_corr.bias[i]);
			}
			gyro_corr.calibrated = 1;
			gyro_corr.windows++;
			win_time = 0.0f;
		}
	}

	/* Accelerometer trust. It only measures "down" when nothing is
	 * accelerating, so: full when still, a little while driving, none during
	 * hard acceleration/braking or fast turns. Boosted at start-up so the
	 * attitude settles quickly from wherever the gimbal is resting. */
	float w;
	if (acc_dev > IMU_ACC_REJECT_TOL || rate > IMU_ACC_REJECT_RATE) {
		w = 0.0f;
	} else if (!ref_robot_still) {
		w = IMU_ACC_MOVING_WEIGHT;
	} else {
		w = 1.0f;
	}
	if (corr_uptime < IMU_STARTUP_S && w > 0.0f) {
		w = IMU_STARTUP_ACC_WEIGHT;
	}
	gyro_corr.accel_weight = w;
	return w;
}
#endif
