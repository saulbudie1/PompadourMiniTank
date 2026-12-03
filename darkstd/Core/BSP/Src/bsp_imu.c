/*
 * bsp_imu.c
 *
 *  Created on: Sep 7, 2021
 *      Author: wx
 */

#include "board_lib.h"
#include "stm32f4xx_hal_spi.h"
#include "spi.h"
#include "i2c.h"
#include "BMI088reg.h"
#include "ist8310_reg.h"
#include "bsp_imu.h"
#include "imu_processing_task.h"
#include "gyro_cal.h"

#ifdef FREERTOS_ENABLED
  #include "cmsis_os.h"  // For FreeRTOS delays
#endif

void MS_Delay(uint32_t ms) {
#ifdef FREERTOS_ENABLED
    osDelay(ms);  // FreeRTOS delay function
#else
    HAL_Delay(ms);  // HAL delay function
#endif
}

#define IMU_HSPI			hspi1
#define IST_I2C				hi2c3
#define BMI_ACCEL_NSS_LOW	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET)
#define BMI_ACCEL_NSS_HIGH	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET)
#define BMI_GYRO_NSS_LOW	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET)
#define BMI_GYRO_NSS_HIGH	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET)
#define ACCEL_MAX_RANGE		32768
#define ACCEL_MAX_GS		6
#define GYRO_MAX_RANGE 		32768
#define GYRO_MAX_W			1000


static uint8_t accel_buff[6];
static uint8_t gyro_buff[6];
static uint8_t temp_buff[3];
static uint8_t ist_read_buffer[6] = { 0 };
static imu_raw_t imu_data;
static uint8_t imu_init_status = 0;
/* gyro_cal_status_t of the power-on gyro calibration, for Live Expressions.
 * GYRO_CAL_NOT_RUN if G_OFFSET_CALI is not defined. */
volatile uint8_t g_gyro_cal_status = GYRO_CAL_NOT_RUN;

/* Finding 8i: the BMI088 reads run in the EXTI data-ready ISR (priority 5).
 * The HAL tick is TIM6 at priority 15, so HAL_GetTick() stands still in there
 * and the timeout in HAL_SPI_TransmitReceive() never fires: a stuck transfer
 * hung the board. imu_spi_txrx() polls SPI1 itself and bounds every wait with
 * the DWT cycle counter, which counts in any context.
 * The bound is per call. The longest call is 6 bytes, about 37 us at
 * 84 MHz / 64 = 1.3125 MHz, so 200 us leaves room for preemption by
 * higher-priority interrupts, and a dead bus costs at most 200 us of each 1 ms
 * gyro data-ready period instead of hanging. */
#define IMU_SPI_TIMEOUT_US	200u

/* BMI088 SPI transfers aborted on IMU_SPI_TIMEOUT_US since boot, for Live
 * Expressions. Should stay 0. */
volatile uint32_t g_imu_spi_timeouts = 0;

/* 0 once flag in IMU_HSPI's SR reads state, 1 if max_cycles have passed since
 * start first. */
static uint8_t imu_spi_wait_flag(uint32_t flag, FlagStatus state, uint32_t start,
		uint32_t max_cycles) {
	while ((__HAL_SPI_GET_FLAG(&IMU_HSPI, flag) ? SET : RESET) != state) {
		if ((uint32_t) (DWT->CYCCNT - start) >= max_cycles) {
			return 1;
		}
	}
	return 0;
}

/* Timeout: drop a half-received byte and any overrun (reading DR then SR),
 * disable the SPI so the next transfer starts clean (imu_spi_txrx() enables
 * it again), count it and free the handle. The caller raises NSS. */
static HAL_StatusTypeDef imu_spi_abort(SPI_HandleTypeDef *hspi) {
	__HAL_SPI_CLEAR_OVRFLAG(hspi);
	__HAL_SPI_DISABLE(hspi);
	g_imu_spi_timeouts++;
	hspi->State = HAL_SPI_STATE_READY;
	__HAL_UNLOCK(hspi);
	return HAL_TIMEOUT;
}

/* HAL_SPI_TransmitReceive(&IMU_HSPI, tx, rx, len, ...) with the waits bounded
 * by IMU_SPI_TIMEOUT_US in total. tx and rx may be the same buffer, which is
 * how HAL_SPI_Receive() sent pData as the dummy bytes. */
static HAL_StatusTypeDef imu_spi_txrx(const uint8_t *tx, uint8_t *rx, uint16_t len) {
	SPI_HandleTypeDef *hspi = &IMU_HSPI;

	/* The bound relies on CYCCNT counting: enable it here, it costs nothing
	 * and nothing else has to have done it first. */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	const uint32_t max_cycles = (SystemCoreClock / 1000000u) * IMU_SPI_TIMEOUT_US;
	const uint32_t start = DWT->CYCCNT;

	if (hspi->State != HAL_SPI_STATE_READY) {
		return HAL_BUSY;
	}
	__HAL_LOCK(hspi);
	hspi->State = HAL_SPI_STATE_BUSY_TX_RX;
	hspi->ErrorCode = HAL_SPI_ERROR_NONE;
	if ((hspi->Instance->CR1 & SPI_CR1_SPE) != SPI_CR1_SPE) {
		__HAL_SPI_ENABLE(hspi);
	}
	for (uint16_t i = 0; i < len; i++) {
		if (imu_spi_wait_flag(SPI_FLAG_TXE, SET, start, max_cycles)) {
			return imu_spi_abort(hspi);
		}
		*(__IO uint8_t *) &hspi->Instance->DR = tx[i];
		if (imu_spi_wait_flag(SPI_FLAG_RXNE, SET, start, max_cycles)) {
			return imu_spi_abort(hspi);
		}
		rx[i] = *(__IO uint8_t *) &hspi->Instance->DR;
	}
	/* As the HAL: the last byte is fully out before the caller raises NSS. */
	if (imu_spi_wait_flag(SPI_FLAG_BSY, RESET, start, max_cycles)) {
		return imu_spi_abort(hspi);
	}
	hspi->State = HAL_SPI_STATE_READY;
	__HAL_UNLOCK(hspi);
	return HAL_OK;
}

/**
 * @brief  fast inverse square-root, to calculate 1/Sqrt(x)
 * @param  x: the number need to be calculated
 * @retval 1/Sqrt(x)
 * @usage  call in imu_ahrs_update() function
 */
float inv_sqrt(float x) {
	float halfx = 0.5f * x;
	float y = x;
	long i = *(long*) &y;

	i = 0x5f3759df - (i >> 1);
	y = *(float*) &i;
	y = y * (1.5f - (halfx * y * y));

	return y;
}

void gyro_write_byte(uint8_t const reg, uint8_t const data) {
	BMI_GYRO_NSS_LOW;
	uint8_t tx, rx;
	tx = reg;
	if (imu_spi_txrx(&tx, &rx, 1) == HAL_OK) {
		tx = data;
		imu_spi_txrx(&tx, &rx, 1);
	}
	BMI_GYRO_NSS_HIGH;
	return;
}

uint8_t gyro_read_byte(uint8_t const reg) {
	BMI_GYRO_NSS_LOW;
	uint8_t rx, tx;
	tx = reg | 0x80;
	if (imu_spi_txrx(&tx, &rx, 1) == HAL_OK) {
		imu_spi_txrx(&rx, &rx, 1);
	}
	BMI_GYRO_NSS_HIGH;
	return rx;
}

/* 0 if read, 1 if a transfer timed out or SPI1 was busy (pData not all read) */
uint8_t gyro_read_bytes(uint8_t const reg, uint8_t *pData, uint8_t len) {
	uint8_t tx, rx;
	HAL_StatusTypeDef status;
	BMI_GYRO_NSS_LOW;
	tx = reg | 0x80;
	status = imu_spi_txrx(&tx, &rx, 1);
	if (status == HAL_OK) {
		status = imu_spi_txrx(pData, pData, len);
	}
	BMI_GYRO_NSS_HIGH;
	return status == HAL_OK ? 0 : 1;
}

uint8_t gyro_read_bytes_DMA(uint8_t const regAddr, uint8_t *pData, uint8_t len) {
	uint8_t tx, rx;
	BMI_GYRO_NSS_LOW;
	tx = regAddr | 0x80;
	if (imu_spi_txrx(&tx, &rx, 1) != HAL_OK) {
		BMI_GYRO_NSS_HIGH;
		return 1;
	}
	uint8_t rx_status = HAL_SPI_TransmitReceive_DMA(&IMU_HSPI, pData, pData, len);
	if (rx_status != HAL_OK) {
		BMI_GYRO_NSS_HIGH;
		return 1;
	}
	return 0;
}

void accel_write_byte(uint8_t const reg, uint8_t const data) {
	uint8_t tx, rx;
	BMI_ACCEL_NSS_LOW;
	tx = reg;
	if (imu_spi_txrx(&tx, &rx, 1) == HAL_OK) {
		tx = data;
		imu_spi_txrx(&tx, &rx, 1);
	}
	BMI_ACCEL_NSS_HIGH;
	return;
}

uint8_t accel_read_byte(uint8_t const reg) {
	uint8_t tx, rx;
	BMI_ACCEL_NSS_LOW;
	tx = reg | 0x80;
	if (imu_spi_txrx(&tx, &rx, 1) == HAL_OK) {
		tx = 0x55;
		if (imu_spi_txrx(&rx, &rx, 1) == HAL_OK) {
			imu_spi_txrx(&rx, &rx, 1);
		}
	}
	BMI_ACCEL_NSS_HIGH;
	return rx;
}

/* 0 if read, 1 if a transfer timed out or SPI1 was busy (pData not all read) */
uint8_t accel_read_bytes(uint8_t reg, uint8_t pData[], uint8_t len) {
	BMI_ACCEL_NSS_LOW;
	uint8_t tx, rx;
	HAL_StatusTypeDef status;
	tx = reg | 0x80;
	status = imu_spi_txrx(&tx, &rx, 1);
	if (status == HAL_OK) {
		status = imu_spi_txrx(&rx, &rx, 1);
	}
	if (status == HAL_OK) {
		status = imu_spi_txrx(pData, pData, len);
	}
	BMI_ACCEL_NSS_HIGH;
	return status == HAL_OK ? 0 : 1;
}

uint8_t accel_read_bytes_DMA(uint8_t const reg, uint8_t *pData, uint8_t len) {
	BMI_ACCEL_NSS_LOW;
	uint8_t tx, rx;
	tx = reg | 0x80;
	if (imu_spi_txrx(&tx, &rx, 1) != HAL_OK || imu_spi_txrx(&rx, &rx, 1) != HAL_OK) {
		BMI_ACCEL_NSS_HIGH;
		return 1;
	}
	uint8_t rx_status = HAL_SPI_TransmitReceive_DMA(&IMU_HSPI, pData, pData, len);
	if (rx_status != HAL_OK) {
		BMI_ACCEL_NSS_HIGH;
		return 1;
	}
	return 0;
}
static int wait_val = 1;
static int wait_second = 1;
uint8_t gyro_init() {
	gyro_write_byte(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
	MS_Delay(2);
	gyro_write_byte(BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE);
	MS_Delay(100);
	int16_t gyro_id = gyro_read_byte(BMI088_GYRO_CHIP_ID);
//	gyro_id = gyro_read_byte(BMI088_GYRO_CHIP_ID);
	if (gyro_id != BMI088_GYRO_CHIP_ID_VALUE) {
		NVIC_SystemReset();
		return 1;
	}
	MS_Delay(2);
	gyro_write_byte(BMI088_GYRO_RANGE, BMI088_GYRO_500);
	MS_Delay(2);
	gyro_write_byte(BMI088_GYRO_BANDWIDTH,
			(BMI088_GYRO_BANDWIDTH_MUST_Set | BMI088_GYRO_1000_116_HZ));
	MS_Delay(2);
	gyro_write_byte(BMI088_GYRO_INT3_INT4_IO_CONF,
			(BMI088_GYRO_INT3_GPIO_HIGH | BMI088_GYRO_INT3_GPIO_PP));
	MS_Delay(2);
	gyro_write_byte(BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3);
	MS_Delay(2);
#ifdef G_X_OFFSET
	imu_data.gx_offset = G_X_OFFSET;
#else
	imu_data.gx_offset = 0;
#endif
#ifdef G_Y_OFFSET
	imu_data.gy_offset = G_Y_OFFSET;
#else
	imu_data.gy_offset = 0;
#endif
#ifdef G_Z_OFFSET
	imu_data.gz_offset = G_Z_OFFSET;
#else
	imu_data.gz_offset = 0;
#endif
	return 0;
	//blah
}

uint8_t accel_init() {
	uint8_t accel_id = accel_read_byte(BMI088_ACC_CHIP_ID);
	MS_Delay(2);
	accel_id = accel_read_byte(BMI088_ACC_CHIP_ID);
	MS_Delay(2);
	accel_write_byte(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
	MS_Delay(10);

	//Attempt to read...twice because once doesn't cause it to initiate
	accel_id = accel_read_byte(BMI088_ACC_CHIP_ID);
	MS_Delay(2);
	accel_id = accel_read_byte(BMI088_ACC_CHIP_ID);
	MS_Delay(2);
	if (accel_id != BMI088_ACC_CHIP_ID_VALUE) {
		//add in an error code for this someday
		return 1;
	}

	accel_write_byte(BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON);
	MS_Delay(2);
	accel_write_byte(BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE);
	MS_Delay(2);

	//set accelerometer to normal from suspend
	accel_write_byte(BMI088_ACC_CONF,
			(BMI088_ACC_NORMAL | BMI088_ACC_100_HZ | BMI088_ACC_CONF_MUST_Set));
	MS_Delay(2);

	accel_write_byte(BMI088_ACC_RANGE, BMI088_ACC_RANGE_6G);
	MS_Delay(2);

	accel_write_byte(BMI088_INT1_IO_CTRL,
			(BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW));
//	MS_Delay(2);
	return 0;
}

//NOT BEING USED CURRENTLY
float get_bmi_temp() {
	//??? which NSS lol
	int16_t temp_int11;
	uint16_t temp_uint11;
	accel_read_bytes(BMI088_TEMP_L, temp_buff, 3);
	temp_uint11 = (temp_buff[1] * 8) + (temp_buff[2] / 32);
	if (temp_uint11 > 1023) {
		temp_int11 = temp_uint11 - 2048;
	} else {
		temp_int11 = temp_uint11;
	}
	float temperature = temp_int11 * 0.125 / temp_buff[1] + 23;
	return temperature;
}

uint8_t mag_read_single_reg(uint8_t reg) {
	uint8_t data = 0;
	HAL_I2C_Mem_Read(&hi2c3, IST8310_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 5);
	return data;
}

void mag_write_single_reg(uint8_t reg, uint8_t data) {
	HAL_I2C_Mem_Write(&hi2c3, IST8310_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 5);
}

void mag_read_multi_reg(uint8_t reg, uint16_t len, uint8_t *data) {
	HAL_I2C_Mem_Read(&hi2c3, IST8310_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT, data, len, 10);
}

void mag_read_multi_reg_dma(uint8_t reg, uint16_t len, uint8_t *data) {
	HAL_I2C_Mem_Read_DMA(&hi2c3, IST8310_ADDRESS << 1, reg,
	I2C_MEMADD_SIZE_8BIT, data, len);
}

void reset_imu_data() {

}

/* Find the gyro offsets: one sample per ms into gyro_cal (utils/gyro_cal.c)
 * until a still window is found or GYRO_CAL_TIMEOUT samples have passed, so
 * it always ends (~0.5 s at rest, ~3 s at most). If it timed out with means
 * over GYRO_CAL_MAX_OFFSET_LSB (moved at boot), the offsets stay 0. The old
 * loop waited for the signed sum of the three axes to drop to 20 LSB, which
 * tests the size of the bias rather than motion: a normal bias hung the boot,
 * and opposite-sign axes could cancel on a moving robot. Result in
 * g_gyro_cal_status. */
void gyro_offset_cali() {
	gyro_cal_t cal;
	int16_t raw[3];
	gyro_cal_status_t status;

	gyro_cal_init(&cal, GYRO_CAL_WINDOW, GYRO_CAL_SPAN_LSB, GYRO_CAL_TIMEOUT);
	gyro_cal_set_max_offset(&cal, GYRO_CAL_MAX_OFFSET_LSB);
	g_gyro_cal_status = GYRO_CAL_RUNNING;
	do {
		gyro_read_bytes(BMI088_GYRO_X_L, gyro_buff, 6);
		raw[0] = (int16_t)(gyro_buff[1] << 8 | gyro_buff[0]);
		raw[1] = (int16_t)(gyro_buff[3] << 8 | gyro_buff[2]);
		raw[2] = (int16_t)(gyro_buff[5] << 8 | gyro_buff[4]);
		status = gyro_cal_step(&cal, raw);
		MS_Delay(1);
	} while (status == GYRO_CAL_RUNNING);

	int16_t offset[3];
	gyro_cal_result(&cal, offset);
	imu_data.gx_offset = offset[0];
	imu_data.gy_offset = offset[1];
	imu_data.gz_offset = offset[2];
	g_gyro_cal_status = status;
}

void imu_init() {
	//trigger NSS low and high for both to initialise both gyro and accel into SPI mode
	BMI_ACCEL_NSS_LOW;
	BMI_GYRO_NSS_LOW;
	MS_Delay(100);
	BMI_ACCEL_NSS_HIGH;
	BMI_GYRO_NSS_HIGH;
	accel_init();
	gyro_init();
	ist8310_init();
	/* G_OFFSET_CALI: measure the offsets now. Otherwise gyro_init() used
	 * G_X/Y/Z_OFFSET (0 for any that is not defined). */
#ifdef G_OFFSET_CALI
#if defined(G_X_OFFSET) || defined(G_Y_OFFSET) || defined(G_Z_OFFSET)
#error "define G_OFFSET_CALI or G_X/Y/Z_OFFSET, not both"
#endif
	gyro_offset_cali();
#endif

}

void imu_start_ints() {
	gyro_write_byte(BMI088_GYRO_CTRL, BMI088_DRDY_ON);
	vTaskDelay(10);
	accel_write_byte(BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT);
	vTaskDelay(10);
	mag_write_single_reg(0x0B, 0x08); //enable drdy pin, pull to low on drdy
	imu_init_status = 1;
}

/* 0 if accel_buff holds a new sample, 1 if the read was aborted */
uint8_t accel_get_data() {
	return accel_read_bytes(BMI088_ACCEL_XOUT_L, accel_buff, 6);
//	if (rx_status == HAL_OK) {
//		spi_rdy = 0;
//		accel_rx = 1;
//	}
	//imu_data.temp = get_bmi_temp();
}

void accel_process_data() {
	int16_t accel_data;
	accel_data = (accel_buff[1] << 8 | accel_buff[0]);

	//convert raw data into m/s^2
	imu_data.accel_data.ax = (float)accel_data * BMI088_ACCEL_6G_SEN;
	accel_data = (accel_buff[3] << 8 | accel_buff[2]);

	//convert raw data into m/s^2
	imu_data.accel_data.ay = (float)accel_data * BMI088_ACCEL_6G_SEN;
	accel_data = (accel_buff[5] << 8 | accel_buff[4]);

	//convert raw data into m/s^2
	imu_data.accel_data.az = (float)accel_data * BMI088_ACCEL_6G_SEN;
	imu_data.accel_data.last_accel_update = HAL_GetTick();

	//send data into the imu processing task
	accel_data_ready(imu_data.accel_data);
}

/* 0 if gyro_buff holds a new sample, 1 if the read was aborted */
uint8_t gyro_get_data() {
	return gyro_read_bytes(BMI088_GYRO_X_L, gyro_buff, 6);
//	if (rx_status == HAL_OK) {
//		spi_rdy = 0;
//		gyro_rx = 1;
//	}
}

void gyro_process_data() {
	/* int32_t: with a calibrated (non-zero) offset an int16_t difference wraps
	 * at full scale, e.g. 32767 - (-20) gave -32749, a full rate the wrong way */
	int32_t gyro_data;
	gyro_data = (int16_t)(gyro_buff[1] << 8 | gyro_buff[0]);
	gyro_data -= imu_data.gx_offset;
	//convert raw data into radians/s
	imu_data.gyro_data.gx = (float)gyro_data * BMI088_GYRO_500_SEN;
	gyro_data = (int16_t)(gyro_buff[3] << 8 | gyro_buff[2]);
	gyro_data -= imu_data.gy_offset;

	//convert raw data into radians/s
	imu_data.gyro_data.gy = (float)gyro_data * BMI088_GYRO_500_SEN;
	gyro_data = (int16_t)(gyro_buff[5] << 8 | gyro_buff[4]);
	gyro_data -= imu_data.gz_offset;

	//convert raw data into radians/s
	imu_data.gyro_data.gz = (float)gyro_data * BMI088_GYRO_500_SEN;
	imu_data.gyro_data.last_gyro_update = HAL_GetTick();
	//send data into the imu processing task
	gyro_data_ready(imu_data.gyro_data);
}

uint8_t ist8310_init() {
	HAL_GPIO_WritePin(IST_RST_GPIO_Port, IST_RST_Pin, GPIO_PIN_RESET);
	MS_Delay(2);
	HAL_GPIO_WritePin(IST_RST_GPIO_Port, IST_RST_Pin, GPIO_PIN_SET);
	MS_Delay(2);

	uint8_t ist_id = mag_read_single_reg(IST8310_WHO_AM_I);
	if (ist_id != IST8310_DEVICE_ID_A) {
		//reset mag values
		imu_data.mag_data.mx = 0;
		imu_data.mag_data.my = 0;
		imu_data.mag_data.mz = 0;
		return 0;
	}
	MS_Delay(2);
	mag_write_single_reg(0x41, 0x09); //average over 2 data
	MS_Delay(2);
	mag_write_single_reg(0x42, 0xC0); //set to C0
	MS_Delay(2);
	mag_write_single_reg(0x0A, 0x0B); //100Hz
	//mag_en_flag = 1;

	return 0;
}

void ist8310_get_data() {
	//fun
	mag_read_multi_reg_dma(IST8310_R_XL, 5, ist_read_buffer);
	imu_data.mag_data.last_mag_update = HAL_GetTick();

}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	if (imu_init_status == 1) {
		if (hspi1.State == HAL_SPI_STATE_READY) {
			/* An aborted read (g_imu_spi_timeouts) left a part-filled
			 * buffer: drop that sample rather than process it. */
			if (GPIO_Pin == GYRO_INT_Pin) {
				if (gyro_get_data() == 0) {
					gyro_process_data();
				}
				//ist8310_get_data();
			}
			if (GPIO_Pin == ACC_INT_Pin) {
				if (accel_get_data() == 0) {
					accel_process_data();
				}
			}
		}
		if (GPIO_Pin == IST_INT_Pin) {
			if (hi2c3.State == HAL_I2C_STATE_READY) {
				ist8310_get_data();
			}
		}
	}
}

/*
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
	if (gyro_rx) {
		BMI_GYRO_NSS_HIGH;
		gyro_process_data();
		gyro_rx = 0;
	} else if (accel_rx) {
		BMI_ACCEL_NSS_HIGH;
		accel_process_data();
		accel_rx = 0;
	}
	spi_rdy = 1;
	spi_timeout = HAL_GetTick();
}
*/

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
	int16_t mag_buffer[3];
	mag_buffer[0] = ist_read_buffer[1] << 8 | ist_read_buffer[0];
	mag_buffer[1] = ist_read_buffer[3] << 8 | ist_read_buffer[2];
	mag_buffer[2] = ist_read_buffer[5] << 8 | ist_read_buffer[4];

	imu_data.mag_data.mx = mag_buffer[0];
	imu_data.mag_data.my = mag_buffer[1];
	imu_data.mag_data.mz = mag_buffer[2];
	mag_data_ready(imu_data.mag_data);
}
