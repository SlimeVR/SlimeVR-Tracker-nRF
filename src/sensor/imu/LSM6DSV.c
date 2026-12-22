#include <math.h>

#include <zephyr/logging/log.h>
#include <hal/nrf_gpio.h>

#include "LSM6DSV.h"
#include "sensor/sensor_none.h"

#define PACKET_SIZE 7

// TODO: shared with LSM
float accel_sensitivity = 16.0f / 32768.0f; // Default 16G (FS = ±16 g: 0.488 mg/LSB)
float gyro_sensitivity = 0.070f; // Default 2000dps (FS = ±2000 dps: 70 mdps/LSB)

static const uint16_t accel_ranges[] = {16, 8, 4, 2, 0};
static const uint8_t accel_fss[] = {FS_XL_16G, FS_XL_8G, FS_XL_4G, FS_XL_2G};
static const uint16_t gyro_ranges[] = {4000, 2000, 1000, 500, 250, 125, 0};
static const uint8_t gyro_fss[] = {FS_G_4000DPS, FS_G_2000DPS, FS_G_1000DPS, FS_G_500DPS, FS_G_250DPS, FS_G_125DPS};

static uint8_t accel_fs = FS_XL_16G;
static uint8_t gyro_fs = FS_G_2000DPS;

static const uint16_t intervals[] = {1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 4096, 0};
static const uint8_t odrs[] = {ODR_7_68kHz, ODR_3_84kHz, ODR_1_92kHz, ODR_960Hz, ODR_480Hz, ODR_240Hz, ODR_120Hz, ODR_60Hz, ODR_30Hz, ODR_15Hz, ODR_7_5Hz, ODR_1_875Hz};

// TODO: shared with LSM
uint8_t last_accel_mode = 0xff;
uint8_t last_gyro_mode = 0xff;
uint8_t last_accel_odr = 0xff;
uint8_t last_gyro_odr = 0xff;

static float freq_scale = 1; // ODR is scaled by INTERNAL_FREQ_FINE

static const sensor_mag_t *ext_mag = NULL; // set when the sensor hub reads the magnetometer continuously
#define EXT_MAG_TAG (0x0E << 3) // same tag the FIFO uses for sensor hub slave 0 data

LOG_MODULE_REGISTER(LSM6DSV, LOG_LEVEL_DBG);

int lsm_init(float clock_rate, float accel_time, float gyro_time, float *accel_actual_time, float *gyro_actual_time)
{
	// setup interface for SPI
	sensor_interface_spi_configure(SENSOR_INTERFACE_DEV_IMU, MHZ(10), 0);
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL6, gyro_fs); // set gyro FS
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL8, accel_fs); // set accel FS
	if (err)
		LOG_ERR("Communication error");
	last_accel_odr = 0xff; // reset last odr
	last_gyro_odr = 0xff; // reset last odr
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_IF_CFG, 0x18); // INT H_LACTIVE active low, PP_OD open-drain
	int8_t internal_freq_fine;
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_INTERNAL_FREQ_FINE, &internal_freq_fine); // affects ODR
	freq_scale = 1.0f + 0.0013f * (float)internal_freq_fine;
	err |= lsm_update_odr(accel_time, gyro_time, accel_actual_time, gyro_actual_time);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL4, 0x06); // enable Continuous mode
	if (err)
		LOG_ERR("Communication error");
	return (err < 0 ? err : 0);
}

void lsm_shutdown(void)
{
	last_accel_odr = 0xff; // reset last odr
	last_gyro_odr = 0xff; // reset last odr
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL3, 0x01); // SW_RESET
	if (err)
		LOG_ERR("Communication error");
	// TODO : Correctly wait for the reset to finish
	k_msleep(1);
}

void lsm_update_fs(float accel_range, float gyro_range, float *accel_actual_range, float *gyro_actual_range)
{
	if (accel_range < 0)
		accel_range = 0;

	if (gyro_range < 0)
		gyro_range = 0;

	for (int i = 1; i < ARRAY_SIZE(accel_ranges); i++)
	{
		if (accel_range <= accel_ranges[i])
			continue;
		accel_fs = accel_fss[i - 1];
		accel_range = accel_ranges[i - 1];
		break;
	}

	for (int i = 1; i < ARRAY_SIZE(gyro_ranges); i++)
	{
		if (gyro_range <= gyro_ranges[i])
			continue;
		gyro_fs = gyro_fss[i - 1];
		gyro_range = gyro_ranges[i - 1];
		break;
	}

	accel_sensitivity = accel_range / 32768.0f;
	gyro_sensitivity = 35.0f * gyro_range / 1000000.0f;

	*accel_actual_range = accel_range;
	*gyro_actual_range = gyro_range;
}

int lsm_update_odr(float accel_time, float gyro_time, float *accel_actual_time, float *gyro_actual_time)
{
	int interval;
	uint8_t OP_MODE_XL;
	uint8_t OP_MODE_G;
	uint8_t ODR_XL = 0;
	uint8_t ODR_G = 0;

	// Calculate accel
	if (accel_time <= 0 || accel_time == INFINITY) // off, standby interpreted as off
	{
		OP_MODE_XL = OP_MODE_XL_HP;
		ODR_XL = ODR_OFF;
		accel_time = 0; // off
	}
	else
	{
		OP_MODE_XL = OP_MODE_XL_HP;
		interval = accel_time * freq_scale * 7680; // scale by internal freq adjustment
		for (int i = 1; i < ARRAY_SIZE(intervals); i++)
		{
			if (intervals[i] && interval >= intervals[i])
				continue;
			ODR_XL = odrs[i - 1];
			accel_time = intervals[i - 1] / 7680.0f;
			break;
		}
	}
	accel_time /= freq_scale; // scale by internal freq adjustment

	// Calculate gyro
	if (gyro_time <= 0) // off
	{
		OP_MODE_G = OP_MODE_G_HP;
		ODR_G = ODR_OFF;
		gyro_time = 0; // off
	}
	else if (gyro_time == INFINITY) // sleep
	{
		OP_MODE_G = OP_MODE_G_SLEEP;
		ODR_G = last_gyro_odr; // using last ODR
		gyro_time = 0; // off
	}
	else
	{
		OP_MODE_G = OP_MODE_G_HP;
		interval = gyro_time * freq_scale * 7680; // scale by internal freq adjustment
		for (int i = 1; i < ARRAY_SIZE(intervals); i++)
		{
			if (intervals[i] && interval >= intervals[i])
				continue;
			ODR_G = odrs[i - 1];
			gyro_time = intervals[i - 1] / 7680.0f;
			break;
		}
	}
	gyro_time /= freq_scale; // scale by internal freq adjustment

	if (last_accel_mode == OP_MODE_XL && last_gyro_mode == OP_MODE_G && last_accel_odr == ODR_XL && last_gyro_odr == ODR_G) // if both were already configured
		return 1;

	last_accel_mode = OP_MODE_XL;
	last_gyro_mode = OP_MODE_G;
	last_accel_odr = ODR_XL;
	last_gyro_odr = ODR_G;

	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, OP_MODE_XL << 4 | ODR_XL); // set accel ODR and mode
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL2, OP_MODE_G << 4 | ODR_G); // set gyro ODR and mode

	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_CTRL3, ODR_XL | (ODR_G << 4)); // set accel and gyro batch rate
	if (err)
		LOG_ERR("Communication error");

	*accel_actual_time = accel_time;
	*gyro_actual_time = gyro_time;

	return 0;
}

uint16_t lsm_data_read(uint8_t *data, uint16_t len)
{
	uint8_t rawCount[2] = {0};
	int err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_STATUS1, &rawCount[0], 2);

	uint16_t count = (uint16_t)((rawCount[1] & 3) << 8 | rawCount[0]); // Turn the 16 bits into a unsigned 16-bit value. Only LSB on FIFO_STATUS2 is used, but we mask 2nd bit too // TODO: might be 3 bits not 2

	const uint16_t limit = len / PACKET_SIZE;
	if (count > limit)
	{
		LOG_WRN("FIFO read buffer limit reached, %d packets dropped", count - limit);
		count = limit;
	}

	err |= ssi_burst_read_interval(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FIFO_DATA_OUT_TAG, data, count * PACKET_SIZE, PACKET_SIZE);

	if (ext_mag && count > 0 && count < limit) // only together with IMU data, so the caller still notices when the FIFO stops
	{
		// sensor hub keeps the latest magnetometer burst in SENSOR_HUB_x, add it as an extra entry (unchanged data is dropped by the caller)
		uint8_t *entry = &data[count * PACKET_SIZE];
		entry[0] = EXT_MAG_TAG;
		err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x40); // switch to sensor hub registers
		err |= ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SENSOR_HUB_1 + ext_mag->ext_dummy_bytes, &entry[1], ext_mag->ext_burst);
		err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00); // switch to normal registers
		count++;
	}

	if (err)
		LOG_ERR("Communication error");

	return count;
}

sensor_data_attrs_t lsm_data_process(uint16_t index, uint8_t *data, float a[3], float g[3], float m[3])
{
	index *= PACKET_SIZE;
	switch (data[index] >> 3)
	{
	case 0x02: // Accelerometer NC (Accelerometer uncompressed data)
		for (int i = 0; i < 3; i++) // x, y, z
		{
			a[i] = (int16_t)((((uint16_t)data[index + 2 + (i * 2)]) << 8) | data[index + 1 + (i * 2)]);
			a[i] *= accel_sensitivity;
		}
		return DATA_VALID_ACCEL;
	case 0x01: // Gyroscope NC (Gyroscope uncompressed data)
		for (int i = 0; i < 3; i++) // x, y, z
		{
			g[i] = (int16_t)((((uint16_t)data[index + 2 + (i * 2)]) << 8) | data[index + 1 + (i * 2)]);
			g[i] *= gyro_sensitivity;

		}
		return DATA_VALID_GYRO;
	case EXT_MAG_TAG >> 3: // magnetometer data from sensor hub
		if (ext_mag)
		{
			ext_mag->mag_process(&data[index + 1], m);
			return DATA_VALID_MAG | DATA_OUTSIDE_FIFO;
		}
		return DATA_OUTSIDE_FIFO;
	default:
	}
	// TODO: need to skip invalid data
	return DATA_INVALID;
}

void lsm_accel_read(float a[3])
{
	uint8_t rawAccel[6];
	int err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_OUTX_L_A, &rawAccel[0], 6);
	if (err)
		LOG_ERR("Communication error");
	for (int i = 0; i < 3; i++) // x, y, z
	{
		a[i] = (int16_t)((((uint16_t)rawAccel[1 + (i * 2)]) << 8) | rawAccel[i * 2]);
		a[i] *= accel_sensitivity;
	}
	// TODO: for ISM330BX, the accelerometer data is in ZYX order
}

void lsm_gyro_read(float g[3])
{
	uint8_t rawGyro[6];
	int err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_OUTX_L_G, &rawGyro[0], 6);
	if (err)
		LOG_ERR("Communication error");
	for (int i = 0; i < 3; i++) // x, y, z
	{
		g[i] = (int16_t)((((uint16_t)rawGyro[1 + (i * 2)]) << 8) | rawGyro[i * 2]);
		g[i] *= gyro_sensitivity;
	}
}

int lsm_temp_read(float *data)
{
	uint8_t rawTemp[2];
	int err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_OUT_TEMP_L, &rawTemp[0], 2);
	if (err)
	{
		LOG_ERR("Communication error");
		return -1;
	}
	// TSen Temperature sensitivity 256 LSB/°C
	// The output of the temperature sensor is 0 LSB (typ.) at 25°C
	*data = (int16_t)((((uint16_t)rawTemp[1]) << 8) | rawTemp[0]);
	*data /= 256;
	*data += 25;
	return 0;
}

uint8_t lsm_setup_DRDY(uint16_t threshold)
{
	uint8_t buf[2];
	buf[0] = ((threshold >> 8) & 0x03) | (last_gyro_odr > last_accel_odr ? 0x20 : 0x00); // use gyro for BDR if gyro rate is higher // NOTE: using 0x03 for DSV, but DSO allows 0x07
	buf[1] = threshold & 0xFF;
	int err = ssi_burst_write(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_COUNTER_BDR_REG1, buf, 2);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_INT1_CTRL, 0x40); // COUNTER_BDR interrupt
	if (err)
		LOG_ERR("Communication error");
	return NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW; // active low
}

uint8_t lsm_setup_WOM(void)
{ // TODO: should be off by the time WOM will be setup
//	ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, ODR_OFF); // set accel off
//	ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL2, ODR_OFF); // set gyro off

	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL8, 0xE0 | FS_XL_8G); // set accel FS, set HP_LPF2_XL_BW to lowest bandwidth, enable HP_REF_MODE (set HP_LPF2_XL_BW)
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, OP_MODE_XL_LP1 << 4 | ODR_240Hz); // set accel low power mode 1, set accel ODR (enable accel)
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL9, 0x50); // enable HP_REF_MODE (set HP_REF_MODE_XL and HP_SLOPE_XL_EN)
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_TAP_CFG0, 0x10); // set SLOPE_FDS
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_WAKE_UP_THS, 0x04); // set threshold, 4 * 7.8125 mg is ~31.25 mg
	k_msleep(11); // need to wait for accel to settle

	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNCTIONS_ENABLE, 0x80); // enable interrupts
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MD1_CFG, 0x20); // route wake-up to INT1
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_IF_CFG, 0x18); // INT H_LACTIVE active low, PP_OD open-drain
	if (err)
		LOG_ERR("Communication error");
	return NRF_GPIO_PIN_PULLUP << 4 | NRF_GPIO_PIN_SENSE_LOW; // active low
}

int lsm_ext_setup(sensor_ext_mode_t mode, const sensor_mag_t *mag, uint8_t mag_addr) {
	int err = 0;
	switch (mode) {
		case SENSOR_EXT_MODE_OFF:
			err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x40); // switch to sensor hub registers
			err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00); // passthrough off
			err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00); // switch to normal registers
			break;

		case SENSOR_EXT_MODE_I2C_PASSTHROUGH:
			err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x40); // switch to sensor hub registers
			err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x10); // passthrough on
			err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00); // switch to normal registers
			break;

		case SENSOR_EXT_MODE_I2CM_PROXY:
			// enable internal pull-up for auxiliary I2C
			err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_IF_CFG, 0x58); // SHUB_PU_EN, INT H_LACTIVE active low, PP_OD open-drain
			// sensor hub transactions are triggered by accel data ready, so accel must be running (it is off after reset)
			uint8_t ctrl1 = 0;
			err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, &ctrl1);
			if (!err && (ctrl1 & 0x0F) == ODR_OFF)
			{
				err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, OP_MODE_XL_HP << 4 | ODR_480Hz); // enable accel for sensor hub
				k_msleep(5); // accel turn-on
			}
			sensor_interface_ext_configure(&sensor_ext_lsm6dsv);
			break;

		case SENSOR_EXT_MODE_I2CM_AUTONOMOUS:
			return -1;
	}

	if (err) {
		LOG_ERR("Communication error: %d", err);
	}

	return err;
}

// Sensor hub transactions only start on an accel data-ready, so the wait must cover at least one accel period.
// A fixed 10ms is shorter than the period at 120Hz (8.3ms + transaction) or any lower ODR, which made aux
// transfers fail at random depending on where the next data-ready fell.
static int lsm_shub_timeout_ms(void)
{
	uint8_t ctrl1 = 0;
	if (ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, &ctrl1))
		return 10;
	uint8_t odr = ctrl1 & 0x0F;
	if (odr == ODR_OFF)
		return 10; // no trigger, will time out
	// ODR_1_875Hz = 1, ODR_7_5Hz = 2, then doubling: period = 1000 / (7.5 * 2^(odr - 2)) ms
	int period = (odr == ODR_1_875Hz) ? 534 : (int)(134 >> (odr - 2)) + 1;
	return CLAMP(2 * period + 2, 5, 150); // two periods covers a missed data-ready
}

// Stop a continuous sensor hub read. MASTER_ON off lets the transaction in progress finish, no RST_MASTER_REGS
// needed. SW_RESET does not stop the sensor hub on its own.
static int lsm_shub_stop(void)
{
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x40); // switch to sensor hub registers
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00); // MASTER_ON off
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00); // switch to normal registers
	k_msleep(2); // a 7 byte read takes ~1ms
	uint8_t status;
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER_MAINPAGE, &status); // clear SENS_HUB_ENDOP, or the next one-shot read would not wait
	return err;
}

// One-shot transactions use slave 0 as well, so they end continuous mode (the magnetometer is shut down this way)
static void lsm_shub_claim(void)
{
	if (ext_mag)
		lsm_shub_stop();
	ext_mag = NULL;
}

int lsm_ext_write(const uint8_t addr, const uint8_t *buf, uint32_t num_bytes)
{
	if (num_bytes != 2)
	{
		LOG_ERR("Unsupported write");
		return -1;
	}
	lsm_shub_claim();
	int wait_ms = lsm_shub_timeout_ms();
	int err = 0;
	uint8_t status = 0;
	for (int attempt = 0; attempt < 2 && !(status & 0x80); attempt++) // retry once
	{
	// Configure transaction and begin one-shot (AN5922, page 80, One-shot write routine)
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x40); // switch to sensor hub registers
	uint8_t slv0[3] = {(addr << 1) | 0x00, buf[0], 0xC0 | 0x00}; // write, SHUB_ODR = 440Hz, reading no bytes
	err |= ssi_burst_write(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_ADD, slv0, 3);
//	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_ADD, (addr << 1) | 0x00); // write
//	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_SUBADD, buf[0]);
//	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_CONFIG, 0xC0 | 0x00); // SHUB_ODR = 440Hz, reading no bytes
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_DATAWRITE_SLV0, buf[1]);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x44); // WRITE_ONCE, enable I2C master
	// Wait for transaction
	int64_t timeout = k_uptime_get() + wait_ms;
	while (!(status & 0x80) && k_uptime_get() < timeout) // WR_ONCE_DONE
		err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER, &status);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00); // disable I2C master
	k_usleep(300);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00); // switch to normal registers
	if (~status & 0x80)
		LOG_WRN("Write timeout (address 0x%02X, waited %dms, attempt %d)", addr, wait_ms, attempt + 1);
	}
	if (~status & 0x80)
	{
		LOG_ERR("Write timeout");
		return -1;
	}
	return err;
}

int lsm_ext_write_read(const uint8_t addr, const uint8_t *write_buf, size_t num_write, uint8_t *read_buf, size_t num_read)
{
	if (num_write != 1 || num_read < 1 || num_read > 8)
	{
		LOG_ERR("Unsupported write_read");
		return -1;
	}
	lsm_shub_claim();
	int wait_ms = lsm_shub_timeout_ms();
	// Configure transaction and begin one-shot (AN5922, page 79, One-shot read routine)
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x40); // switch to sensor hub registers
	uint8_t slv0[3] = {(addr << 1) | 0x01, ((const uint8_t *)write_buf)[0], 0xC0 | num_read}; // read, SHUB_ODR = 440Hz, reading num_read bytes
	err |= ssi_burst_write(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_ADD, slv0, 3);
//	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_ADD, (addr << 1) | 0x01); // read
//	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_SUBADD, ((const uint8_t *)write_buf)[0]);
//	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_CONFIG, 0xC0 | num_read); // SHUB_ODR = 440Hz, reading num_read bytes
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x44); // WRITE_ONCE mandatory for read, enable I2C master
	// Wait for transaction
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00); // switch to normal registers
	uint8_t tmp;
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_OUTX_H_A, &tmp); // clear XLDA
	uint8_t status = 0;
	int64_t timeout = k_uptime_get() + wait_ms;
	while (!(status & 0x01) && k_uptime_get() < timeout) // XLDA
		err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_REG, &status);
	status = 0;
	timeout = k_uptime_get() + wait_ms;
	while (!(status & 0x01) && k_uptime_get() < timeout) // SENS_HUB_ENDOP
		err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER_MAINPAGE, &status);
	// Read data
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x40); // switch to sensor hub registers
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x00); // disable I2C master
	k_usleep(300);
	err |= ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SENSOR_HUB_1, read_buf, num_read);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00); // switch to normal registers
	if (!err && !(status & 0x01)) // no SENS_HUB_ENDOP: SENSOR_HUB_1 still holds old data, don't return it as a result
	{
		LOG_WRN("Read timeout (address 0x%02X, waited %dms)", addr, wait_ms);
		return -1;
	}
	if (!err && (status & 0x08)) // SLAVE0_NACK: nothing at this address, SENSOR_HUB_1 holds leftover data
	{
		LOG_DBG("No acknowledge (address 0x%02X)", addr);
		return -1;
	}
	return err;
}

// Log the raw sensor hub state, to tell a hub that does not run from a magnetometer that does not answer
static void lsm_shub_dump(void)
{
	uint8_t hub[6] = {0};
	uint8_t cfg[4] = {0}; // MASTER_CONFIG, SLV0_ADD, SLV0_SUBADD, SLV0_CONFIG
	uint8_t status = 0;
	uint8_t ctrl1 = 0;
	int err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_CTRL1, &ctrl1);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x40); // switch to sensor hub registers
	err |= ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_STATUS_MASTER, &status);
	err |= ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, cfg, 4);
	err |= ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SENSOR_HUB_1, hub, 6);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00); // switch to normal registers
	LOG_WRN("Sensor hub: err %d, status %02X, master %02X, slv0 %02X %02X %02X, ctrl1 %02X", err, status, cfg[0], cfg[1], cfg[2], cfg[3], ctrl1);
	LOG_WRN("Sensor hub data: %02X %02X %02X %02X %02X %02X", hub[0], hub[1], hub[2], hub[3], hub[4], hub[5]);
}

// The functions above are shared with other LSM sensors, continuous mode is only used for LSM6DSV
static void lsm6dsv_shutdown(void)
{
	// always stop the sensor hub: after a reboot or reflash ext_mag is NULL but the IMU may still be reading continuously
	if (lsm_shub_stop())
		LOG_ERR("Communication error");
	ext_mag = NULL;
	lsm_shutdown();
}

static int lsm6dsv_ext_setup(sensor_ext_mode_t mode, const sensor_mag_t *mag, uint8_t mag_addr)
{
	if (ext_mag) // only happens if the sensor loop gives up on continuous mode, otherwise the IMU was shut down first
		lsm_shub_dump();
	int err = lsm_shub_stop(); // leave continuous mode (also needed if it was left running before a reboot)
	ext_mag = NULL; // only autonomous mode will set this
	if (mode != SENSOR_EXT_MODE_I2CM_AUTONOMOUS)
		return err | lsm_ext_setup(mode, mag, mag_addr);

	// let the sensor hub read the magnetometer continuously (triggered by accel data ready),
	// so the sensor loop only reads SENSOR_HUB_x registers instead of waiting on one-shot transactions
	const uint8_t total_bytes = mag->ext_burst + mag->ext_dummy_bytes;
	if (mag->ext_burst == 0 || total_bytes > 7 || mag->ext_burst > PACKET_SIZE - 1)
		return -1; // SLAVE0_NUMOP is 3 bits, and the data must fit one entry
	uint8_t slv0[3] = {(mag_addr << 1) | 0x01, mag->ext_burst_reg, 0x40 | total_bytes}; // read, SHUB_ODR = 30Hz
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x40); // switch to sensor hub registers
	err |= ssi_burst_write(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_SLV0_ADD, slv0, 3);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_MASTER_CONFIG, 0x44); // WRITE_ONCE (needed to read with slave 0, does not limit reads), MASTER_ON, one slave
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, LSM6DSV_FUNC_CFG_ACCESS, 0x00); // switch to normal registers
	if (err)
		LOG_ERR("Communication error: %d", err);
	else
		ext_mag = mag;
	return err;
}

const sensor_imu_t sensor_imu_lsm6dsv = {
	*lsm_init,
	*lsm6dsv_shutdown,

	*lsm_update_fs,
	*lsm_update_odr,

	*lsm_data_read,
	*lsm_data_process,
	*lsm_accel_read,
	*lsm_gyro_read,
	*lsm_temp_read,

	*lsm_setup_DRDY,
	*lsm_setup_WOM,

	*lsm6dsv_ext_setup,
};

const sensor_ext_ssi_t sensor_ext_lsm6dsv = {
	*lsm_ext_write,
	*lsm_ext_write_read,
	8
};
