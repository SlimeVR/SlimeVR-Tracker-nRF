#include <math.h>

#include <zephyr/logging/log.h>

#include "QMC6309.h"
#include "QMC6309H.h"
#include "sensor/sensor_none.h"

#define QMC6309_OUTX_L_REG 0x01

// Status register {DRDY:1;OVFL:1;...}
#define QMC6309_STAT_REG 0x09

#define STAT_DATA_RDY_MASK 0b01
#define STAT_OVERFLOW_MASK 0b10

// Control register 1 {MD:2;:1;OSR:2;LPF:3;}
#define QMC6309_CTRL_REG_1 0x0A

#define MD_SUSPEND 0b00
#define MD_NORMAL  0b01
#define MD_SINGLE  0b10
#define MD_CONTINUOUS 0b11
#define MD_MASK 0b11

#define OSR_OFF 0b11
#define OSR_2 0b10
#define OSR_4 0b01
#define OSR_8 0b00
#define OSR_MASK(osr) ((osr) << 3)

#define LPF_OFF 0b000
#define LPF_2 0b001
#define LPF_4 0b010
#define LPF_8 0b011
#define LPF_16 0b100
#define LPF_MASK(lpf) ((lpf) << 5)

// Control register 2 {SET:2;RGN:2;ODR:3;SRT:1;}
#define QMC6309_CTRL_REG_2 0x0B

#define SET_RESET_ON 0b00
#define SET_ONLY 0b01
#define SET_RESET_OFF 0b11

#define RNG_32G 0b00
#define RNG_16G 0b01
#define RNG_8G 0b10
#define RNG_MASK(rng) ((rng) << 2)

#define ODR_1Hz  0b000
#define ODR_10Hz  0b001
#define ODR_50Hz  0b010
#define ODR_100Hz 0b011
#define ODR_200Hz 0b100
#define ODR_MASK(odr) ((odr) << 4)

#define SOFT_RESET_MASK 0x80
#define SOFT_RESET_CLEAR 0x00

LOG_MODULE_REGISTER(QMC6309H, LOG_LEVEL_INF);

int qmch_init(float time, float *actual_time)
{
	last_state = 0xff; // init state
	lastOvfl = false;
	oneshot_trigger_time = 0;
	int err = qmch_update_odr(time, actual_time);
	return (err < 0 ? err : 0);
}

int qmch_update_odr(float time, float *actual_time)
{
	int ODR;
	uint8_t MODR;
	uint8_t MD;

	if (time <= 0 || time == INFINITY) // power down mode or single measurement mode
	{
		MD = MD_SUSPEND; // oneshot will set SINGLE after
		ODR = 0;
	}
	else
	{
		MD = MD_NORMAL;
		ODR = 1 / time;
	}

	if (MD == MD_SUSPEND)
	{
		MODR = ODR_200Hz; // for oneshot
		time = 0; // off
	}
	else if (ODR > 100)
	{
		MODR = ODR_200Hz;
		time = 1.f / 200;
	}
	else if (ODR > 50)
	{
		MODR = ODR_100Hz;
		time = 1.f / 100;
	}
	else
	{
		MODR = ODR_50Hz;
		time = 1.f / 50;
	}

	uint8_t STAT = ODR_MASK(MODR) | MD;
	if (last_state == STAT)
		return 1;
	last_state = STAT;

	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_MAG, QMC6309_CTRL_REG_2, ODR_MASK(MODR) | RNG_MASK(RNG_8G) | SET_RESET_ON);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_MAG, QMC6309_CTRL_REG_1, LPF_MASK(LPF_2) | OSR_MASK(OSR_8) | MD);
	if (err)
		LOG_ERR("Communication error");

	oneshot_trigger_time = 0;

	*actual_time = time;
	last_real_time = time;

	return err;
}

const sensor_mag_t sensor_mag_qmc6309h = {
	*qmch_init,
	*qmc_shutdown,

	*qmch_update_odr,
	*qmc_get_odr,

	*qmc_mag_oneshot,
	*qmc_mag_read,
	*mag_none_temp_read,

	*qmc_mag_process,
	6, 6, 0, QMC6309_OUTX_L_REG
};
