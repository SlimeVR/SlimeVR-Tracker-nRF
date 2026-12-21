#ifndef QMC6309H_h
#define QMC6309H_h

#include "sensor/sensor.h"

// https://www.qstcorp.com/upload/pdf/202601/QMC6309H%20Preliminary%20Datasheet%20Rev.E.pdf

int qmch_update_odr(float time, float *actual_time);

extern const sensor_mag_t sensor_mag_qmc6309h;

#endif
