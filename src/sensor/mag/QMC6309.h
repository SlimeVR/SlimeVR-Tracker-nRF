#ifndef QMC6309_h
#define QMC6309_h

#include "sensor/sensor.h"

// https://www.lcsc.com/datasheet/lcsc_datasheet_2410121623_QST-QMC6309_C5439871.pdf

// TODO: shared with common QMC
extern uint8_t last_state;
extern bool lastOvfl;
extern int64_t oneshot_trigger_time;
extern float last_real_time;

int qmc_init(float time, float *actual_time);
void qmc_shutdown(void);

int qmc_update_odr(float time, float *actual_time);
float qmc_get_odr(void);

void qmc_mag_oneshot(void);
void qmc_mag_read(float m[3]);

void qmc_mag_process(uint8_t *raw_m, float m[3]);

extern const sensor_mag_t sensor_mag_qmc6309;

#endif
