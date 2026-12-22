#pragma once

#include "sensor/sensor.h"
#include "esb.h"
#include "interface.h"

void send_sensor_data(void);
void send_tracker_state(void);
void send_config(void);
void receive_server_data(void);
bool protocol_v2_process_packet(uint8_t *data, uint8_t length);
void update_sensor_data(float *q, float *a, int64_t data_time, uint8_t current_sensor_position);
void update_sensor_mag(float *m);
void update_sensor_temp(float temp);
void update_sensor_timeout_time(int64_t timeout);
void update_battery(bool battery_available, bool plugged, bool charged, uint32_t battery_pptt, int battery_mV);
void update_status(int status);
void update_button(int button);
void set_shutdown(void);
bool protocol_v2_queue_packet(void);

struct packet_t
{
    uint8_t length;
    uint8_t data[ESB_PACKET_MAX_SIZE];
};