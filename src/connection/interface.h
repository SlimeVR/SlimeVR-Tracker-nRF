#pragma once

#include "connection.h"

bool negociate_protocol(uint8_t *data, uint8_t length);
bool connection_interface_register_connection(enum esb_prtocol_version_t protocol_version);

void send_sensor_data(void);
void send_tracker_state(void);
void send_config(void);
void receive_server_data(void);
bool process_packet(uint8_t *data, uint8_t length);
void update_sensor_data(float *q, float *a, int64_t data_time, uint8_t current_sensor_position);
void update_sensor_mag(float *m);
void update_sensor_temp(float temp);
void update_sensor_timeout_time(int64_t timeout);
void update_battery(bool battery_available, bool plugged, bool charged, uint32_t battery_pptt, int battery_mV);
void update_status(int status);
void update_button(int button);
void set_shutdown(void);
bool queue_packet(void);

typedef struct
{
    void (*send_sensor_data)(void);
    void (*send_tracker_state)(void);
    void (*send_config)(void);
    void (*receive_server_data)(void);
    bool (*process_packet)(uint8_t *data, uint8_t length);
    void (*update_sensor_data)(float *q, float *a, int64_t data_time, uint8_t current_sensor_position);
    void (*update_sensor_mag)(float *m);
    void (*update_sensor_temp)(float temp);
    void (*update_sensor_timeout_time)(int64_t timeout);
    void (*update_battery)(bool battery_available, bool plugged, bool charged, uint32_t battery_pptt, int battery_mV);
    void (*update_status)(int status);
    void (*update_button)(int button);
    void (*set_shutdown)(void);
    bool (*queue_packet)(void);
} connection_interface;

extern const connection_interface protocol_v2_interface;
extern const connection_interface protocol_v3_interface;
