#pragma once

#include "connection.h"
#include "sensor/sensor.h"
#include "interface.h"

void send_sensor_data(void);
void send_tracker_state(void);
void send_config(void);
void receive_server_data(void);
bool protocol_v3_process_packet(uint8_t *data, uint8_t length);
void update_sensor_data(float *q, float *a, int64_t data_time, uint8_t current_sensor_position);
void update_sensor_mag(float *m);
void update_sensor_temp(float temp);
void update_sensor_timeout_time(int64_t timeout);
void update_battery(bool battery_available, bool plugged, bool charged, uint32_t battery_pptt, int battery_mV);
void update_status(int status);
void update_button(int button);
void set_shutdown(void);
bool protocol_v3_process_packet(uint8_t *data, uint8_t length);

void protocolv3_connection_packet_received(uint8_t *data, uint8_t length);

/* Start of Tracker -> Server Packets */
void procolv3_rssi();
void protocolv3_full_precision_rotiation();
void protocolv3_full_precision_acceleration();
void protocolv3_full_precision_magnetometer();
void protocolv3_full_precision_rotation_with_sensor_id(uint8_t sensor_id, float *sensor_q);
void protocolv3_full_precision_acceleration_with_sensor_id();
void protocolv3_full_precision_magnetometer_with_sensor_id();
void protocolv3_device_info(uint8_t sensors_numbers);
void protocolv3_custom_board_id();
void protocolv3_sensor_info(sensor_dev_t sensor);
void protocolv3_device_state();
void protocolv3_sleep_or_power_off_timeout();
void protocolv3_button_state();
void protocolv3_config();
void protocolv3_full_precision_rotation_with_sensor_id_and_imu_timestamp();
void protocolv3_full_precision_acceleration_with_sensor_id_and_imu_timestamp();
void protocolv3_full_precision_magnetometer_with_sensor_id_and_imu_timestamp();
void protocolv3_time_sync();

typedef enum
{
    v3_rssi = 8,
    v3_full_precision_rotiation = 9,
    v3_full_precision_acceleration = 10,
    v3_full_precision_magnetometer = 11,
    v3_full_precision_rotation_with_sensor_id = 12,
    v3_full_precision_acceleration_with_sensor_id = 13,
    v3_full_precision_magnetometer_with_sensor_id = 14,
    v3_device_info = 15,
    v3_custom_board_id = 16,
    v3_sensor_info = 17,
    v3_device_statre = 18,
    v3_sleep_or_power_off_timeout = 19,
    v3_button_state = 20,
    v3_config = 21,
    v3_full_precision_rotation_with_sensor_id_and_imu_timestamp = 22,
    v3_full_precision_acceleration_with_sensor_id_and_imu_timestamp = 23,
    v3_full_precision_magnetometer_with_sensor_id_and_imu_timestamp = 24,
    v3_time_sync = 25,
} protocolv3_packets_tracker_server;

/* End of Tracker -> Server packets */

/* Start of Server -> Tracker packets*/
void protocolv3_hello(uint8_t *data, uint8_t length);
void protocolv3_change_state();
void protocolv3_led_control();

typedef enum
{
    v3_hello = 50,
    v3_change_state = 51,
    v3_led_control = 52,
} protocolv3_packets_server_tracker;

/* End of Server -> Tracker packets */

typedef struct __attribute__((packed))
{
    uint8_t sequence;
    uint8_t packet_id;
    uint8_t tracker_id;
    uint8_t sensor_id;
    enum user_led_pattern pattern;
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t brightness;
    uint16_t timeout;
} packet_led_control_t;

typedef struct __attribute__((packed))
{
    uint8_t seq;
    uint8_t packet_id;
    uint8_t tracker_id;
    enum esb_prtocol_version_t protocol_version;
    enum server_type_t server_type;
    unsigned int : 7;
    unsigned int flag_send_all : 1;
    uint64_t server_time;
} packet_hello_t;

typedef struct __attribute__((packed))
{
    uint8_t packet_id;
    uint8_t tracker_id;
    uint64_t hwid;
    enum esb_prtocol_version_t protocol_version;
    uint8_t board_id;
    uint8_t mcu_id;
    uint8_t board_revision;
    uint8_t device_type;
    uint16_t fw_build_date;
    uint8_t fw_major;
    uint8_t fw_minor;
    uint8_t fw_patch;
    uint8_t sensors_number;
} packet_device_info_t;

typedef struct __attribute__((packed))
{
    uint8_t packet_id;
    uint8_t tracker_id;
    uint8_t sensor_id;
    uint8_t imu_id;
    uint8_t mag_id;
    uint8_t sensor_state;
    uint8_t def_body_position;
    uint16_t target_tps;
    uint8_t _reserved; // Reserved
} packet_sensor_info_t;

typedef struct __attribute__((packed))
{
    uint8_t packet_id;
    uint8_t tracker_id;
    uint8_t sensor_id;
    int16_t fixed15_x;
    int16_t fixed15_y;
    int16_t fixed15_z;
    int16_t fixed15_q;
} packet_full_precision_rotation_with_sensor_id_t;