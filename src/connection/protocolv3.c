#include <zephyr/logging/log.h>

#include "protocolv3.h"
#include "build_defines.h"

LOG_MODULE_REGISTER(protocolv3, LOG_LEVEL_INF);

const connection_interface protocol_v3_interface = {
    .send_sensor_data = send_sensor_data,
    .send_tracker_state = send_tracker_state,
    .send_config = send_config,
    .receive_server_data = receive_server_data,
    .process_packet = protocol_v3_process_packet,
    .update_sensor_data = update_sensor_data,
    .update_sensor_mag = update_sensor_mag,
    .update_sensor_temp = update_sensor_temp,
    .update_sensor_timeout_time = update_sensor_timeout_time,
    .update_battery = update_battery,
    .update_status = update_status,
    .update_button = update_button,
    .set_shutdown = set_shutdown,
    .queue_packet = protocol_v3_process_packet,
};

uint8_t server_protocol;

uint8_t tracker_id;

protocolv3_packets_tracker_server packet_tracker_server;
protocolv3_packets_server_tracker packet_server_tracker;

/* Start of packets Tracker -> Server*/
void procolv3_rssi()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_full_precision_rotiation()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_full_precision_acceleration()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_full_precision_magnetometer()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_full_precision_rotation_with_sensor_id(uint8_t sensor_id, float *sensor_q)
{
    packet_full_precision_rotation_with_sensor_id_t full_precision_rotation_with_sensor_id = {
        .packet_id = v3_full_precision_rotation_with_sensor_id,
        .tracker_id = connection_get_id(),
        .sensor_id = sensor_id,
        .fixed15_x = TO_FIXED_15(sensor_q[1]),
        .fixed15_y = TO_FIXED_15(sensor_q[2]),
        .fixed15_z = TO_FIXED_15(sensor_q[3]),
        .fixed15_q = TO_FIXED_15(sensor_q[0]),
    };
    connection_queue_packet((uint8_t *)&full_precision_rotation_with_sensor_id, sizeof(full_precision_rotation_with_sensor_id));
}
void protocolv3_full_precision_acceleration_with_sensor_id()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_full_precision_magnetometer_with_sensor_id()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_device_info(uint8_t sensors_numbers)
{

    packet_device_info_t device_info = {
        .packet_id = v3_device_info,
        .tracker_id = connection_get_id(),
        .hwid = *((uint64_t *)NRF_FICR->DEVICEADDR) & 0xFFFFFFFFFFFF,
        .protocol_version = ESB_TRACKER_PROTOCOL,
        .board_id = FW_BOARD,
        .mcu_id = FW_MCU,
        .board_revision = 0,
        .device_type = DEVICE_TYPE,
        .fw_build_date = ((BUILD_YEAR - 2020) & 127) << 9 | (BUILD_MONTH & 15) << 5 | (BUILD_DAY & 31),
        .fw_major = FW_VERSION_MAJOR & 255,
        .fw_minor = FW_VERSION_MINOR & 255,
        .fw_patch = FW_VERSION_PATCH,
        // TODO: Get this from devicetree
        .sensors_number = 16,
    };
    connection_queue_packet((uint8_t *)&device_info, sizeof(device_info));
}
void protocolv3_custom_board_id()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_sensor_info(sensor_dev_t sensor)
{
    packet_sensor_info_t sensor_info = {
        .packet_id = v3_sensor_info,
        // TODO: Get this from tracker
        .tracker_id = connection_get_id(),
        // TODO: Maybe not use sensor position as sensor_id?
        .sensor_id = sensor.sensor_id,
        .imu_id = sensor.sensor_imu_id,
        .mag_id = sensor.sensor_mag_id,
        // TODO: Find a way to get tracker status
        .sensor_state = SVR_STATUS_OK, // TODO Better status
        .def_body_position = sensor.sensor_position,
        .target_tps = 100,
        ._reserved = 0,
    };
    connection_queue_packet((uint8_t *)&sensor_info, sizeof(sensor_info));
}
void protocolv3_device_state()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_sleep_or_power_off_timeout()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_button_state()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_config()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_full_precision_rotation_with_sensor_id_and_imu_timestamp()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_full_precision_acceleration_with_sensor_id_and_imu_timestamp()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_full_precision_magnetometer_with_sensor_id_and_imu_timestamp()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_time_sync()
{
    LOG_ERR("Not implemented yet!");
    return;
}
/* End of Tracker -> Server Packets */

/* Start of Server -> Tracker Packets */

void protocolv3_hello(uint8_t *data, uint8_t length)
{
    if (length < sizeof(packet_hello_t))
    {
        LOG_WRN("Hello packet is too short: %d", length);
        return;
    }
    LOG_WRN("Received Hello tracker!");
    packet_hello_t *packet = (packet_hello_t *)data;
    server_protocol = packet->protocol_version;
    LOG_INF("Server Protocol:  %d", server_protocol);
    LOG_DBG("Hello from server!");
    // TODO: Get this data from somewhere
    protocolv3_device_info(16);
    // TODO add all sensor info here
    // send_sensor_info();
    // TODO Send device state too
}
void protocolv3_change_state()
{
    LOG_ERR("Not implemented yet!");
    return;
}
void protocolv3_led_control()
{
    LOG_ERR("Not implemented yet!");
    return;
}

void protocolv3_connection_packet_received(uint8_t *data, uint8_t length)
{
    LOG_INF("Connection packet received! Tracker Id %d", data[2]);
    // TODO Check sequence for packet loss statistics
    protocolv3_packets_server_tracker packet = data[1];
    switch (packet)
    {
    case v3_led_control:
        protocolv3_led_control(data, length);
        break;
    case v3_hello:
        LOG_DBG("Received Tracker Hello!");
        protocolv3_hello(data, length);
        break;
    default:
        LOG_DBG("Unhandled packet received packet ID: %d", data[3]);
    }
}

bool protocol_v3_process_packet(uint8_t *data, uint8_t length)
{
    protocolv3_connection_packet_received(data, length);
    return true;
}