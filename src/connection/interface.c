#include "interface.h"
#include "connection.h"
#include "protocolv3.h"
#include "build_defines.h"

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(connection_interface, LOG_LEVEL_INF);

static const connection_interface *current_protocol = NULL;

bool negociate_protocol(uint8_t *data, uint8_t length)
{
    if (length < sizeof(packet_hello_t))
    {
        LOG_WRN("Hello packet is too short: %d", length);
        return false;
    }
    LOG_WRN("Received Hello tracker!");
    packet_hello_t *packet = (packet_hello_t *)data;

    // Need to forward the connection packet since the interface isn't registered yet
    return connection_interface_register_connection(packet->protocol_version);
}

bool connection_interface_register_connection(enum esb_prtocol_version_t protocol_version)
{
    LOG_WRN("Registering connection, protocol version: %d", protocol_version);
    enum esb_prtocol_version_t negociated_protocol_version = MIN(ESB_TRACKER_PROTOCOL, protocol_version);
    switch (negociated_protocol_version)
    {
    case P_VERSION_LEGACY:
        LOG_ERR("Unsupported protocol");
        return false;
        break;
    case P_VERSION_LEGACY_2:
        current_protocol = &protocol_v2_interface;
        LOG_INF("Negociated protocol: V2");
        return true;
    case P_VERSION_TRANSITIONAL:
        LOG_INF("Negociated protocol: V3");
        current_protocol = &protocol_v3_interface;
        return true;
    case P_VERSION_MODERN:
        LOG_ERR("Unsupported protocol");
        return false;
    default:
        // Assume protocol V2
        LOG_INF("No protocol communicated, assuming V2");
        current_protocol = &protocol_v2_interface;
        return false;
    }
}

void send_sensor_data(void)
{
    if (current_protocol)
        current_protocol->send_sensor_data();
}

void send_tracker_state(void)
{
    if (current_protocol)
        current_protocol->send_tracker_state();
}

void send_config(void)
{
    if (current_protocol)
        current_protocol->send_config();
}

void receive_server_data(void)
{
    if (current_protocol)
        current_protocol->receive_server_data();
}

bool process_packet(uint8_t *data, uint8_t length)
{
    if (current_protocol)
        return current_protocol->process_packet(data, length);
    return false;
}

void update_sensor_data(float *q, float *a, int64_t data_time, uint8_t current_sensor_position)
{
    if (current_protocol)
        current_protocol->update_sensor_data(q, a, data_time, current_sensor_position);
}

void update_sensor_mag(float *m)
{
    if (current_protocol)
        current_protocol->update_sensor_mag(m);
}

void update_sensor_temp(float temp)
{
    if (current_protocol)
        current_protocol->update_sensor_temp(temp);
}

void update_sensor_timeout_time(int64_t timeout)
{
    if (current_protocol)
        current_protocol->update_sensor_timeout_time(timeout);
}

void update_battery(bool battery_available, bool plugged, bool charged, uint32_t battery_pptt, int battery_mV)
{
    if (current_protocol)
        current_protocol->update_battery(battery_available, plugged, charged, battery_pptt, battery_mV);
}

void update_status(int status)
{
    if (current_protocol)
        current_protocol->update_status(status);
}

void update_button(int button)
{
    if (current_protocol)
        current_protocol->update_button(button);
}

void set_shutdown(void)
{
    if (current_protocol)
        current_protocol->set_shutdown();
}

bool queue_packet(void)
{
    if (current_protocol)
        return current_protocol->queue_packet();
    return false;
}