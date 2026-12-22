#ifndef EVENTS_H
#define EVENTS_H

void init_events();
void set_event(uint32_t arg);
void post_event(uint32_t arg);
uint32_t wait_event(uint32_t events, bool reset, k_timeout_t timeout);
uint32_t wait_all_event(uint32_t events, bool reset, k_timeout_t timeout);
uint32_t wait_safe_event(uint32_t events, bool reset, k_timeout_t timeout);
uint32_t wait_all_safe_event(uint32_t events, bool reset, k_timeout_t timeout);
uint32_t test_event(uint32_t events_mask);

enum
{
    DONEINITIALIZING = BIT(0),
    READINGSENSORS = BIT(1),
    CONNECTION_INITIALIZED = BIT(2),
    CONNECTED_TO_DONGLE = BIT(3),
    FINISHED = BIT(4),
    PROTOCOLV3_PACKET_RECEIVED = BIT(5)
};
#endif