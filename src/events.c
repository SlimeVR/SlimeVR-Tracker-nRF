#include <zephyr/kernel.h>
#include "events.h"

struct k_event my_event;

void init_events()
{

    k_event_init(&my_event);
}

void set_event(uint32_t events)
{
    k_event_set(&my_event, events);
}

void post_event(uint32_t events)
{
    k_event_post(&my_event, events);
}

uint32_t wait_event(uint32_t events, bool reset, k_timeout_t timeout)
{
    return k_event_wait(&my_event, events, reset, timeout);
}

uint32_t wait_all_event(uint32_t events, bool reset, k_timeout_t timeout)
{
    return k_event_wait_all(&my_event, events, reset, timeout);
}

uint32_t wait_safe_event(uint32_t events, bool reset, k_timeout_t timeout)
{
    return k_event_wait_safe(&my_event, events, reset, timeout);
}

uint32_t wait_all_safe_sevent(uint32_t events, bool reset, k_timeout_t timeout)
{
    return k_event_wait_all_safe(&my_event, events, reset, timeout);
}

uint32_t test_event(uint32_t events_mask)
{
    return k_event_test(&my_event, events_mask);
}