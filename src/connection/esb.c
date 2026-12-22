/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#include "globals.h"
#include "system/system.h"
#include "connection.h"
#include "protocolv3.h"
#include "nettests.h"

#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#if defined(NRF54L15_XXAA)
#include <hal/nrf_clock.h>
#endif /* defined(NRF54L15_XXAA) */
#include <zephyr/sys/crc.h>

#include "esb.h"
#include "tdma.h"
#include "util.h"
#include "system/clocks.h"
#include "pairing.h"
#include "events.h"
#include "interface.h"

#define ALLOW_RETRANSMIT true
#define TX_ERROR_THRESHOLD 100
#define TX_ERROR_MAX 100
#define TX_ERROR_CLEAR_RATE 10
#define FREQUENCY_HOPPING false

LOG_MODULE_REGISTER(esb_event, LOG_LEVEL_INF);

static void esb_thread(void);
K_THREAD_DEFINE(esb_thread_id, 1024, esb_thread, NULL, NULL, NULL, ESB_THREAD_PRIORITY, 0, 0);

static struct esb_payload rx_payload;
static struct esb_payload tx_payload = ESB_EMPTY_PAYLOAD(0, ESB_PACKET_MAX_SIZE);

/*
base_addr_p0: Base address for pipe 0, in big endian.
base_addr_p1: Base address for pipe 1-7, in big endian (not used, set to dongle's address)
pipe_prefixes: Address prefix for pipe 0 to 7.
This was randomly generated
*/

static const uint8_t discovery_base_addr_0[4] = {0x62, 0x39, 0x8A, 0xF2};
static const uint8_t discovery_base_addr_1[4] = {0x28, 0xFF, 0x50, 0xB8}; // Not used
static const uint8_t discovery_addr_prefix[8] = {0xFE, 0xFF, 0x29, 0x27, 0x09, 0x02, 0xB2, 0xD6};

static uint8_t base_addr_0[4], base_addr_1[4], addr_prefix[8] = {0};

static bool protocol_negociated = false;
static bool esb_initialized = false;
static bool esb_tx = false;
static bool esb_advertise = false;
static uint8_t esb_channel = ESB_PRIMARY_ADVERTISEMENT_CHANNEL;
static bool dongle_found = false;
static enum esb_tracker_state_t esb_tracker_state = NOT_PAIRED;
static uint32_t esb_tracker_state_last_change = 0;
static const uint8_t ESB_ALLOWED_CHANNEL_BUNDLES[] = {ESB_CHANNELS};
static uint8_t currentChannelBundle = 0;
static struct ping_request_t ping_request;
static bool esb_skip_tdma = false;
static uint32_t dongle_search_started = 0;

uint32_t tx_errors = 0;
int64_t last_tx_success = 0;
int64_t last_tx_fail = 0;
uint8_t last_packet_sequence = 0;
uint8_t rcv_last_packet_number = 0;
uint8_t rcv_packets_lost = 0;
uint8_t rcv_packets_repeats = 0;
uint8_t packets_sent;
uint8_t packets_received;
uint8_t packets_failed;
uint32_t packets_rssi;
uint64_t last_received_packet = 0;

void found_dongle(uint64_t dongle_hwid, uint8_t channel, int32_t received_time)
{
	esb_set_channel(channel);
	dongle_found = true;
	int32_t time = tdma_get_time();
	int32_t diff = (received_time - time);
	LOG_INF("Our time: %d, rcvd time: %d", time, received_time);
	tdma_update_timer_offset(diff);
	for (int i = 0; i < sizeof(ESB_ALLOWED_CHANNEL_BUNDLES); ++i)
	{
		if (ESB_ALLOWED_CHANNEL_BUNDLES[i] == channel)
		{
			currentChannelBundle = i;
			break;
		}
	}
	retained->last_dongle_channel = esb_get_channel();
	retained_update();
	LOG_INF("Dongle successfully found!");
	esb_set_tracker_state(DONGLE_CONNECT);
}

// TODO Split into multiple functions
void event_handler(struct esb_evt const *event)
{
	switch (event->evt_id)
	{
	case ESB_EVENT_TX_SUCCESS:
		last_tx_success = k_uptime_get();
		if (tx_errors > TX_ERROR_CLEAR_RATE)
			tx_errors -= TX_ERROR_CLEAR_RATE;
		else
			tx_errors = 0;
		LOG_DBG("TX SUCCESS");
		break;
	case ESB_EVENT_TX_FAILED:
		last_tx_fail = k_uptime_get();
		if (tx_errors < TX_ERROR_MAX)
			tx_errors++;
		packets_failed++;
		LOG_DBG("TX FAILED, last packet %d", last_packet_sequence);
		break;
	case ESB_EVENT_RX_RECEIVED:
		LOG_DBG("RX");
		int err = 0;
		while (!err) // zero, rx success
		{
			err = esb_read_rx_payload(&rx_payload);
			if (err == -ENODATA)
			{
				return;
			}
			else if (err)
			{
				LOG_ERR("Error while reading rx packet: %d", err);
				return;
			}
			if (rx_payload.length < 3)
			{
				LOG_ERR("Too short packet received");
				return;
			}

			if (rx_payload.pipe == 0 && rx_payload.length == 8) // Legacy pairing, ignore
			{
				return;
			}

			const uint8_t packet_number = rx_payload.data[0];
			const uint8_t packet_id = rx_payload.data[1];

			packets_received++;
			packets_rssi += (uint8_t)rx_payload.rssi;

			// LOG_INF("Packet %016llX", *(uint64_t *)tx_payload_pair.data);
			if (packet_id > ESB_PACKET_DONGLE_PACKETS)
			{
				if (packet_number != 0 && packet_number != last_packet_sequence)
				{
					LOG_WRN("Dongle response packet number missmatch %d != %d", packet_number, last_packet_sequence);
				}
				else
				{
					if (packet_number == rcv_last_packet_number)
					{
						rcv_packets_repeats++;
					}
					else
					{
						uint8_t diff = packet_number - rcv_last_packet_number;
						rcv_packets_lost += diff - 1;
						rcv_last_packet_number = packet_number;
					}
				}
				// Control packet received
				switch (packet_id)
				{
				case ESB_PACKET_CONTROL_DONGLE_STATUS:
					if (rx_payload.length < 16)
					{
						LOG_ERR("Too short packet received");
						return;
					}
					uint64_t dongle_hwid = *((uint64_t *)&rx_payload.data[2]) & 0xFFFFFFFFFFFF;
					uint8_t channel = rx_payload.data[8];
					LOG_INF("Found dongle %012llX on channel %d, rssi %d", dongle_hwid, channel, rx_payload.rssi);
					if (esb_get_tracker_state() == FIND_DONGLE)
					{
						// Looking for dongle when paired
						if (!dongle_found && pairing_get_paired_dongle() == dongle_hwid)
						{
							found_dongle(dongle_hwid, channel, *((uint32_t *)&rx_payload.data[10]));
						}
					}
					else
					{
						pairing_dongle_found(&rx_payload);
					}
					break;
				case ESB_PACKET_CONTROL_PAIR_RESPONSE:
					pairing_dongle_response(&rx_payload);
					break;
				case ESB_PACKET_DONGLE_CONNECT_REPLY:
					if (esb_get_tracker_state() == DONGLE_CONNECT)
					{
						uint8_t tracker_id = rx_payload.data[2];
						LOG_INF("Connect reply from dongle: %d", tracker_id);
						// uint64_t tracker_hwid = *((uint64_t *) &rx_payload.data[3]) & 0xFFFFFFFFFFFF;
						if (tracker_id < ESB_STATUS_ERROR)
						{
							connection_set_id(tracker_id);
							esb_set_tracker_state(CONNECTED);
							post_event(CONNECTED_TO_DONGLE);
						}
						else
						{
							if (tracker_id == ESB_STATUS_NOT_PAIRED)
							{
								esb_set_tracker_state(NOT_PAIRED);
							}
							else if (tracker_id == ESB_STATUS_NO_SLOTS)
							{
								esb_set_tracker_state(NOT_PAIRED);
							}
							else
							{
								esb_set_tracker_state(CONNECTION_ERROR);
							}
						}
					}
					break;
				case ESB_PACKET_DONGLE_RECONNECT:
					esb_set_tracker_state(DONGLE_CONNECT);
					break;
				case ESB_PACKET_CONTROL_WINDOW_INFO: // Window Info (5)
					int32_t time = tdma_get_time();
					int32_t packet_time = tdma_get_packet_time();
					uint8_t window = rx_payload.data[2];
					tdma_set_our_window(window);
					retained->tdma_window = window;
					int32_t received_time = *((uint32_t *)&rx_payload.data[3]);

					// See NTP algorithm
					int32_t diff = ((received_time - packet_time) + (received_time - time)) / 2;
					// int32_t roundtrip_time = time - packet_time;

					tdma_update_timer_offset(diff);
					// if(ABS(diff) != 0)
					// 	LOG_WRN("Our: %d, packet: %d, dongle's: %d, diff: %d, roundtrip: %d (was slot %d), clock 0x%08x", time, packet_time, received_time, diff, roundtrip_time, tdma_get_slot(packet_time), nrf_clock_lf_src_get(NRF_CLOCK));
					break;
				case ESB_PACKET_CONTROL_PONG:
					if (rx_payload.length < 14)
					{
						LOG_WRN("Short PONG packet received: %d byes", rx_payload.length);
						return;
					}
					if (ping_request.target != 0)
					{
						uint64_t sorce_hwid = *((uint64_t *)&rx_payload.data[2]) & 0xFFFFFFFFFFFF;
						uint64_t target_hwid = *((uint64_t *)&rx_payload.data[8]) & 0xFFFFFFFFFFFF;
						uint64_t *addr = (uint64_t *)NRF_FICR->DEVICEADDR;
						if (ping_request.target == target_hwid && sorce_hwid == ((*addr) & 0xFFFFFFFFFFFF))
						{
							LOG_INF("PONG packet received from %012llX, RSSI %d, time %d ticks", sorce_hwid, rx_payload.rssi, (int)(k_uptime_ticks() - ping_request.time));
							ping_request.target = 0;
						}
					}
					return;
				default:
					LOG_WRN("Unknown control packet %d received", rx_payload.data[2]);
				}
			}
			// TODO: Maybe there is a better way to handle interface registering
			else if (rx_payload.pipe == 1 && packet_id == 50 && !protocol_negociated)
			{
				protocol_negociated = negociate_protocol(rx_payload.data, rx_payload.length);
			}
			else if (rx_payload.pipe == 1 && packet_id > 7)
			{
				if (!protocol_negociated)
				{
					negociate_protocol(rx_payload.data, rx_payload.length);
				}
				process_packet(rx_payload.data, rx_payload.length);
			}
			// No Hello packet received, assume protocol is V2
			else
			{
				if (connection_interface_register_connection(P_VERSION_LEGACY_2))
					;
			}
			last_received_packet = k_uptime_get();
			connection_motion_ack(packet_number);
		}
		break;
	}
}

void esb_set_tracker_state(enum esb_tracker_state_t state)
{
	enum esb_tracker_state_t old_state = esb_tracker_state;
	esb_tracker_state_last_change = k_uptime_get_32();
	esb_tracker_state = state;
	LOG_INF("ESB state change: %d -> %d", old_state, state);
}

bool esb_wait_state_change(enum esb_tracker_state_t from_state, uint32_t timeout_ms)
{
	uint64_t start = k_uptime_get();
	while (esb_tracker_state == from_state && start + timeout_ms > k_uptime_get())
	{
		k_msleep(1);
	}
	return esb_tracker_state != from_state;
}

enum esb_tracker_state_t esb_get_tracker_state(void)
{
	return esb_tracker_state;
}

void fill_packets_stat(uint8_t *data)
{
	data[8] = packets_sent;
	data[9] = packets_received;
	data[10] = packets_failed;
	data[11] = packets_received == 0 ? 0 : packets_rssi / packets_received;
	packets_sent = 0;
	packets_received = 0;
	packets_failed = 0;
	packets_rssi = 0;
}

int esb_initialize(bool tx, bool advertise)
{
	if (esb_initialized)
	{
		if (tx == esb_tx && advertise == esb_advertise)
		{
			if (advertise)
				return 0; // Don't switch channel in advertize mode
			uint32_t current_channel = 0;
			esb_get_rf_channel(&current_channel);
			if (esb_channel == current_channel)
				return 0;
		}
		esb_deinitialize();
	}
	esb_tx = tx;
	esb_advertise = advertise;
	esb_initialized = true;
	int err;

	struct esb_config config = ESB_DEFAULT_CONFIG;

	if (tx)
	{
		// config.protocol = ESB_PROTOCOL_ESB_DPL;
		// config.mode = ESB_MODE_PTX;
		config.event_handler = event_handler;
		// config.bitrate = ESB_BITRATE_2MBPS;
		config.crc = SWEEP_TEST ? ESB_CRC_OFF : ESB_CRC_16BIT;
		config.tx_output_power = CONFIG_2_SETTINGS_READ(CONFIG_2_RADIO_TX_POWER);
		config.retransmit_delay = 435;
#if CONFIG_BTF_DUT || SWEEP_TEST
		config.retransmit_count = 0;
#else
		config.retransmit_count = 1;
#endif
		config.tx_mode = ESB_TXMODE_MANUAL;
		config.payload_length = CONFIG_ESB_MAX_PAYLOAD_LENGTH;
		config.selective_auto_ack = true;
		// config.use_fast_ramp_up = false;
	}
	else
	{
		// config.protocol = ESB_PROTOCOL_ESB_DPL;
		config.mode = ESB_MODE_PRX;
		config.event_handler = event_handler;
		// config.bitrate = ESB_BITRATE_2MBPS;
		// config.crc = ESB_CRC_16BIT;
		config.tx_output_power = CONFIG_2_SETTINGS_READ(CONFIG_2_RADIO_TX_POWER);
		config.retransmit_delay = 435;
		config.retransmit_count = 0;
		// config.tx_mode = ESB_TXMODE_AUTO;
		config.payload_length = CONFIG_ESB_MAX_PAYLOAD_LENGTH;
		config.selective_auto_ack = true;
		// config.use_fast_ramp_up = false;
	}

	err = esb_init(&config);

	if (!err)
	{
		esb_set_base_address_0(base_addr_0);
		esb_set_base_address_1(base_addr_1);
		esb_set_prefixes(addr_prefix, ARRAY_SIZE(addr_prefix));
		esb_set_rf_channel(advertise ? ESB_PRIMARY_ADVERTISEMENT_CHANNEL : esb_channel);
	}
	else
	{
		k_msleep(2000);
		LOG_ERR("ESB initialization failed: %d", err);
		set_status(SYS_STATUS_CONNECTION_ERROR, true);
		esb_initialized = false;
		return err;
	}

	int32_t ch;
	esb_get_rf_channel(&ch);
	LOG_INF("Initialized ESB, %sX mode ch %d, address %08X", tx ? "T" : "R", ch, *((uint32_t *)&base_addr_1[0]));

	return 0;
}

void esb_set_channel(uint8_t ch)
{
	esb_channel = ch;
}

uint8_t esb_get_channel()
{
	return esb_channel;
}

void esb_deinitialize(void)
{
	if (esb_initialized)
	{
		esb_initialized = false;
		k_msleep(1); // wait for pending transmissions
		esb_stop_rx();
		esb_disable();
	}
}

void esb_set_addr_discovery(void)
{
	memcpy(base_addr_0, discovery_base_addr_0, sizeof(base_addr_0));
	memcpy(base_addr_1, discovery_base_addr_1, sizeof(base_addr_1));
	memcpy(addr_prefix, discovery_addr_prefix, sizeof(addr_prefix));
}

void esb_set_addr_paired(uint8_t *addr)
{
	uint8_t buf[6] = {0};
	memcpy(buf, addr, 6);
	uint8_t addr_buffer[16] = {0};
	for (int i = 0; i < 4; i++)
	{
		addr_buffer[i] = buf[i];
		addr_buffer[i + 4] = buf[i] + buf[4];
	}
	for (int i = 0; i < 8; i++)
		addr_buffer[i + 8] = buf[5] + i;
	for (int i = 0; i < 16; i++)
	{
		if (addr_buffer[i] == 0x00 || addr_buffer[i] == 0x55 || addr_buffer[i] == 0xAA) // Avoid invalid addresses (see nrf datasheet)
			addr_buffer[i] += 8;
	}
	memcpy(base_addr_1, addr_buffer + 4, sizeof(base_addr_1));
	memcpy(base_addr_0, discovery_base_addr_0, sizeof(base_addr_0));
	memcpy(addr_prefix, discovery_addr_prefix, sizeof(addr_prefix));
}

void esb_set_receiver_addr(uint64_t receiver_addr)
{
	esb_set_addr_paired((uint8_t *)&receiver_addr);
}

int esb_get_frequency(void)
{
	return 2400UL + esb_channel; // MHz
}

void esb_write_current()
{
	clocks_start();
	// Wait for our window to broadcast
	while (!esb_skip_tdma && !tdma_is_our_window())
		k_sleep(K_TICKS(1));				  // Spin wait?
	esb_flush_tx();							  // this will clear all transmissions even if they did not complete
	int ret = esb_write_payload(&tx_payload); // Add transmission to queue
	if (ret != 0)
	{
		LOG_ERR("Can't write payload: %d", ret);
		return;
	}
	tdma_tx_started();
#if FREQUENCY_HOPPING
	uint32_t timer = tdma_get_time_with_static_offset();
	uint32_t current_slot = tdma_get_slot(timer);
	esb_set_channel(ESB_ALLOWED_CHANNEL_BUNDLES[(current_slot) % 10]);
	esb_set_rf_channel(esb_channel);
#endif
	ret = esb_start_tx();
	if (ret != 0)
	{
		LOG_ERR("Can't start TX: %d", ret);
		return;
	}
}

void esb_write(uint8_t *data, uint8_t packet_sequnce, uint8_t data_length)
{
	if (!esb_initialized || (esb_get_tracker_state() != CONNECTED))
		return;
	tx_payload.pipe = 1; // using base address 1
	tx_payload.noack = false;
	tx_payload.length = data_length;
	memcpy(tx_payload.data, data, data_length);
	esb_write_current();
	last_packet_sequence = packet_sequnce;
	packets_sent++;
}

void esb_ping(uint64_t receiver_addr, uint8_t channel)
{
	ping_request.target = receiver_addr;
	ping_request.time = k_uptime_ticks();
	ping_request.channel = channel;
	ping_request.return_sate = esb_get_tracker_state();
	esb_set_tracker_state(SEND_PING);
}

void esb_send_ping()
{
	uint8_t ch = esb_get_channel();

	esb_set_channel(ping_request.channel);
	esb_initialize(true, false);

	uint64_t *addr = (uint64_t *)NRF_FICR->DEVICEADDR;
	tx_payload.data[1] = ESB_PACKET_CONTROL_PING;
	memcpy(&tx_payload.data[2], addr, 6);
	memcpy(&tx_payload.data[8], &ping_request.target, 6);
	tx_payload.pipe = 0; // Send ping on broadcast address

	esb_write_current();
	k_msleep(10);

	esb_set_channel(ch);
	esb_deinitialize();
	esb_set_tracker_state(ping_request.return_sate);
}

bool esb_ready(void)
{
	return esb_initialized && esb_get_tracker_state() == CONNECTED;
}

bool find_dongle()
{
	dongle_found = false;
	LOG_INF("Searching for our dongle %012llX...", (*(uint64_t *)&retained->paired_addr[0] >> 16) & 0xFFFFFFFFFFFF);
	clocks_allow_stopping(false);
	clocks_start();
	if (esb_initialize(false, true) != 0)
		return false;
	esb_start_rx();
	uint64_t start = k_uptime_get();
	while (!dongle_found && start + ESB_SEARCH_TIMEOUT > k_uptime_get())
	{
		k_msleep(20);
		if (esb_get_tracker_state() != FIND_DONGLE)
			return true;
	}
	return dongle_found;
}

void populate_connect_payload()
{
	uint64_t device_addr = *((uint64_t *)NRF_FICR->DEVICEADDR) & 0xFFFFFFFFFFFF;
	tx_payload.pipe = 1;
	tx_payload.noack = false;
	tx_payload.data[0] = 0;
	tx_payload.data[1] = ESB_PACKET_DONGLE_CONNECT;
	tx_payload.data[2] = connection_get_id();
	memcpy(&tx_payload.data[3], &device_addr, 6);
	tx_payload.data[9] = ESB_VERSION;
	tx_payload.data[10] = ESB_TRACKER_PROTOCOL;
}

void connect_to_dongle()
{
	// TODO : Fast connect if we just woke up
	// TODO : Frequency hopping
	clocks_allow_stopping(false);
	clocks_start();
	if (esb_initialize(true, false) != 0)
	{
		LOG_ERR("Can't start ESB when connecting to dongle, retrying dongle search...");
		esb_set_tracker_state(FIND_DONGLE);
		return;
	}
	uint64_t start = k_uptime_get();
	while (esb_get_tracker_state() == DONGLE_CONNECT && start + 1000 > k_uptime_get())
	{
		populate_connect_payload();
		esb_write_current();
		k_msleep(15);
	}
	if (esb_get_tracker_state() == DONGLE_CONNECT)
		esb_set_tracker_state(FIND_DONGLE);
}

bool should_raise_errors()
{
	return CONFIG_0_SETTINGS_READ(CONFIG_0_CONNECTION_OVER_HID) == 0 || get_status(SYS_STATUS_USB_CONNECTED) == 0;
}

void shutdown_unconnected()
{
	if (dongle_search_started == 0)
		return;
	bool use_shutdown = CONFIG_0_SETTINGS_READ(CONFIG_0_USER_SHUTDOWN);
	if (use_shutdown && should_raise_errors() && !get_status(SYS_STATUS_SERIAL_ACTIVE) && k_uptime_get_32() - dongle_search_started > CONFIG_3_SETTINGS_READ(CONFIG_3_CONNECTION_TIMEOUT_DELAY))
	{
		sys_request_system_off(false);
	}
}

static void esb_thread(void)
{
	// k_msleep(5000);
	clocks_start();
	clock_init_external();

	pairing_restore();
	esb_channel = retained->last_dongle_channel; // TODO Channel bundles?
	if (esb_channel != 0 && esb_get_tracker_state() == FIND_DONGLE)
	{
		dongle_found = true;
		esb_set_tracker_state(DONGLE_CONNECT);
	}
	tdma_set_our_window(retained->tdma_window);
	// TODO Restore TDMA timer & frequency hopping
	// But we need RTC for this...

#if SWEEP_TEST
	sweep_test_run();
#endif
#if CONFIG_BTF_DUT
	uint64_t last_dut_report = 0;
	uint8_t ping_number = 0;
#endif

	while (1)
	{
#if CONFIG_BTF_DUT
		if (esb_tracker_state != CONNECTED)
		{
			k_msleep(5000);
			esb_set_channel(50);
			esb_initialize(true, false);
			esb_skip_tdma = true;
			esb_set_tracker_state(CONNECTED);
		}
		else
		{
			if (last_dut_report + 1000 < k_uptime_get())
			{
				last_dut_report = k_uptime_get();
				LOG_INF("[DUT] Packets received: %d, packets lost: %d, sent: %d, repeats: %d, loss: %d%%", packets_received, rcv_packets_lost, packets_sent, rcv_packets_repeats,
						packets_received == 0 ? 0 : 100 * rcv_packets_lost / (packets_received + rcv_packets_lost));
				rcv_packets_lost = 0;
				packets_received = 0;
				rcv_packets_repeats = 0;
				packets_sent = 0;
			}
			while (!esb_is_idle())
				k_msleep(1);
			uint64_t *addr = (uint64_t *)NRF_FICR->DEVICEADDR;
			tx_payload.data[0] = ping_number++;
			last_packet_sequence = tx_payload.data[0];
			tx_payload.data[1] = ESB_PACKET_CONTROL_PING;
			tx_payload.noack = false;
			memcpy(&tx_payload.data[2], addr, 6);
			memcpy(&tx_payload.data[8], &ping_request.target, 6);
			tx_payload.pipe = 0; // Send ping on broadcast address
			esb_write_current();
			packets_sent++;
		}
		k_msleep(1);
		continue;
#endif
		switch (esb_tracker_state)
		{
		case PAIRING_REJECTED:
			// pairing_rejected_counter++;
			// Fall-trhough
		case NOT_PAIRED:
		case PAIRING_FIND_DONGLES:
			if (dongle_search_started == 0)
			{
				dongle_search_started = k_uptime_get_32();
			}
			if (!pairing_find_dongles_to_pair())
			{
				LOG_WRN("Pairing timeout");
				esb_set_tracker_state(PAIRING_ERROR);
			}
			else
			{
				dongle_search_started = 0;
			}
			break;
		case PAIRING_PICK_DONGLE:
			if (!pairing_pick_dongle_and_pair())
			{
				LOG_WRN("No dongles approved pairing");
				esb_set_tracker_state(PAIRING_FIND_DONGLES);
			}
			break;
		case FIND_DONGLE:
			if (dongle_search_started == 0)
			{
				dongle_search_started = k_uptime_get_32();
			}
			if (!find_dongle())
			{
				LOG_WRN("Couldn't find our dongle");
				esb_set_tracker_state(CONNECTION_ERROR);
			}
			else
			{
				dongle_search_started = 0;
			}
			break;
		case DONGLE_CONNECT:
			connect_to_dongle();
			break;
		case PAIRING_ERROR:
			if (!get_status(SYS_STATUS_CONNECTION_ERROR) && should_raise_errors())
				set_status(SYS_STATUS_CONNECTION_ERROR, true);
			shutdown_unconnected();
			esb_set_tracker_state(PAIRING_FIND_DONGLES);
			break;
		case CONNECTION_ERROR:
			if (!get_status(SYS_STATUS_CONNECTION_ERROR) && should_raise_errors())
				set_status(SYS_STATUS_CONNECTION_ERROR, true);
			clocks_allow_stopping(true);
			shutdown_unconnected();
			esb_set_tracker_state(FIND_DONGLE);
			break;
		case CONNECTED:
			clocks_allow_stopping(true);
			if (tx_errors >= TX_ERROR_THRESHOLD)
			{
				esb_set_tracker_state(CONNECTION_ERROR);
			}
			else if (tx_errors < TX_ERROR_THRESHOLD && get_status(SYS_STATUS_CONNECTION_ERROR))
			{
				set_status(SYS_STATUS_CONNECTION_ERROR, false);
			}
			if (!protocol_negociated)
			{
				connection_interface_register_connection(P_VERSION_LEGACY_2);
			}
			if (!queue_packet())
			{
				clocks_stop();
			}
			k_msleep(1); // Sleep less in CONNECTED state to send packets faster
			continue;
			break;
		case SEND_PING:
			esb_send_ping();
			break;
		default: // Other states are handled in a different place
			break;
		}
		pairing_save_retained();

		k_msleep(10);
	}
}