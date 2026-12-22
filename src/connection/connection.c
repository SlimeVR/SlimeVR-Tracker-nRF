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
#include "connection.h"
#include "util.h"
#include "esb.h"
#include "build_defines.h"
#include "hid.h"
#include "system/battery_tracker.h"
#include "system/clocks.h"
#include "protocolv2.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/crc.h>

LOG_MODULE_REGISTER(connection, LOG_LEVEL_INF);
struct k_msgq send_packets;

K_MSGQ_DEFINE(send_packets, sizeof(struct packet_t), 10, 1);

void connection_queue_packet(uint8_t *data, uint8_t length)
{
	if (length > sizeof(((struct packet_t *)0)->data))
	{
		LOG_ERR("Trying too queue too large packet: %d, packet id %d", length, data[0]);
	}
	struct packet_t packet;
	packet.length = length;
	memcpy(&packet.data, data, length);
	k_msgq_put(&send_packets, &packet, K_NO_WAIT);
}

void connection_motion_ack(uint8_t packet_sequence)
{

	// TODO Check if this sequence is from motion
}