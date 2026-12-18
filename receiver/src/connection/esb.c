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
#include "hid.h"
#include "tdma.h"
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/printk.h>
#include "rssi.h"
#include "messages.h"
#include "esb.h"
#include "nettests.h"

#if RSSI_SCAN || ED_SCAN
#include "rssi.h"
#endif

#define FREQUENCY_HOPPING false

LOG_MODULE_REGISTER(esb_event, LOG_LEVEL_INF);

static void esb_thread(void);
K_THREAD_DEFINE(esb_thread_id, 2048, esb_thread, NULL, NULL, NULL, ESB_THREAD_PRIORITY, 0, 0);

static inline uint64_t read_u48_le(const uint8_t *p)
{
	uint64_t v = 0;
	memcpy(&v, p, 6);
	return v;
}

static struct esb_payload rx_payload;
static struct esb_payload tx_payload_dongle_sate = ESB_EMPTY_PAYLOAD(0, 16);

static const uint8_t discovery_base_addr_0[4] = {0x62, 0x39, 0x8A, 0xF2};
static const uint8_t discovery_addr_prefix[8] = {0xFE, 0xFF, 0x29, 0x27, 0x09, 0x02, 0xB2, 0xD6};

static uint8_t base_addr_0[4], base_addr_1[4], addr_prefix[8] = {0};

static const uint8_t ESB_ALLOWED_CHANNEL_BUNDLES[] = {ESB_CHANNELS};
static uint8_t occupied_channels[sizeof(ESB_ALLOWED_CHANNEL_BUNDLES)] = {0};

static bool esb_initialized = false;
static bool esb_tx = false;
static bool esb_advertize = false;
static uint8_t esb_channel = ESB_RIMARY_ADVERTISEMENT_CHANNEL;
static bool accepts_pairing = true;
static uint8_t currentChannelBundle = 0;
static volatile enum esb_dongle_state dongle_state = CHANNEL_OCCUPANCY_CHECK;
static uint64_t channel_discovery_time = 0;
static volatile bool write_stored_trackers = false;
static struct ping_request_t ping_request;
uint8_t stored_trackers = 0;
uint64_t stored_tracker_addr[MAX_TRACKERS] = {0};
struct k_msgq tracker_queues[MAX_TRACKERS];
static char __aligned(4) queue_buffers[MAX_TRACKERS][ESB_TRACKER_QUEUE_SIZE * sizeof(tracker_packet_t)];
uint8_t last_rssi[MAX_TRACKERS] = {0};
static volatile uint32_t tracker_last_seen_ms[MAX_TRACKERS] = {0};

struct con_stat {
	uint8_t packets_received;
	uint8_t packets_lost;
	uint8_t windows_hit;
	uint8_t windows_missed;
	uint8_t last_packet_number;
	uint8_t repeat_packets;
	uint8_t max_gap;
	uint8_t last_rotation_packet;
	uint8_t max_rotation_gap;
};

// struct packet_stat {
// 	uint8_t tracker_id;
// 	uint32_t timer;
// 	uint8_t rcv_window;
// 	uint8_t corect_window;
// };

bool is_rotation_packet(uint8_t pid) {
	return pid == 1 || pid == 2 || pid == 4 || pid == 6 || pid == 7;
}

struct con_stat statistics[MAX_TRACKERS];
// struct packet_stat packets_statistics[2048];
// uint16_t next_packet_statistics = 0;

void esb_set_state(enum esb_dongle_state state) {
	enum esb_dongle_state old_state = dongle_state;
	dongle_state = state;
	LOG_INF("ESB state change: %d -> %d", old_state, state);
}

bool esb_wait_state_change(enum esb_dongle_state from_state, uint32_t timeout_ms) {
	uint64_t start = k_uptime_get();
	while(dongle_state == from_state && start + timeout_ms > k_uptime_get()) {
		k_msleep(1);
	}
	return dongle_state != from_state;
}

enum esb_dongle_state esb_get_state() {
	return dongle_state;
}

// Use this to generate ACK packet to send to tracker when we receive data from it
// Ideally, it should return as fast as possible
// WARNING Also must not execute any sys calls like sys_write and etc. or it will crash!
// TODO Split into multiple functions
void ack_handler(uint8_t *pdu_data, uint8_t data_length, uint32_t pipe_id, struct esb_payload *ack_payload, bool *has_ack_payload) {
	#if SWEEP_TEST
		return;
	#endif
	// Runs in Priority-1 RADIO ISR inside the 129 us RX->TX turnaround window:
	// MUST stay fast with zero LOG_* calls or sys calls!
	if (data_length < 3) {
		return;
	}
	uint8_t rssi = nrf_radio_rssi_sample_get(NRF_RADIO);
	const uint8_t packet_id = pdu_data[1];
	const uint8_t packet_number = pdu_data[0]; // Sequence number
	if(pipe_id == 0) {
		switch(packet_id) {
		case ESB_PACKET_CONTROL_PING:
			if(data_length < 14) {
				return;
			}
			uint64_t dongle_hwid = read_u48_le(&pdu_data[8]);
#if !CONFIG_BTF_DUT
			uint64_t local_hwid = read_u48_le((const uint8_t *)NRF_FICR->DEVICEADDR);
			if(dongle_hwid != local_hwid) {
				return; // Not our ping
			}
#endif
			memcpy(&ack_payload->data[8], &dongle_hwid, 6);
			ack_payload->data[0] = packet_number;
			ack_payload->data[1] = ESB_PACKET_CONTROL_PONG;
			uint64_t tracker_hwid = read_u48_le(&pdu_data[2]);
			memcpy(&ack_payload->data[2], &tracker_hwid, 6);
			ack_payload->length = 14;
			*has_ack_payload = true;
#if CONFIG_BTF_DUT
			esb_packet_stat(0, packet_number, packet_id, true);
#endif
			return;
		}
	} else {
		const uint8_t tracker_id = pdu_data[2];
		ack_payload->data[0] = packet_number;
		switch(packet_id) {
		case ESB_PACKET_CONTROL_PAIR_REQEST:
			if(data_length < 15) {
				return;
			}
			ack_payload->data[1] = ESB_PACKET_CONTROL_PAIR_RESPONSE;
			uint64_t tracker_hwid = read_u48_le(&pdu_data[3]);
			uint8_t response;
			if(esb_get_state() != ACTIVE || !accepts_pairing)
				response = ESB_STATUS_NOT_ACCEPTING;
			else if(rssi > ESB_RSSI_PAIRING_SIGNAL_STRENGTH)
				response = ESB_STATUS_WEAK_SIGNAL;
			else
				response = esb_add_pair(tracker_hwid);
			ack_payload->data[2] = response;
			uint64_t local_hwid = read_u48_le((const uint8_t *)NRF_FICR->DEVICEADDR);
			memcpy(&ack_payload->data[3], &local_hwid, 6);
			memcpy(&ack_payload->data[9], &tracker_hwid, 6);
			ack_payload->length = 15;
			*has_ack_payload = true;
			return;
		case ESB_PACKET_DONGLE_CONNECT:
			if(data_length < 11) {
				return;
			}
			ack_payload->data[1] = ESB_PACKET_DONGLE_CONNECT_REPLY;
			tracker_hwid = read_u48_le(&pdu_data[3]);
			memcpy(&ack_payload->data[3], &tracker_hwid, 6);
			uint8_t real_tracker_id = esb_get_tracker_id(tracker_hwid);
			if(real_tracker_id == WRONG_TRACKER_ID) {
				ack_payload->data[2] = ESB_STATUS_NOT_PAIRED;
				ack_payload->data[9] = ESB_VERSION;
				ack_payload->data[10] = PROTOCOL_VERSION;
				ack_payload->length = 11;
			} else {
				uint8_t tracker_window = tdma_get_or_allocate_tracker_window(real_tracker_id);
				if(tracker_window == TDMA_WRONG_WINDOW) {
					ack_payload->data[2] = ESB_STATUS_NO_SLOTS;
					ack_payload->data[9] = ESB_VERSION;
					ack_payload->data[10] = PROTOCOL_VERSION;
					ack_payload->length = 11;
				} else {
					uint32_t tdma_timer = tdma_get_timer();
					ack_payload->data[2] = real_tracker_id;
					// Extended 14-byte reply appends window & tdma_timer for instant collision-free WOM wake sync
					ack_payload->data[9] = tracker_window;
					memcpy(&ack_payload->data[10], &tdma_timer, sizeof(tdma_timer));
					ack_payload->length = 14;
				}
			}
			*has_ack_payload = true;
			return;
		}
		// Check tracker's timing window and send its offset for TDMA
		uint32_t tdma_timer = tdma_get_timer();
		uint8_t tracker_window = 0;
		if(tracker_id >= MAX_TRACKERS) {
			// Not a valid tracker packet, skip
			return;
		}
		tracker_window = tdma_get_tracker_window(tracker_id);
		if(tracker_window == TDMA_WRONG_WINDOW) {
			// Tracker isn't assigned a window, ask it to send connect packet
			ack_payload->data[1] = ESB_PACKET_DONGLE_RECONNECT;
			ack_payload->data[2] = ESB_VERSION;
			ack_payload->data[3] = PROTOCOL_VERSION;
			ack_payload->length = 4;
			*has_ack_payload = true;
			return;
		}
		uint32_t current_slot = tdma_get_slot(tdma_timer);
		uint8_t current_window = tdma_get_window(current_slot);
		uint32_t seen_ms = k_uptime_get_32();
		tracker_last_seen_ms[tracker_id] = seen_ms ? seen_ms : 1;
		bool window_hit = !tdma_is_dongle_window(current_slot) && (current_window == tracker_window);
		bool sending_data = false;
		if(window_hit) {
			// Tracker sent data at the correct time, we can send data to it if we have
			if (k_msgq_num_used_get(&tracker_queues[tracker_id]) > 0)
			{
				tracker_packet_t packet;
				if (k_msgq_get(&tracker_queues[tracker_id], &packet, K_NO_WAIT) == 0 &&
				    packet.length > 0 && packet.length <= CONFIG_ESB_MAX_PAYLOAD_LENGTH) {
					memcpy(ack_payload->data, packet.data, packet.length);
					ack_payload->data[0] = packet_number; // preserve tracker sequence number for motion_ack!
					ack_payload->length = packet.length;
					*has_ack_payload = true;
					sending_data = true;
				}
			}
		}
		if(!sending_data) {
			// Send Window Info (235)
			ack_payload->data[1] = ESB_PACKET_CONTROL_WINDOW_INFO;
			ack_payload->data[2] = tracker_window;
			memcpy(&ack_payload->data[3], &tdma_timer, sizeof(tdma_timer));
			ack_payload->data[7] = 0; // For future: next channel
			ack_payload->length = 8;
			*has_ack_payload = true;
		}

		esb_packet_stat(tracker_id, packet_number, packet_id, window_hit);
	}
}

void esb_packet_stat(uint8_t tracker_id, uint8_t packet_number, uint8_t packet_id, bool window_hit) {
	struct con_stat* stat = &statistics[tracker_id];

	if(packet_number != stat->last_packet_number) {
		stat->packets_received++;
		if(window_hit)
			stat->windows_hit++;
		else
			stat->windows_missed++;

		uint8_t diff = packet_number - stat->last_packet_number;
		stat->packets_lost += diff - 1;
		stat->last_packet_number = packet_number;
		stat->max_gap = MAX(stat->max_gap, diff - 1);
		if(is_rotation_packet(packet_id)) {
			uint8_t r_diff = packet_number - stat->last_rotation_packet;
			stat->max_rotation_gap = MAX(stat->max_rotation_gap, r_diff - 1);
			stat->last_rotation_packet = packet_number;
		}
	} else {
		stat->repeat_packets++;
	}
}

// TODO Split into multiple functions
void event_handler(struct esb_evt const *event)
{
	switch (event->evt_id)
	{
	case ESB_EVENT_TX_SUCCESS:
		LOG_DBG("TX SUCCESS");
		break;
	case ESB_EVENT_TX_FAILED:
		LOG_DBG("TX FAILED");
		break;
	case ESB_EVENT_RX_RECEIVED:
		LOG_DBG("RX");
		int err = 0;
		while (!err) // zero, rx success
		{
			err = esb_read_rx_payload(&rx_payload);
			if (err == -ENODATA) {
				return;
			} else if (err) {
				LOG_WRN("Error while reading rx packet: %d", err);
				return;
			}
			if(rx_payload.length < 3) {
#if SWEEP_TEST
				sweep_short_packet();
#else
				LOG_WRN("Too short packet received");
#endif
				continue;
			}

			if(rx_payload.pipe == 0 && rx_payload.data[0] == 0xCD && rx_payload.data[1] == 3) {
				if (rx_payload.length >= 8) {
					uint64_t dongle_hwid = read_u48_le(&rx_payload.data[2]);
					LOG_WRN("Outdated Dongle Status packet received during normal operation from %012llX on channel %d. Expect interference.", dongle_hwid, esb_channel);
				}
				continue;
			}

			if(rx_payload.data[1] > ESB_PACKET_DONGLE_PACKETS) {
				// Packet for dongle received
				switch(rx_payload.data[1]) {
				case ESB_PACKET_CONTROL_DONGLE_STATUS:
					#if SWEEP_TEST
						continue;
					#endif
					if(rx_payload.length < 11) {
						LOG_ERR("Too short packet received");
						continue;
					}
					uint64_t dongle_hwid = read_u48_le(&rx_payload.data[2]);
					uint8_t channel = rx_payload.data[8];
					for(int i = 0; i < sizeof(occupied_channels); ++i) {
						if(occupied_channels[i] == 0) {
							occupied_channels[i] = channel;
							LOG_INF("Found neighboring dongle %012llX on channel %d with RSSI -%d", dongle_hwid, channel, rx_payload.rssi);
							break;
						} else if(occupied_channels[i] == channel) {
							break;
						}
					}
					if(occupied_channels[sizeof(occupied_channels) - 1] != 0) {
						LOG_ERR("No empty channels left on the air, terminating search.");
						dongle_state = NO_CHANNELS;
						return;
					}
				break;
				case ESB_PACKET_CONTROL_TEST:
					sweep_control_test_rcvd(rx_payload);
				break;
				case ESB_PACKET_DONGLE_CONNECT:
				case ESB_PACKET_CONTROL_PAIR_REQEST:
				case ESB_PACKET_CONTROL_PING:
					// Handled in ack handler
				break;
				case ESB_PACKET_CONTROL_PONG:
					if(rx_payload.length < 14) {
						LOG_WRN("Short PONG packet received: %d byes", rx_payload.length);
						continue;
					}
					if(ping_request.target != 0) {
						uint64_t sorce_hwid = read_u48_le(&rx_payload.data[2]);
						uint64_t target_hwid = read_u48_le(&rx_payload.data[8]);
						uint64_t local_hwid = read_u48_le((const uint8_t *)NRF_FICR->DEVICEADDR);
						if(ping_request.target == target_hwid && sorce_hwid == local_hwid) {
							LOG_INF("PONG packet received from %012llX, RSSI %d, time %d ticks", sorce_hwid, rx_payload.rssi, (int) (k_uptime_ticks() - ping_request.time));
							ping_request.target = 0;
						}
					}
					continue;
				default:
					#if !SWEEP_TEST
						LOG_INF("Control packet %d received", rx_payload.data[1]);
					#endif
				}
				continue;
			}

			if(rx_payload.pipe != 0) {
				uint8_t tracker_id = rx_payload.data[2];
				if (tracker_id >= stored_trackers) // not a stored tracker
					continue;
				if(tdma_get_tracker_window(tracker_id) == TDMA_WRONG_WINDOW) // Tracker doesn't have a window, refuse its packets
					continue;
				last_rssi[tracker_id] = rx_payload.rssi;
				// Legacy packets
				if (rx_payload.length >= 17 && rx_payload.data[1] < 8) {
					if(rx_payload.data[1] == 3) { // status
						// Snapshot & clear statistics atomically against Priority-1 RADIO ISR
						unsigned int key = irq_lock();
						struct con_stat snap = statistics[tracker_id];
						statistics[tracker_id].packets_lost = 0;
						statistics[tracker_id].packets_received = 0;
						statistics[tracker_id].windows_hit = 0;
						statistics[tracker_id].windows_missed = 0;
						statistics[tracker_id].repeat_packets = 0;
						statistics[tracker_id].max_gap = 0;
						statistics[tracker_id].max_rotation_gap = 0;
						irq_unlock(key);
						rx_payload.data[5] = snap.packets_received;
						rx_payload.data[6] = snap.packets_lost;
						rx_payload.data[7] = snap.windows_hit;
						rx_payload.data[8] = snap.windows_missed;
						rx_payload.data[13] = snap.repeat_packets;
						rx_payload.data[14] = snap.max_gap;
					}
					if(rx_payload.data[1] != 1 && rx_payload.data[1] != 4)
						rx_payload.data[16] = rx_payload.rssi;
					hid_write_packet_n(rx_payload.data + 1, 16); // write to hid endpoint
				} else {
					if(rx_payload.data[1] == 8 && rx_payload.length >= 4)
						rx_payload.data[3] = rx_payload.rssi;
					hid_write_packet_n(rx_payload.data, rx_payload.length); // write to hid endpoint
				}
			}
		}
	}
}

void esb_tracker_message(uint8_t * data, int length) {
	if(length < 3 || length > ESB_TRACKER_PACKET_MAX_LENGTH)
		return;
	uint8_t tracker_id = data[2];
	if(tracker_id == 201) {
		// Special case when the tracker is the dongle
		hid_dongle_message(data, length);
		return;
	}
	LOG_INF("Received data for Tracker ID %d", tracker_id);
	tracker_packet_t message;
	message.length = length;
	memcpy(&message.data, data, length);
	if(tracker_id == 255) { // Send to all connected trackers
		for(int i = 0; i < MAX_TRACKERS; ++i) {
			if(tdma_get_tracker_window(i) != TDMA_WRONG_WINDOW)
				k_msgq_put(&tracker_queues[i], &message, K_NO_WAIT);
		}
	} else if(tdma_get_tracker_window(tracker_id) != TDMA_WRONG_WINDOW) {
		k_msgq_put(&tracker_queues[tracker_id], &message, K_NO_WAIT);
	}
}

void esb_ping(uint64_t receiver_addr, uint8_t channel) {
	ping_request.target = receiver_addr;
	ping_request.time = k_uptime_ticks();
	ping_request.channel = channel;
	ping_request.return_state = esb_get_state();
	esb_set_state(SEND_PING);
}

static int esb_broadcast_tracker_cmd(uint8_t packet_id, const char *label, const char *note, int target_id) {
	if (esb_get_state() != ACTIVE) {
		printk("Receiver is not active yet, try again in a moment.\n");
		return 0;
	}

	uint32_t now = k_uptime_get_32();
	bool queued[MAX_TRACKERS] = {false};
	int queued_count = 0;

	int start_id = (target_id < 0) ? 0 : target_id;
	int end_id = (target_id < 0) ? (MAX_TRACKERS - 1) : target_id;
	if (start_id < 0 || end_id >= MAX_TRACKERS) {
		printk("Invalid tracker ID (valid range: 0..%d)\n", MAX_TRACKERS - 1);
		return 0;
	}

	for (int i = start_id; i <= end_id; ++i) {
		uint32_t last_seen = tracker_last_seen_ms[i];
		if (tdma_get_tracker_window(i) == TDMA_WRONG_WINDOW || last_seen == 0 || (now - last_seen) > 5000) {
			continue;
		}
		tracker_packet_t msg = {0};
		msg.length = 3;
		msg.data[0] = 0;
		msg.data[1] = packet_id;
		msg.data[2] = (uint8_t)i;
		if (k_msgq_put(&tracker_queues[i], &msg, K_NO_WAIT) == 0) {
			queued[i] = true;
			queued_count++;
		}
	}

	if (queued_count == 0) {
		printk("No active trackers found (make sure trackers are powered on).\n");
		return 0;
	}

	// Wait up to 1.5 s for active/low-power trackers to pick up the ACK command
	uint32_t wait_start = k_uptime_get_32();
	while ((k_uptime_get_32() - wait_start) < 1500) {
		bool any_pending = false;
		for (int i = start_id; i <= end_id; ++i) {
			if (queued[i] && k_msgq_num_used_get(&tracker_queues[i]) > 0) {
				any_pending = true;
				break;
			}
		}
		if (!any_pending) {
			break;
		}
		k_msleep(25);
	}

	int delivered = 0;
	printk("%s delivered to:", label);
	for (int i = start_id; i <= end_id; ++i) {
		if (!queued[i]) {
			continue;
		}
		if (k_msgq_num_used_get(&tracker_queues[i]) == 0) {
			printk(" #%d", i);
			delivered++;
		} else {
			// Purge undelivered command so a powered-off tracker never executes it later
			k_msgq_purge(&tracker_queues[i]);
		}
	}
	if (delivered == 0) {
		printk(" none");
	}
	printk(" (%d/%d active).%s\n", delivered, queued_count, note);
	return delivered;
}

int esb_calibrate_trackers(int target_id) {
	return esb_broadcast_tracker_cmd(
		ESB_PACKET_CALIBRATE_GYRO,
		"Gyro-only ZRO calibration",
		" Keep rack still for ~4 seconds!",
		target_id);
}

int esb_shutdown_trackers(int target_id) {
	return esb_broadcast_tracker_cmd(
		ESB_PACKET_SHUTDOWN,
		"Shutdown command",
		" Trackers are powering off.",
		target_id);
}

int clocks_start(void) {
	int err;
	int res;
	struct onoff_manager *clk_mgr;
	struct onoff_client clk_cli;
	int fetch_attempts = 0;

	clk_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
	if (!clk_mgr)
	{
		LOG_ERR("Unable to get the Clock manager");
		return -ENXIO;
	}

	sys_notify_init_spinwait(&clk_cli.notify);

	err = onoff_request(clk_mgr, &clk_cli);
	if (err < 0)
	{
		LOG_ERR("Clock request failed: %d", err);
		return err;
	}

	do
	{
		err = sys_notify_fetch_result(&clk_cli.notify, &res);
		if (!err && res)
		{
			LOG_ERR("Clock could not be started: %d", res);
			return res;
		}
		if (err && ++fetch_attempts > 10000) {
			LOG_WRN("Unable to fetch Clock request result: %d", err);
			return err;
		}
	} while (err);

	LOG_DBG("HF clock started");
	return 0;
}

void esb_deinitialize() {
	if(!esb_initialized)
		return;
	esb_initialized = false;
	esb_stop_rx();
	esb_disable();
}

int esb_initialize(bool tx, bool advertize)
{
	if(esb_initialized) {
		if(tx == esb_tx && advertize == esb_advertize) {
			if(advertize)
				return 0; // Don't switch channel in advertize mode
			uint32_t current_channel = 0;
			esb_get_rf_channel(&current_channel);
			if(esb_channel == current_channel)
				return 0;
		}
		esb_deinitialize();
	}
	esb_tx = tx;
	esb_advertize = advertize;
	esb_initialized = true;
	int err;

	struct esb_config config = ESB_DEFAULT_CONFIG;

	if (tx)
	{
		// config.protocol = ESB_PROTOCOL_ESB_DPL;
		// config.mode = ESB_MODE_PTX;
		config.event_handler = event_handler;
		// config.bitrate = ESB_BITRATE_2MBPS;
		// config.crc = ESB_CRC_16BIT;
		config.tx_output_power = CONFIG_RADIO_TX_POWER;
		config.retransmit_delay = 435;
		config.retransmit_count = 0;
		config.tx_mode = ESB_TXMODE_MANUAL;
		// config.payload_length = 32;
		config.selective_auto_ack = true;
		// config.use_fast_ramp_up = false;
		config.ack_handler = ack_handler;
	}
	else
	{
		// config.protocol = ESB_PROTOCOL_ESB_DPL;
		config.mode = ESB_MODE_PRX;
		config.event_handler = event_handler;
		// config.bitrate = ESB_BITRATE_2MBPS;
		config.crc = SWEEP_TEST ? ESB_CRC_OFF : ESB_CRC_16BIT;
		config.tx_output_power = CONFIG_RADIO_TX_POWER;
		config.retransmit_delay = 435;
		// config.retransmit_count = 0;
		// config.tx_mode = ESB_TXMODE_AUTO;
		// config.payload_length = 32;
		config.selective_auto_ack = true;
		// config.use_fast_ramp_up = false;
		config.ack_handler = ack_handler;
	}

	err = esb_init(&config);

	if (!err)
	{
		esb_set_base_address_0(base_addr_0);
		esb_set_base_address_1(base_addr_1);
		esb_set_prefixes(addr_prefix, ARRAY_SIZE(addr_prefix));
		esb_set_rf_channel(advertize ? ESB_RIMARY_ADVERTISEMENT_CHANNEL : esb_channel);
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
	if(!tx) {
		err = esb_start_rx();
		if(err) {
			k_msleep(2000);
			LOG_ERR("ESB start RX failed: %d", err);
			set_status(SYS_STATUS_CONNECTION_ERROR, true);
			esb_initialized = false;
			return err;
		}
	}
	LOG_DBG("Initialized ESB, %sX mode ch %d, address %08X", tx ? "T" : "R", ch, *((uint32_t *) &base_addr_1[0]));
	esb_initialized = true;
	return 0;
}

inline void esb_set_addr(void)
{
	// Generate addresses from device address
	uint64_t *addr = (uint64_t *)NRF_FICR->DEVICEADDR; // Use device address as unique identifier (although it is not actually guaranteed, see datasheet)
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

int esb_get_frequency(void) {
	uint32_t channel;
	esb_get_rf_channel(&channel);
	return 2400UL + channel; // MHz
}

uint8_t esb_add_pair(uint64_t addr)
{
	if(addr == 0)
		return ESB_STATUS_ERROR;
	unsigned int key = irq_lock();
	int id = stored_trackers;
	for (int i = 0; i < stored_trackers; i++) // Check if the device is already stored
	{
		if (stored_tracker_addr[i] == addr)
		{
			id = i;
			break;
		}
	}
	if (id == stored_trackers)
	{
		if (id >= (int)(sizeof(stored_tracker_addr) / sizeof(stored_tracker_addr[0]))) {
			irq_unlock(key);
			return ESB_STATUS_NO_SLOTS;
		}
		stored_tracker_addr[id] = addr;
		stored_trackers++;
		write_stored_trackers = true;
	}
	irq_unlock(key);
	return id;
}

uint8_t esb_get_tracker_id(uint64_t addr) {
	for (int i = 0; i < stored_trackers; i++) {
		if (stored_tracker_addr[i] == addr) {
			return i;
		}
	}
	return WRONG_TRACKER_ID;
}

void esb_clear(void)
{
	unsigned int key = irq_lock();
	stored_trackers = 0;
	memset(stored_tracker_addr, 0, sizeof(stored_tracker_addr));
	tdma_init();
	write_stored_trackers = false;
	irq_unlock(key);
	sys_write(STORED_TRACKERS, NULL, &stored_trackers, sizeof(stored_trackers));
	LOG_INF("NVS Reset");
}

bool is_dongle_window() {
	uint32_t tdma_timer = tdma_get_timer();
	uint32_t current_slot = tdma_get_slot(tdma_timer);
	return tdma_is_dongle_window(current_slot);
}

void prepare_dongle_sate_packet() {
	tx_payload_dongle_sate.noack = true;
	tx_payload_dongle_sate.pipe = 0;
	tx_payload_dongle_sate.length = 16;
	tx_payload_dongle_sate.data[0] = 0; // Sequence is always 0
	tx_payload_dongle_sate.data[1] = ESB_PACKET_CONTROL_DONGLE_STATUS;
	uint64_t local_hwid = read_u48_le((const uint8_t *)NRF_FICR->DEVICEADDR);
	memcpy(&tx_payload_dongle_sate.data[2], &local_hwid, 6);
	tx_payload_dongle_sate.data[8] = ESB_ALLOWED_CHANNEL_BUNDLES[currentChannelBundle];

	uint8_t accepts_new_trackers = ((accepts_pairing && esb_get_state() == ACTIVE && stored_trackers < MAX_TRACKERS) ? 1 : 0) << 0;
	uint8_t force_pairing_flag = (0) << 1;
	tx_payload_dongle_sate.data[9] = accepts_new_trackers | force_pairing_flag; // Dongle state flags

	uint32_t tdma_timer = tdma_get_timer();
	memcpy(&tx_payload_dongle_sate.data[10], &tdma_timer, sizeof(tdma_timer));
	tx_payload_dongle_sate.data[14] = ESB_VERSION;
	tx_payload_dongle_sate.data[15] = PROTOCOL_VERSION;
}

void prepare_ping_packet() {
	tx_payload_dongle_sate.noack = false;
	tx_payload_dongle_sate.length = 14;
	tx_payload_dongle_sate.data[0] = 0; // Sequence is always 0
	tx_payload_dongle_sate.data[1] = ESB_PACKET_CONTROL_PING;
	uint64_t local_hwid = read_u48_le((const uint8_t *)NRF_FICR->DEVICEADDR);
	memcpy(&tx_payload_dongle_sate.data[2], &local_hwid, 6);
	memcpy(&tx_payload_dongle_sate.data[8], &ping_request.target, 6);
	tx_payload_dongle_sate.pipe = 0; // Send ping on broadcast address
}

void esb_set_channel(uint8_t ch) {
	esb_channel = ch;
}

uint8_t esb_get_channel() {
	return esb_channel;
}

void use_channel(uint8_t bundle_id) {
	currentChannelBundle = bundle_id;
	esb_set_channel(ESB_ALLOWED_CHANNEL_BUNDLES[bundle_id]);
}

void pick_channels() {
	memset(occupied_channels, 0, sizeof(occupied_channels));
	esb_initialize(false, true);
	channel_discovery_time = k_uptime_get() + ESB_CHANNEL_DISCOVERY_TIME;
	while(esb_get_state() == CHANNEL_OCCUPANCY_CHECK && channel_discovery_time > k_uptime_get()) {
		// Listen to advertisement packets and wait for our spot
		k_msleep(10);
	}
	if(esb_get_state() == CHANNEL_OCCUPANCY_CHECK)
		esb_set_state(CHANNEL_ENERGY_SCAN);
}

void scan_channels() {
	if(esb_get_state() == CHANNEL_ENERGY_SCAN) {
		esb_deinitialize();
		// Enable SKY66112 FEM LNA during energy detection so 2.4 GHz Wi-Fi interference is actually visible!
		ed_fem_lna_enable(true);
		ed_configure_radio();
		LOG_INF("Scanning channels for occupancy (LNA active)..");
		uint8_t found_channel = 255;
		uint32_t channel_energy = UINT32_MAX;
		for(int i = 0; i < sizeof(ESB_ALLOWED_CHANNEL_BUNDLES); ++i) {
			int channel = ESB_ALLOWED_CHANNEL_BUNDLES[i];
			bool occupied = false;
			for(int j = 0; j < sizeof(occupied_channels); ++j) {
				if(occupied_channels[j] == 0) {
					break;
				}
				if(ESB_ALLOWED_CHANNEL_BUNDLES[i] == occupied_channels[j]) {
					occupied = true;
					break;
				}
			}
			if(!occupied) {
				// Fixed unbiased dwell (~25 ms/ch: 25 x 1 ms ED bursts) across all candidate channels
				uint32_t energy = 0;
				for(int it = 0; it < 25; ++it) {
					energy += ed_scan_channel_fast(channel, 7);
				}
				LOG_INF("Channel %d, energy %u", channel, energy);
				if(energy < channel_energy) {
					channel_energy = energy;
					found_channel = i;
					if(energy == 0) {
						break;
					}
				}
			}
			if(esb_get_state() != CHANNEL_ENERGY_SCAN) {
				LOG_INF("Dongle state changed, breaking channel search...");
				break;
			}
		}
		ed_fem_lna_enable(false);
		if(found_channel != 255) {
			LOG_INF("Selected cleanest channel %d (id %d, energy %u)", ESB_ALLOWED_CHANNEL_BUNDLES[found_channel], found_channel, channel_energy);
			use_channel(found_channel);
			if(esb_get_state() == CHANNEL_ENERGY_SCAN)
				esb_set_state(ACTIVE);
		} else {
			LOG_WRN("No empty channel found");
			if(esb_get_state() == CHANNEL_ENERGY_SCAN)
				esb_set_state(NO_CHANNELS);
		}
	}
}

void esb_send_ping() {
	uint8_t ch = esb_get_channel();

	esb_set_channel(ping_request.channel);
	uint8_t ret = esb_initialize(true, false);
	if(ret == 0) {
		prepare_ping_packet();

		esb_write_payload(&tx_payload_dongle_sate);
		esb_start_tx();
		for (int w = 0; w < 32 && !esb_is_idle(); w++)
			k_sleep(K_TICKS(1));
		k_msleep(10);
	} else {
		LOG_ERR("Cancelling ping, err %d", ret);
	}
	esb_set_channel(ch);
	esb_set_state(ping_request.return_state);
}

void esb_run_active() {
	static bool was_dongle_window = false;
	static uint8_t status_timing_shift = 0;
#if FREQUENCY_HOPPING
	static uint32_t last_slot = 0;
	static uint32_t current_slot = 0;
	while(last_slot == current_slot) {
		k_sleep(K_TICKS(1));
		current_slot = tdma_get_slot(tdma_get_timer());
	}
	last_slot = current_slot;
#endif
#if CONFIG_BTF_DUT
	LOG_INF("[DUT] Packets received: %d, packets lost: %d, repeats: %d. Loss: %d%%", statistics[0].packets_received, statistics[0].packets_lost, statistics[0].repeat_packets,
		statistics[0].packets_received == 0 ? 0 : 100 * statistics[0].packets_lost / (statistics[0].packets_lost + statistics[0].packets_received));
	statistics[0].packets_lost = 0;
	statistics[0].packets_received = 0;
	statistics[0].repeat_packets = 0;
	k_msleep(1000);
	continue;
#endif
	uint32_t timer = tdma_get_timer();
	uint32_t slot = tdma_get_slot(timer);
	if (tdma_is_dongle_window(slot)) {
		if (!was_dongle_window) {
			// Guard band (16 ticks = ~488 us into slot 0) so Window 9's slot-1023 ACK & RX FIFO drain cleanly
			if (timer < 16) {
				k_sleep(K_CYC(16 - timer));
			}
			was_dongle_window = true;

			esb_initialize(true, true);

			for (int i = 0; i < 3; ++i) {
				prepare_dongle_sate_packet();
				esb_write_payload(&tx_payload_dongle_sate);
				esb_start_tx();
				for (int w = 0; w < 32 && !esb_is_idle(); w++)
					k_sleep(K_TICKS(1));
				if (i < 2) {
					k_sleep(K_TICKS(1 + (status_timing_shift++ % 3)));
				}
			}
			// Switch back to RX on data channel IMMEDIATELY (~t=1.8 ms, >2 ms before Window 0 at t=3.91 ms!)
			esb_initialize(false, false);
			if (!is_dongle_window()) {
				LOG_WRN("Took too long in dongle window!");
			}
		}
	} else {
		esb_initialize(false, false);
		was_dongle_window = false;
#if FREQUENCY_HOPPING
		esb_stop_rx();
		currentESBChannel = ESB_ALLOWED_CHANNEL_BUNDLES[(current_slot) % 10];
		esb_set_rf_channel(currentESBChannel);
		esb_start_rx();
#endif
	}
}

static void esb_thread(void) {
#if SWEEP_TEST || RSSI_SCAN || ED_SCAN || CONFIG_BTF_DUT
	k_msleep(5000);
#endif
	for (int i = 0; i < MAX_TRACKERS; i++)
    {
        k_msgq_init(&tracker_queues[i], queue_buffers[i], sizeof(tracker_packet_t), ESB_TRACKER_QUEUE_SIZE);
    }
	tdma_init();
	clocks_start();

	sys_read(STORED_TRACKERS, &stored_trackers, sizeof(stored_trackers));
	if (stored_trackers > MAX_TRACKERS) {
		LOG_WRN("Stored tracker count %d exceeds MAX_TRACKERS (%d), clamping", stored_trackers, MAX_TRACKERS);
		stored_trackers = MAX_TRACKERS;
		sys_write(STORED_TRACKERS, NULL, &stored_trackers, sizeof(stored_trackers));
	}
	for (int i = 0; i < stored_trackers; i++)
		sys_read(STORED_ADDR_0 + i, &stored_tracker_addr[i], sizeof(stored_tracker_addr[0]));
	LOG_INF("%d/%d devices stored", stored_trackers, MAX_TRACKERS);

#if RSSI_SCAN || ED_SCAN
	scan_print_sweep();
#endif

	esb_set_addr();
#if SWEEP_TEST
	sweep_run();
#endif

#if CONFIG_BTF_DUT
	esb_channel = 50;
	esb_initialize(false, false);
	esb_start_rx();
	dongle_state = ACTIVE;
#endif

	set_led(SYS_LED_PATTERN_ACTIVE_PERSIST, SYS_LED_PRIORITY_SYSTEM);

	while(1) {
		if(write_stored_trackers) {
			write_stored_trackers = false;
			for (int i = 0; i < stored_trackers; i++)
				sys_write(STORED_ADDR_0 + i, NULL, &stored_tracker_addr[i], sizeof(stored_tracker_addr[0]));
			sys_write(STORED_TRACKERS, NULL, &stored_trackers, sizeof(stored_trackers));
		}
		switch(esb_get_state()) {
			case CHANNEL_OCCUPANCY_CHECK:
				pick_channels();
			break;
			case CHANNEL_ENERGY_SCAN:
				scan_channels();
			break;
			case ACTIVE:
			case PONG:
				esb_run_active();
				// Sleep cleanly toward next beacon (t=16 ticks) in <=20 ms steps so state changes & NVS saves stay responsive
				{
					uint32_t now_t = tdma_get_timer();
					uint32_t ticks_to_beacon = (16u - now_t) & TDMA_TIMER_MASK;
					if (ticks_to_beacon > 655u) {
						k_msleep(20);
					} else if (ticks_to_beacon > 1u) {
						k_sleep(K_CYC(ticks_to_beacon));
					} else {
						k_sleep(K_TICKS(1));
					}
				}
				continue;
			break;
			case SEND_PING:
				esb_send_ping();
			break;
			case NO_CHANNELS:
				k_msleep(10000); // Retry in 10 seconds
				if(esb_get_state() == NO_CHANNELS)
					esb_set_state(CHANNEL_OCCUPANCY_CHECK);
			break;
			case SUSPENDED:
				esb_deinitialize();
			break;
		}
		k_msleep(1);
	}
}
