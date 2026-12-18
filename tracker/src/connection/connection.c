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
#include "system/power.h"
#include "system/status.h"
#include "sensor/calibration.h"

#include <math.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

#define ALWAYS_SEND false

static uint8_t tracker_id, batt, batt_v, sensor_temp, imu_id, mag_id, tracker_status, tracker_button;
static uint8_t tracker_svr_status = SVR_STATUS_OK;
static float sensor_q[4], sensor_a[3], sensor_m[3];

static uint8_t raw_data_buffer[ESB_PACKET_MAX_SIZE] = {0};
static uint8_t *data_buffer = &raw_data_buffer[1];
static uint8_t data_buffer_position = 0;
static int64_t last_data_time = 0;
static uint8_t packet_sequence = 0;
static bool allow_packet_bundling = false; // Can only be used with new server and dongle
static volatile bool motion_acked = false;
static enum esb_protocol_version server_protocol = P_VERSION_LEGACY;
static int64_t last_device_info_time = -10000;
static int64_t last_info_time = -10000;
static int64_t last_info2_time = -10000;
static int64_t last_status_time = -10000;
static int64_t last_status2_time = -10000;

LOG_MODULE_REGISTER(connection, LOG_LEVEL_INF);

struct k_msgq send_packets;
K_MSGQ_DEFINE(send_packets, sizeof(struct packet_t), 10, 1);

void connection_clocks_request_stop(void)
{
	clocks_stop();
}

uint8_t connection_get_id(void)
{
	return tracker_id;
}

void connection_set_id(uint8_t id)
{
	tracker_id = id;
	// Force immediate packet_0 (sensor registration) and packet_3 (status) on boot/reconnect
	last_device_info_time = -10000;
	last_info_time = -10000;
	last_status_time = -10000;
}

void connection_update_sensor_ids(int imu, int mag)
{
	imu_id = get_server_constant_imu_id(imu);
	// not using get_server_constant_mag_id, does not exist in server enums
	if (mag < 0)
		mag_id = SVR_MAG_STATUS_NOT_SUPPORTED;
	else if CONFIG_1_SETTINGS_READ(CONFIG_1_SENSOR_USE_MAG)
		mag_id = SVR_MAG_STATUS_ENABLED;
	else
		mag_id = SVR_MAG_STATUS_DISABLED;
}

static int64_t quat_update_time = 0;
static int64_t last_quat_time = 0;
static bool send_precise_quat;

void connection_update_sensor_data(float *q, float *a, int64_t data_time)
{
	// data_time is in system ticks, nonzero means valid measurement
	int64_t now = k_uptime_get();
	// sensor_thread is the sole writer of sensor_q; compute precision flag outside irq_lock()
	bool precise = q_epsilon(q, sensor_q, 0.005);
	unsigned int key = irq_lock();
	send_precise_quat = precise;
	memcpy(sensor_q, q, sizeof(sensor_q));
	memcpy(sensor_a, a, sizeof(sensor_a));
	quat_update_time = now;
	irq_unlock(key);
}

static int64_t mag_update_time = 0;
static int64_t last_mag_time = 0;

void connection_update_sensor_mag(float *m)
{
	int64_t now = k_uptime_get();
	unsigned int key = irq_lock();
	memcpy(sensor_m, m, sizeof(sensor_m));
	mag_update_time = now;
	irq_unlock(key);
}

void connection_update_sensor_temp(float temp)
{
	if (!isfinite(temp))
		return;
	// sensor_temp == zero means no data
	if (temp < -38.5f)
		sensor_temp = 1;
	else if (temp > 88.5f)
		sensor_temp = 255;
	else
		sensor_temp = ((temp - 25) * 2 + 128.5f); // -38.5 - +88.5 -> 1-255
}

static int64_t timeout_time = INT64_MAX;

void connection_update_sensor_timeout_time(int64_t timeout)
{
	unsigned int key = irq_lock();
	timeout_time = timeout;
	irq_unlock(key);
}

void connection_update_battery(bool battery_available, bool plugged, bool charged, uint32_t battery_pptt, int battery_mV) // format for packet send
{
	static bool last_plugged = false;
	static bool last_charged = false;
	uint8_t new_batt = 0;
	uint8_t new_batt_v = 0;

	if (battery_available) // battery available and voltage >1500mV
	{
		if (battery_pptt > 10000)
			battery_pptt = 10000;
		battery_pptt /= 100;
		new_batt = (uint8_t)battery_pptt | 0x80; // battery_available, server will show a battery indicator

		if (charged) // 255, server will show fully charged indicator
			new_batt = 255;

		if (plugged) // Charging
			battery_mV = MAX(battery_mV, 4310); // server will show a charging indicator

		battery_mV /= 10;
		battery_mV -= 245;
		if (battery_mV < 0)
			new_batt_v = 0;
		else if (battery_mV > 255)
			new_batt_v = 255;
		else
			new_batt_v = (uint8_t)battery_mV; // 0-255 -> 2.45-5.00V
	}

	unsigned int key = irq_lock();
	batt = new_batt;
	batt_v = new_batt_v;
	if (plugged != last_plugged || charged != last_charged)
	{
		last_plugged = plugged;
		last_charged = charged;
		last_device_info_time = -10000; // push charging state transition to server immediately
		last_info_time = -10000;
	}
	irq_unlock(key);
}

void connection_update_status(int status)
{
	tracker_status = status;
	tracker_svr_status = get_server_constant_tracker_status(status);
}

static int64_t button_update_time = 0;

void connection_update_button(int button)
{
	int64_t now = k_uptime_get();
	unsigned int key = irq_lock();
	tracker_button = button;
	button_update_time = now;
	irq_unlock(key);
}

static bool shutdown = false;

void connection_set_shutdown(void)
{
	shutdown = true;
}

bool data_buffer_write(uint8_t* data, size_t size) {
	if(data_buffer_position + size > ESB_PACKET_MAX_DATA_SIZE) {
		LOG_ERR("ESB data buffer overflow. Writing %d, have space for %d", size, ESB_PACKET_MAX_DATA_SIZE - data_buffer_position);
		return false;
	}
	memcpy(data_buffer + data_buffer_position, data, size);
	data_buffer_position += size;
	last_data_time = k_uptime_get(); // TODO: use ticks
	hid_write_packet_n(data); // TODO:
	return true;
}

void data_buffer_reset() {
	data_buffer_position = 0;
}

bool can_send_packet(size_t size) {
	if(data_buffer_position + size > ESB_PACKET_MAX_DATA_SIZE) {
		return false;
	}
	if(data_buffer_position != 0 && !allow_packet_bundling) {
		return false;
	}
	return true;
}

//|type    |priority|motion  |precise |interval|description
//|TX     0|       4|        |        |     100|device info ("info")
//|TX     1|       3|*       |*       |       -|full precision quat and accel
//|TX     2|       1|*       |        |     100|reduced precision quat and accel with battery, temp, and rssi ("info")
//|TX     3|       6|        |        |    1000|status ("status")
//|TX     4|       0|*       |*       |     200|full precision quat and magnetometer
//|TX     5|       7|        |        |    1000|runtime ("status2")
//|TX     6|       5|*       |        |     100|reduced precision quat and accel with button and sleep time ("info2")
//|TX     7|       2|        |        |     100|button and sleep time ("info2")

// precise: priority override; interval: target interval in milliseconds

//|b0      |b1      |b2      |b3      |b4      |b5      |b6      |b7      |b8      |b9      |b10     |b11     |b12     |b13     |b14     |b15     |
//|type    |id      |packet data                                                                                                                  |
//|TX     0|id      |batt    |batt_v  |temp    |brd_id  |mcu_id  |resv----|imu_id  |mag_id  |fw_date          |major   |minor   |patch   |rssi    |
//|TX     1|id      |q0               |q1               |q2               |q3               |a0               |a1               |a2               |
//|TX     2|id      |batt    |batt_v  |temp    |q_buf                              |a0               |a1               |a2               |rssi    |
//|TX     3|id      |svr_stat|status  |resv----------------------------------------------------------------------------------------------|rssi    |
//|TX     4|id      |q0               |q1               |q2               |q3               |m0               |m1               |m2               |
//|TX     5|id      |runtime                                                                |resv----------------------------------------|rssi    |
//|TX     6|id      |button  |sleeptime        |resv-------------------------------------------------------------------------------------|rssi    |
//|TX     7|id      |button  |sleeptime        |q_buf                              |a0               |a1               |a2               |rssi    |

// runtime is in microseconds (overkill), sleeptime is in milliseconds (overkill but less)

void connection_queue_packet(uint8_t * data, uint8_t length) {
	if(length > sizeof(((struct packet_t *) 0)->data)) {
		LOG_ERR("Trying too queue too large packet: %d, packet id %d", length, data[0]);
		return;
	}
	struct packet_t packet;
	packet.length = length;
	memcpy(&packet.data, data, length);
	k_msgq_put(&send_packets, &packet, K_NO_WAIT);
}

bool connection_write_packet_0() // device info
{
	uint8_t data[16] = {0};
	data[0] = 0; // packet 0
	data[1] = tracker_id;
	data[2] = batt;
	data[3] = batt_v;
	data[4] = sensor_temp; // temp
	data[5] = FW_BOARD; // brd_id
	data[6] = FW_MCU; // mcu_id
	data[7] = 0; // resv
	data[8] = imu_id; // imu_id
	data[9] = mag_id; // mag_id
	uint16_t *buf = (uint16_t *)&data[10];
	buf[0] = ((BUILD_YEAR - 2020) & 127) << 9 | (BUILD_MONTH & 15) << 5 | (BUILD_DAY & 31); // fw_date
	data[12] = FW_VERSION_MAJOR & 255; // fw_major
	data[13] = FW_VERSION_MINOR & 255; // fw_minor
	data[14] = FW_VERSION_PATCH & 255; // fw_patch
	data[15] = 0; // rssi (supplied by receiver)
	return data_buffer_write(data, sizeof(data));
}

bool connection_write_packet_1() // full precision quat and accel
{
	float q[4], a[3];
	unsigned int key = irq_lock();
	memcpy(q, sensor_q, sizeof(q));
	memcpy(a, sensor_a, sizeof(a));
	irq_unlock(key);

	uint8_t data[16] = {0};
	data[0] = 1; // packet 1
	data[1] = tracker_id;
	sys_put_le16(TO_FIXED_15(q[1]), &data[2]); // ±1.0
	sys_put_le16(TO_FIXED_15(q[2]), &data[4]);
	sys_put_le16(TO_FIXED_15(q[3]), &data[6]);
	sys_put_le16(TO_FIXED_15(q[0]), &data[8]);
	sys_put_le16(TO_FIXED_7(a[0]), &data[10]); // range is ±256m/s² or ±26.1g
	sys_put_le16(TO_FIXED_7(a[1]), &data[12]);
	sys_put_le16(TO_FIXED_7(a[2]), &data[14]);
	motion_acked = false;
	return data_buffer_write(data, sizeof(data));
}

bool connection_write_packet_2() // reduced precision quat and accel with battery, temp, and rssi
{
	float q[4], a[3];
	uint8_t cur_batt, cur_batt_v, cur_temp;
	unsigned int key = irq_lock();
	memcpy(q, sensor_q, sizeof(q));
	memcpy(a, sensor_a, sizeof(a));
	cur_batt = batt;
	cur_batt_v = batt_v;
	cur_temp = sensor_temp;
	irq_unlock(key);

	uint8_t data[16] = {0};
	data[0] = 2; // packet 2
	data[1] = tracker_id;
	data[2] = cur_batt;
	data[3] = cur_batt_v;
	data[4] = cur_temp; // temp
	float v[3] = {0};
	q_fem(q, v); // exponential map
	for (int i = 0; i < 3; i++)
		v[i] = (v[i] + 1) / 2; // map -1-1 to 0-1
	uint16_t v_buf[3] = {SATURATE_UINT10((1 << 10) * v[0]), SATURATE_UINT11((1 << 11) * v[1]), SATURATE_UINT11((1 << 11) * v[2])}; // fill 32 bits
	uint32_t q_packed = (uint32_t)v_buf[0] | ((uint32_t)v_buf[1] << 10) | ((uint32_t)v_buf[2] << 21);
	sys_put_le32(q_packed, &data[5]);
	sys_put_le16(TO_FIXED_7(a[0]), &data[9]);
	sys_put_le16(TO_FIXED_7(a[1]), &data[11]);
	sys_put_le16(TO_FIXED_7(a[2]), &data[13]);
	data[15] = 0; // rssi (supplied by receiver)
	motion_acked = false;
	return data_buffer_write(data, sizeof(data));
}

bool connection_write_packet_3() // status
{
	uint8_t data[16] = {0};
	data[0] = 3; // packet 3
	data[1] = tracker_id;
	data[2] = tracker_svr_status;
	data[3] = tracker_status;
	// data[4] - packets received (filled by dongle)
	// data[5] - packets lost (filled by dongle)
	// data[6] - windows hit (filled by dongle)
	// data[7] - windows missed (filled by dongle)
	fill_packets_stat(data); // Fills 4 fields below
	// data[8] - packets sent (by the tracker)
	// data[9] - packets received (by the tracker)
	// data[10] - packets failed (by the tracker)
	// data[11] - average rssi (received by the tracker)
	// data[12] - repeat packets (filled by dongle)
	// data[13] - largest gap (filled by dongle)
	data[15] = 0; // rssi (supplied by receiver)
	return data_buffer_write(data, sizeof(data));
}

bool connection_write_packet_4() // full precision quat and magnetometer
{
	float q[4], m[3];
	unsigned int key = irq_lock();
	memcpy(q, sensor_q, sizeof(q));
	memcpy(m, sensor_m, sizeof(m));
	irq_unlock(key);

	uint8_t data[16] = {0};
	data[0] = 4; // packet 4
	data[1] = tracker_id;
	sys_put_le16(TO_FIXED_15(q[1]), &data[2]);
	sys_put_le16(TO_FIXED_15(q[2]), &data[4]);
	sys_put_le16(TO_FIXED_15(q[3]), &data[6]);
	sys_put_le16(TO_FIXED_15(q[0]), &data[8]);
	sys_put_le16(TO_FIXED_10(m[0]), &data[10]); // range is ±32G
	sys_put_le16(TO_FIXED_10(m[1]), &data[12]);
	sys_put_le16(TO_FIXED_10(m[2]), &data[14]);
	motion_acked = false;
	return data_buffer_write(data, sizeof(data));
}

bool connection_write_packet_5() // runtime (uses lock-free cached estimate, never reads NVS from esb_thread)
{
	uint8_t data[16] = {0};
	data[0] = 5; // packet 5
	data[1] = tracker_id;
	int64_t runtime_us;
	if (sys_get_valid_battery_pptt() >= 0)
		runtime_us = (int64_t)k_ticks_to_us_floor64(sys_get_cached_battery_remaining_time());
	else
		runtime_us = -1; // no valid reading yet, but previous estimate may still be valid
	sys_put_le64((uint64_t)runtime_us, &data[2]);
	return data_buffer_write(data, sizeof(data));
}

bool connection_write_packet_6() // button and sleep time
{
	unsigned int key = irq_lock();
	int64_t cur_timeout = timeout_time;
	uint8_t cur_btn = tracker_button;
	int64_t cur_btn_time = button_update_time;
	irq_unlock(key);

	uint8_t data[16] = {0};
	data[0] = 6; // packet 6
	data[1] = tracker_id;
	data[2] = cur_btn;
	uint16_t tout;
	if (shutdown)
		tout = 1;
	else if (cur_timeout <= 1)
		tout = 1;
	else if (cur_timeout >= UINT16_MAX)
		tout = UINT16_MAX;
	else
		tout = (uint16_t)cur_timeout;
	uint64_t rem = sys_get_cached_battery_remaining_time();
	if (rem > 0 && k_ticks_to_ms_floor64(rem) < 60000 && tout == UINT16_MAX)
		tout = UINT16_MAX - 1;
	sys_put_be16(tout, &data[3]); // SlimeVR Server (v0.22 & beta rewrite) decodes packet 6/7 timeout as big-endian
	data[15] = 0; // rssi (supplied by receiver)
	if (cur_btn && k_uptime_get() > cur_btn_time + 1000) // attempt to send button press for 1000 ms
	{
		key = irq_lock();
		tracker_button = 0;
		button_update_time = 0;
		irq_unlock(key);
	}
	return data_buffer_write(data, sizeof(data));
}

bool connection_write_packet_7() // reduced precision quat and accel with button and sleep time
{
	float q[4], a[3];
	unsigned int key = irq_lock();
	memcpy(q, sensor_q, sizeof(q));
	memcpy(a, sensor_a, sizeof(a));
	int64_t cur_timeout = timeout_time;
	uint8_t cur_btn = tracker_button;
	int64_t cur_btn_time = button_update_time;
	irq_unlock(key);

	uint8_t data[16] = {0};
	data[0] = 7; // packet 7
	data[1] = tracker_id;
	data[2] = cur_btn;
	uint16_t tout;
	if (shutdown)
		tout = 1;
	else if (cur_timeout <= 1)
		tout = 1;
	else if (cur_timeout >= UINT16_MAX)
		tout = UINT16_MAX;
	else
		tout = (uint16_t)cur_timeout;
	uint64_t rem = sys_get_cached_battery_remaining_time();
	if (rem > 0 && k_ticks_to_ms_floor64(rem) < 60000 && tout == UINT16_MAX)
		tout = UINT16_MAX - 1;
	sys_put_be16(tout, &data[3]); // SlimeVR Server (v0.22 & beta rewrite) decodes packet 6/7 timeout as big-endian
	float v[3] = {0};
	q_fem(q, v); // exponential map
	for (int i = 0; i < 3; i++)
		v[i] = (v[i] + 1) / 2; // map -1-1 to 0-1
	uint16_t v_buf[3] = {SATURATE_UINT10((1 << 10) * v[0]), SATURATE_UINT11((1 << 11) * v[1]), SATURATE_UINT11((1 << 11) * v[2])}; // fill 32 bits
	uint32_t q_packed = (uint32_t)v_buf[0] | ((uint32_t)v_buf[1] << 10) | ((uint32_t)v_buf[2] << 21);
	sys_put_le32(q_packed, &data[5]);
	sys_put_le16(TO_FIXED_7(a[0]), &data[9]);
	sys_put_le16(TO_FIXED_7(a[1]), &data[11]);
	sys_put_le16(TO_FIXED_7(a[2]), &data[13]);
	data[15] = 0; // rssi (supplied by receiver)
	if (cur_btn && k_uptime_get() > cur_btn_time + 1000) // attempt to send button press for 1000 ms
	{
		key = irq_lock();
		tracker_button = 0;
		button_update_time = 0;
		irq_unlock(key);
	}
	motion_acked = false;
	return data_buffer_write(data, sizeof(data));
}

void connection_motion_ack(uint8_t packet_sequence) {
	motion_acked = true;
	// TODO Check if this sequence is from motion
}

void connection_led_control(uint8_t * data, uint8_t length) {
	if(length < sizeof(packet_led_control_t)) {
		LOG_WRN("LED control packet is too short: %d", length);
		return;
	}
	packet_led_control_t * packet = (packet_led_control_t *) data;
	led_override(packet->pattern, packet->r, packet->g, packet->b, packet->brightness, packet->timeout);
}

static void send_device_info() {
	packet_device_info_t device_info = {
		.packet_id = ESB_PACKET_DEVICE_INFO,
		.tracker_id = tracker_id,
		.hwid = *((uint64_t *) NRF_FICR->DEVICEADDR) & 0xFFFFFFFFFFFF,
		.protocol_version = ESB_TRACKER_PROTOCOL,
		.board_id = FW_BOARD,
		.mcu_id = FW_MCU,
		.board_revision = 0,
		.device_type = 0, // Normal tracker
		.fw_build_date = ((BUILD_YEAR - 2020) & 127) << 9 | (BUILD_MONTH & 15) << 5 | (BUILD_DAY & 31),
		.fw_major = FW_VERSION_MAJOR & 255,
		.fw_minor = FW_VERSION_MINOR & 255,
		.fw_patch = FW_VERSION_PATCH,
		.sensors_number = 1
	};
	connection_queue_packet((uint8_t *) &device_info, sizeof(device_info));
}

static void send_sensor_info() {
	packet_sensor_info_t sensor_info = {
		.packet_id = ESB_PACKET_SENSOR_INFO,
		.tracker_id = tracker_id,
		.sensor_id = 0,
		.imu_id = imu_id,
		.mag_id = mag_id,
		.sensor_state = tracker_svr_status, // TODO Better status
		.def_body_position = 0,
		.target_tps = 100,
		._reserved = 0
	};
	connection_queue_packet((uint8_t *) &sensor_info, sizeof(sensor_info));
}

void connection_hello(uint8_t * data, uint8_t length) {
	if(length < sizeof(packet_hello_t)) {
		LOG_WRN("Hello packet is too short: %d", length);
		return;
	}
	packet_hello_t * packet = (packet_hello_t *) data;
	server_protocol = packet->protocol_version;
	LOG_INF("Hello from server!");
	send_device_info();
	send_sensor_info();
	// TODO Send device state too
}

void connection_packet_received(uint8_t * data, uint8_t length) {
	if (length < 3) {
		return;
	}
	if(tracker_id != data[2] && data[2] != 255) {
		LOG_WRN("Received packet for wrong tracker id: %d != %d", data[2], tracker_id);
		return;
	}
	// TODO Check sequence for packet loss statistics
	switch(data[1]) {
		case ESB_PACKET_LED_CONTROL:
			connection_led_control(data, length);
		break;
		case ESB_PACKET_HELLO:
			connection_hello(data, length);
		break;
		case ESB_PACKET_CALIBRATE_GYRO:
			LOG_INF("Remote gyro-only ZRO calibration requested");
			sensor_request_calibration_gyro();
		break;
		case ESB_PACKET_SHUTDOWN:
			if (!get_status(SYS_STATUS_SERIAL_ACTIVE)) {
				LOG_INF("Remote shutdown requested");
				sys_request_system_off(false);
			} else {
				LOG_INF("Ignoring remote shutdown while USB serial is active");
			}
		break;
	}
}

bool connection_has_pending_data(void)
{
	int64_t now = k_uptime_get();
	unsigned int key = irq_lock();
	bool has_quat = (quat_update_time != 0);
	bool has_mag = (mag_update_time != 0);
	bool has_btn = (tracker_button != 0);
	irq_unlock(key);

	if (k_msgq_num_used_get(&send_packets) > 0)
		return true;
	if (has_quat || !motion_acked || ALWAYS_SEND)
		return true;
	if (has_mag && (now - last_mag_time > 200))
		return true;
	if (now - last_status_time > 1000)
		return true;
	if (now - last_device_info_time > (server_protocol < P_VERSION_TRANSITIONAL ? 500 : 2000))
		return true;
	if (now - last_info2_time > (has_btn ? 100 : 1000))
		return true;
	if (now - last_status2_time > 1000)
		return true;
	return false;
}

bool connection_process(void)
{
	int64_t now = k_uptime_get();
	unsigned int key = irq_lock();
	bool has_quat = (quat_update_time != 0);
	bool has_mag = (mag_update_time != 0);
	bool precise = send_precise_quat;
	bool has_btn = (tracker_button != 0);
	irq_unlock(key);

	bool packet_written = false;
	// Have packets in buffer, send them first
	if(k_msgq_num_used_get(&send_packets) > 0) {
		struct packet_t packet;
		int ret = k_msgq_peek(&send_packets, &packet);
		if(ret == 0) {
			if(can_send_packet(packet.length)) {
				ret = k_msgq_get(&send_packets, &packet, K_NO_WAIT);
				if(ret == 0) {
					packet_written = data_buffer_write(packet.data, packet.length);
				}
			}
		}
	}
	if(packet_written) {
		// Nothing
	}
	// Guarantee packet_0 (device info / sensor registration) immediately on boot/reconnect and every 2 s
	// even during continuous motion (never substituted with packet_2, which cannot register a tracker in SlimeVR Server)
	else if (now - last_device_info_time > (server_protocol < P_VERSION_TRANSITIONAL ? 2000 : 5000))
	{
		last_device_info_time = now;
		last_info_time = now;
		connection_write_packet_0();
	}
	// Didn't send status in 2 seconds, prioritize it
	else if (now - last_status_time > 2000)
	{
		last_status_time = now;
		connection_write_packet_3();
	}
	// Send button press promptly regardless of send_precise_quat
	else if (has_btn && now - last_info2_time > 100)
	{
		last_info2_time = now;
		if (has_quat && !precise)
		{
			key = irq_lock();
			quat_update_time = 0;
			irq_unlock(key);
			last_quat_time = now;
			connection_write_packet_7();
		}
		else
		{
			connection_write_packet_6();
		}
	}
	// Guarantee remaining runtime update every 10 s during continuous motion
	else if (now - last_status2_time > 10000)
	{
		last_status2_time = now;
		connection_write_packet_5();
	}
	// mag is higher priority (skip accel, quat is full precision)
	else if (has_mag && now - last_mag_time > 200)
	{
		key = irq_lock();
		mag_update_time = 0;
		irq_unlock(key);
		last_mag_time = now;
		connection_write_packet_4();
	}
	// Send battery/temp packet_2 at 1 Hz during faster motion so ~98% of motion packets use full-precision Q15 packet_1
	else if (has_quat && !precise && now - last_info_time > 1000)
	{
		key = irq_lock();
		quat_update_time = 0;
		irq_unlock(key);
		last_quat_time = now;
		last_info_time = now;
		connection_write_packet_2();
	}
	// Send button/sleep packet_7 at 1 Hz during faster motion
	else if (has_quat && !precise && now - last_info2_time > 1000)
	{
		key = irq_lock();
		quat_update_time = 0;
		irq_unlock(key);
		last_quat_time = now;
		last_info2_time = now;
		connection_write_packet_7();
	}
	// send full-precision Q15 quat otherwise
	else if (has_quat)
	{
		key = irq_lock();
		quat_update_time = 0;
		irq_unlock(key);
		last_quat_time = now;
		connection_write_packet_1();
	}
	else if (now - last_status_time > 1000)
	{
		last_status_time = now;
		connection_write_packet_3();
	}
	else if (now - last_device_info_time > (server_protocol < P_VERSION_TRANSITIONAL ? 500 : 2000))
	{
		last_device_info_time = now;
		last_info_time = now;
		connection_write_packet_0();
	}
	else if (now - last_info2_time > 1000)
	{
		last_info2_time = now;
		connection_write_packet_6();
	}
	else if (now - last_status2_time > 1000)
	{
		last_status2_time = now;
		connection_write_packet_5();
	}
	else if(!motion_acked || ALWAYS_SEND) // Didn't ack last motion packet, will send rotation again
	{
		key = irq_lock();
		quat_update_time = 0;
		irq_unlock(key);
		last_quat_time = now;
		connection_write_packet_1();
	}

	if (data_buffer_position != 0) // have valid data
	{
		last_data_time = 0;
		raw_data_buffer[0] = packet_sequence++;
		esb_write(raw_data_buffer, packet_sequence - 1, data_buffer_position + 1);
		data_buffer_reset();
		return true;
	}
	return false;
}
