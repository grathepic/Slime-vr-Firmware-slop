/*
 * Copyright (c) 2021 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "retained.h"

#include <stdint.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/retained_mem.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

#include "build_defines.h"

#if DT_NODE_HAS_STATUS_OKAY(DT_ALIAS(retainedmemdevice))
#define MEMORY_REGION DT_PARENT(DT_ALIAS(retainedmemdevice))
#else
#error "retained_mem region not defined"
#endif

struct retained_data *retained = (struct retained_data *)DT_REG_ADDR(MEMORY_REGION);

#define RETAINED_CRC_OFFSET offsetof(struct retained_data, crc)
#define RETAINED_CHECKED_SIZE (RETAINED_CRC_OFFSET + sizeof(retained->crc))

static uint64_t init_time;

static int retained_init(void)
{
	init_time = k_uptime_ticks(); // Get current uptime in ticks as soon as possible
	return 0;
}

// TODO: priority?
SYS_INIT(retained_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

bool retained_validate(void)
{
	NRF_STATIC_ASSERT((RETAINED_CHECKED_SIZE <= 1024), "Retained data size exceeds 1 KB limit");

	uint64_t now = init_time;
//	uint64_t now = k_uptime_ticks(); // Get current uptime in ticks as soon as possible

	/* The residue of a CRC is what you get from the CRC over the
	 * message catenated with its CRC.  This is the post-final-xor
	 * residue for CRC-32 (CRC-32/ISO-HDLC) which Zephyr calls
	 * crc32_ieee.
	 */
	const uint32_t residue = 0x2144df1c;
	uint32_t crc = crc32_ieee((const uint8_t *)retained,
				  RETAINED_CHECKED_SIZE);
	bool valid = (crc == residue);

	/* Check the build timestamp of the firmware that last updated
	 * the retained data.
	 */
	valid &= (retained->build_timestamp == BUILD_TIMESTAMP);

	/* If the CRC isn't valid or the build timestamp is different
	 * from the current build timestamp, reset the retained data.
	 */
	if (!valid) {
		memset(retained, 0, sizeof(struct retained_data));
		retained->build_timestamp = BUILD_TIMESTAMP;
	}

	/* Reset to accrue runtime from this session. */
	retained->uptime_latest = now;
	retained->battery_uptime_latest = now;

	return valid;
}

static K_MUTEX_DEFINE(retained_mutex);

void retained_update(void)
{
	// Never hold irq_lock() across a ~1 KB crc32_ieee (~250-300 us at 64 MHz):
	// masking RADIO_IRQ past 129 us hits Nordic ESB TIMER2 COMPARE2_STOP and
	// permanently wedges esb_state in ESB_STATE_PTX_RX_ACK (-EBUSY / -16).
	bool in_isr = k_is_in_isr();
	if (!in_isr) {
		k_mutex_lock(&retained_mutex, K_FOREVER);
	}

	uint64_t now = k_uptime_ticks();

	retained->uptime_sum += (now - retained->uptime_latest);
	retained->uptime_latest = now;

	uint32_t crc = crc32_ieee((const uint8_t *)retained,
				  RETAINED_CRC_OFFSET);

	retained->crc = sys_cpu_to_le32(crc);

	if (!in_isr) {
		k_mutex_unlock(&retained_mutex);
	}
}
