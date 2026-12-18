/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors

	Crash recorder: stores the reason, PC, LR and thread name of the last fatal
	error (or supervisor reboot) in the unused upper part of the 4 KB retained RAM
	region (outside the retained_data CRC), so it survives the reset and can be
	printed with the "info" / "diag" console commands.
*/
#include "globals.h"
#include "fault.h"

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/fatal.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/devicetree.h>

#define FAULT_MAGIC 0x464C5452UL // "FLTR"
#define FAULT_REGION DT_PARENT(DT_ALIAS(retainedmemdevice))
#define FAULT_OFFSET 3072

BUILD_ASSERT(DT_REG_SIZE(FAULT_REGION) >= FAULT_OFFSET + 64, "retained region too small for fault record");

struct fault_record {
	uint32_t magic;
	uint32_t count;
	uint32_t reason;
	uint32_t pc;
	uint32_t lr;
	uint32_t uptime_ms;
	char thread[24];
};

static struct fault_record *const rec = (struct fault_record *)(DT_REG_ADDR(FAULT_REGION) + FAULT_OFFSET);
static struct fault_record boot_snapshot;
static bool boot_snapshot_valid;
static bool boot_was_fault;

static int fault_init(void)
{
	if (rec->magic == FAULT_MAGIC) {
		memcpy(&boot_snapshot, rec, sizeof(boot_snapshot));
		boot_snapshot.thread[sizeof(boot_snapshot.thread) - 1] = 0;
		boot_snapshot_valid = true;
		// pending flag lives in the top bit of count; set only by the handler right before reset
		boot_was_fault = (rec->count & 0x80000000UL) != 0;
		rec->count &= ~0x80000000UL;
		boot_snapshot.count &= ~0x80000000UL;
	} else {
		memset(rec, 0, sizeof(*rec));
		rec->magic = FAULT_MAGIC;
	}
	return 0;
}

SYS_INIT(fault_init, PRE_KERNEL_1, 0);

static void fault_store(uint32_t reason, uint32_t pc, uint32_t lr)
{
	if (rec->magic != FAULT_MAGIC) {
		memset(rec, 0, sizeof(*rec));
		rec->magic = FAULT_MAGIC;
	}
	uint32_t cnt = (rec->count & ~0x80000000UL) + 1;
	rec->count = cnt | 0x80000000UL;
	rec->reason = reason;
	rec->pc = pc;
	rec->lr = lr;
	rec->uptime_ms = (uint32_t)k_uptime_get_32();
	memset(rec->thread, 0, sizeof(rec->thread));
	if (!k_is_pre_kernel()) {
		k_tid_t t = k_current_get();
		const char *name = t ? k_thread_name_get(t) : NULL;
		if (k_is_in_isr())
			strncpy(rec->thread, "ISR", sizeof(rec->thread) - 1);
		else if (name && name[0])
			strncpy(rec->thread, name, sizeof(rec->thread) - 1);
		else
			strncpy(rec->thread, "unnamed", sizeof(rec->thread) - 1);
	}
}

static void fault_reboot(void)
{
#if CONFIG_BUILD_OUTPUT_UF2
	if (!NRF_POWER->GPREGRET)
		NRF_POWER->GPREGRET = 0x6d; // DFU_MAGIC_SKIP: boot straight back into the app
#endif
	sys_reboot(SYS_REBOOT_COLD);
}

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	uint32_t pc = 0, lr = 0;
#if defined(CONFIG_ARM)
	if (esf) {
		pc = esf->basic.pc;
		lr = esf->basic.lr;
	}
#endif
	fault_store(reason, pc, lr);
	fault_reboot();
	CODE_UNREACHABLE;
}

void fault_record_supervisor_reboot(uint32_t code)
{
	fault_store(code, 0, 0);
	fault_reboot();
}

bool fault_get_last(struct fault_info *out)
{
	if (!out || !boot_snapshot_valid || boot_snapshot.count == 0)
		return false;
	out->count = boot_snapshot.count;
	out->reason = boot_snapshot.reason;
	out->pc = boot_snapshot.pc;
	out->lr = boot_snapshot.lr;
	out->uptime_ms = boot_snapshot.uptime_ms;
	out->this_boot = boot_was_fault;
	memcpy(out->thread, boot_snapshot.thread, sizeof(out->thread));
	out->thread[sizeof(out->thread) - 1] = 0;
	return true;
}
