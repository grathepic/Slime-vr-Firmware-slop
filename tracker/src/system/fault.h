#ifndef SLIMENRF_SYSTEM_FAULT
#define SLIMENRF_SYSTEM_FAULT

#include <stdbool.h>
#include <stdint.h>

#define FAULT_CODE_POWER_SUPERVISOR 0xF0000001UL

struct fault_info {
	uint32_t count;
	uint32_t reason;
	uint32_t pc;
	uint32_t lr;
	uint32_t uptime_ms;
	bool this_boot; // true if the most recent reset was caused by this fault
	char thread[24];
};

bool fault_get_last(struct fault_info *out);
void fault_record_supervisor_reboot(uint32_t code);

#endif
