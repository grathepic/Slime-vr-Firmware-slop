/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors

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
#include "clocks.h"

#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <hal/nrf_clock.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(clocks, LOG_LEVEL_INF);

bool clocks_status = false;
bool allow_clocks_stopping = false;

#if defined(CONFIG_CLOCK_CONTROL_NRF)
static struct onoff_manager *clk_mgr;

bool clocks_get_status(void) {
	return clocks_status;
}

void clocks_allow_stopping(bool allow) {
	allow_clocks_stopping = allow;
}

int clocks_init(void)
{
	clk_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
	if (!clk_mgr)
	{
		LOG_ERR("Unable to get the Clock manager");
		return -ENOTSUP;
	}

	return 0;
}

SYS_INIT(clocks_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

int clocks_start(void)
{
	if (clocks_status)
		return 0;

	int err;
	int res;
	struct onoff_client clk_cli;
	int fetch_attempts = 0;

	sys_notify_init_spinwait(&clk_cli.notify);

	err = onoff_request(clk_mgr, &clk_cli);
	if (err < 0)
	{
		LOG_ERR("Clock request failed: %d", err);
		return err;
	}

	do
	{
		k_usleep(100);
		err = sys_notify_fetch_result(&clk_cli.notify, &res);
		if (!err && res)
		{
			LOG_ERR("Clock could not be started: %d", res);
			return res;
		}
		if (err && ++fetch_attempts > 50) {
			LOG_WRN_ONCE("Unable to fetch Clock request result: %d", err);
			onoff_cancel_or_release(clk_mgr, &clk_cli);
			return err;
		}
	} while (err);

	LOG_DBG("HF clock started");
	clocks_status = true;
	return 0;
}

bool get_clocks_status() {
	return clocks_status;
}

void clocks_stop(void)
{
#if !SWEEP_TEST
	// When LFCLK is synthesized from HFCLK, keep HFXO active so TDMA timing
	// does not fall back to high-drift internal HFINT between packets.
	if (IS_ENABLED(CONFIG_CLOCK_SOURCE_LFCLK_SYNTH))
		return;
	if (!clocks_status || !allow_clocks_stopping)
	 	return;
	clocks_status = false;

	onoff_release(clk_mgr);

	LOG_DBG("HF clock stop request");
#endif
}

#else
BUILD_ASSERT(false, "No Clock Control driver");
#endif

// Safely switch LF clock source
void clock_switch(nrf_clock_lfclk_t source) {
	unsigned int key = irq_lock();

	nrf_clock_lfclk_t clk_source;
	nrf_clock_is_running(NRF_CLOCK, NRF_CLOCK_DOMAIN_LFCLK, &clk_source);

	if (clk_source == source) {
		irq_unlock(key);
		LOG_DBG("Clock is already using correct source");
		return;
	}

	nrf_clock_task_trigger(NRF_CLOCK, NRF_CLOCK_TASK_LFCLKSTOP);

	uint32_t waited_us = 0;
	while (nrf_clock_is_running(NRF_CLOCK, NRF_CLOCK_DOMAIN_LFCLK, NULL) && (waited_us < 5000)) {
		k_busy_wait(100);
		waited_us += 100;
	}
	if (nrf_clock_is_running(NRF_CLOCK, NRF_CLOCK_DOMAIN_LFCLK, NULL)) {
		LOG_ERR("Clock has not stopped!");
		// TODO: silently continues
	}

	nrf_clock_event_clear(NRF_CLOCK, NRF_CLOCK_EVENT_LFCLKSTARTED);

	nrf_clock_lf_src_set(NRF_CLOCK, source);
	nrf_clock_task_trigger(NRF_CLOCK, NRF_CLOCK_TASK_LFCLKSTART);

	irq_unlock(key);

	// Wait outside irq_lock until the requested LFCLK source is actually active
	// (passive 32.768 kHz XTAL on Fuimini V1 takes ~250 ms while hardware temporarily runs LFRC)
	uint32_t waited_ms = 0;
	while (waited_ms < 500) {
		nrf_clock_lfclk_t active_src = NRF_CLOCK_LFCLK_RC;
		if (nrf_clock_is_running(NRF_CLOCK, NRF_CLOCK_DOMAIN_LFCLK, &active_src) && active_src == source) {
			break;
		}
		k_msleep(5);
		waited_ms += 5;
	}
	nrf_clock_lfclk_t active_src = NRF_CLOCK_LFCLK_RC;
	if (!nrf_clock_is_running(NRF_CLOCK, NRF_CLOCK_DOMAIN_LFCLK, &active_src) || active_src != source) {
		LOG_ERR("Clock source %d has not started (active: %d)", source, active_src);
	}

	nrf_clock_event_clear(NRF_CLOCK, NRF_CLOCK_EVENT_LFCLKSTARTED);
}

// Switch to RC clock before shut down to avoid any problems with the bootloader
void clock_pre_shutdown() {
	clock_switch(NRF_CLOCK_LFCLK_RC);
}

// Switch to external oscillator (or HF-synthesized LF clock) for good TDMA precision
void clock_init_external() {
#if CONFIG_CLOCK_SOURCE_LFCLK_SYNTH
	clock_switch(NRF_CLOCK_LFCLK_SYNTH);
#elif defined(NRF_CLOCK_USE_EXTERNAL_LFCLK_SOURCES) || defined(__NRFX_DOXYGEN__)
	#if CONFIG_CLOCK_SOURCE_LFCLK_FULL_SWING
		clock_switch(NRF_CLOCK_LFCLK_XTAL_FULL_SWING);
	#elif CONFIG_CLOCK_SOURCE_LFCLK_LOW_SWING
		clock_switch(NRF_CLOCK_LFCLK_XTAL_LOW_SWING);
	#elif CONFIG_CLOCK_SOURCE_LFCLK_XTAL
		clock_switch(NRF_CLOCK_LFCLK_XTAL);
	#endif
#endif
}

