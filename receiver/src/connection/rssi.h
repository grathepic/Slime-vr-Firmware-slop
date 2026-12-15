
#pragma once

#include <stdint.h>
#include <esb.h>

uint8_t rssi_scan_channel(uint8_t channel_number);
uint8_t rssi_scan_channel_repeat(uint8_t channel);
uint8_t ed_scan_channel_repeat(uint8_t channel);
uint8_t ed_scan_channel_fast(uint8_t channel_number, uint32_t ed_cnt);
void ed_fem_lna_enable(bool enable);
void ed_configure_radio();

void scan_print_sweep();