#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t battery_init(void);

/** Sample the 20k/20k divider. Returns ESP_OK and writes millivolts into *mv_out. */
esp_err_t battery_read_mv(uint32_t *mv_out);

/** Li-ion OCV map, 0–100 percent. */
uint8_t battery_voltage_to_percent(uint32_t mv);

/** ZCL BatteryPercentageRemaining units (0.5%). 200 = 100%. */
uint8_t battery_percent_to_zcl(uint8_t percent);

/** ZCL BatteryVoltage units (100 mV). */
uint8_t battery_voltage_to_zcl(uint32_t mv);
