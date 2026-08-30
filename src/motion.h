#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t motion_init(void);

/** True while SR602 OUT is HIGH. */
bool motion_is_active(void);

/** Block until the PIR pin is LOW, or timeout_ms elapses. Returns true if cleared. */
bool motion_wait_until_clear(uint32_t timeout_ms);
