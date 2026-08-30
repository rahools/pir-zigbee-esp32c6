#pragma once

#include <stdbool.h>

#include "esp_err.h"

esp_err_t deep_sleep_init(void);

bool deep_sleep_woke_from_pir(void);
bool deep_sleep_woke_from_timer(void);

/** Arm GPIO1 ANY_HIGH + 15-minute timer, then enter deep sleep. Does not return. */
void deep_sleep_enter(void);
