#pragma once

#include "driver/gpio.h"
#include "hal/adc_types.h"

/* Hardware: Seeed XIAO ESP32-C6 */
#define APP_PIR_GPIO                GPIO_NUM_1      /* D1 — SR602 OUT */
#define APP_BATT_GPIO               GPIO_NUM_0      /* D0 — 20k/20k midpoint */
#define APP_BOOT_GPIO               GPIO_NUM_9      /* BOOT — factory reset hold */
#define APP_USER_LED_GPIO           GPIO_NUM_15
#define APP_RF_SWITCH_ENABLE_GPIO   GPIO_NUM_3      /* LOW = RF switch powered */
#define APP_RF_ANT_SELECT_GPIO      GPIO_NUM_14     /* LOW = ceramic, HIGH = U.FL */

#define APP_BATT_ADC_UNIT           ADC_UNIT_1
#define APP_BATT_ADC_CHANNEL        ADC_CHANNEL_0   /* GPIO0 = ADC1_CH0 */
#define APP_BATT_DIVIDER_RATIO      2.0f            /* 20k / 20k */

#define APP_FACTORY_RESET_HOLD_MS   5000
#define APP_PIR_CLEAR_TIMEOUT_MS    90000
#define APP_BATTERY_REPORT_US       (15ULL * 60ULL * 1000000ULL)
#define APP_INTERVIEW_HOLD_MS       60000
#define APP_TX_SETTLE_MS            1500
#define APP_ADC_SETTLE_MS           200

#define APP_ZB_ENDPOINT_ID          1
#define APP_ZB_CHANNEL_MASK         0x07FFF800U     /* channels 11–26 */

/* ZCL character strings: first byte is length */
#define APP_MANUFACTURER_NAME       "\x08" "SeeedDIY"
#define APP_MODEL_IDENTIFIER        "\x08" "XIAO-PIR"

#define APP_ZB_STORAGE_PARTITION    "nvs"
