#include "deep_sleep.h"

#include "app_config.h"
#include "motion.h"

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
#include "driver/rtc_io.h"
#endif

static const char *TAG = "deep_sleep";

static bool s_wake_pir;
static bool s_wake_timer;

static void classify_wakeup(void)
{
#if defined(ESP_SLEEP_WAKEUP_EXT1)
    uint32_t causes = 0;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
    causes = esp_sleep_get_wakeup_causes();
    s_wake_pir = (causes & BIT(ESP_SLEEP_WAKEUP_EXT1)) != 0;
    s_wake_timer = (causes & BIT(ESP_SLEEP_WAKEUP_TIMER)) != 0;
#else
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    s_wake_pir = (cause == ESP_SLEEP_WAKEUP_EXT1);
    s_wake_timer = (cause == ESP_SLEEP_WAKEUP_TIMER);
    (void)causes;
#endif
#endif

    if (motion_is_active()) {
        s_wake_pir = true;
    }

    if (s_wake_pir) {
        ESP_LOGI(TAG, "Wake: PIR");
    } else if (s_wake_timer) {
        ESP_LOGI(TAG, "Wake: timer");
    } else {
        ESP_LOGI(TAG, "Wake: other/power-on");
    }
}

esp_err_t deep_sleep_init(void)
{
    classify_wakeup();
    return ESP_OK;
}

bool deep_sleep_woke_from_pir(void)
{
    return s_wake_pir;
}

bool deep_sleep_woke_from_timer(void)
{
    return s_wake_timer;
}

static esp_err_t configure_wakeup(void)
{
#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
    ESP_RETURN_ON_ERROR(rtc_gpio_init(APP_PIR_GPIO), TAG, "rtc_gpio_init");
    ESP_RETURN_ON_ERROR(rtc_gpio_set_direction(APP_PIR_GPIO, RTC_GPIO_MODE_INPUT_ONLY), TAG, "rtc dir");
    ESP_RETURN_ON_ERROR(rtc_gpio_pulldown_en(APP_PIR_GPIO), TAG, "pulldown");
    ESP_RETURN_ON_ERROR(rtc_gpio_pullup_dis(APP_PIR_GPIO), TAG, "pullup dis");
#endif

    ESP_RETURN_ON_ERROR(esp_sleep_enable_ext1_wakeup(1ULL << APP_PIR_GPIO, ESP_EXT1_WAKEUP_ANY_HIGH), TAG,
                        "ext1 wakeup");
    ESP_RETURN_ON_ERROR(esp_sleep_enable_timer_wakeup(APP_BATTERY_REPORT_US), TAG, "timer wakeup");

    /* Isolate unused pads (including GPIO15 LED). Do not hold the LED. */
    gpio_reset_pin(APP_USER_LED_GPIO);
    esp_sleep_config_gpio_isolate();
    return ESP_OK;
}

void deep_sleep_enter(void)
{
    if (motion_is_active()) {
        ESP_LOGW(TAG, "PIR HIGH; waiting before sleep to avoid instant re-wake");
        motion_wait_until_clear(APP_PIR_CLEAR_TIMEOUT_MS);
        if (motion_is_active()) {
            ESP_LOGE(TAG, "PIR stuck HIGH; sleeping on timer only");
            ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(APP_BATTERY_REPORT_US));
            gpio_reset_pin(APP_USER_LED_GPIO);
            esp_sleep_config_gpio_isolate();
            ESP_LOGI(TAG, "Entering deep sleep (timer only)");
            esp_deep_sleep_start();
        }
    }

    ESP_ERROR_CHECK(configure_wakeup());
    ESP_LOGI(TAG, "Entering deep sleep (PIR + 15 min)");
    esp_deep_sleep_start();
}
