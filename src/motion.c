#include "motion.h"

#include "app_config.h"

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
#include "driver/rtc_io.h"
#endif

static const char *TAG = "motion";

esp_err_t motion_init(void)
{
#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
    ESP_RETURN_ON_ERROR(rtc_gpio_init(APP_PIR_GPIO), TAG, "rtc_gpio_init");
    ESP_RETURN_ON_ERROR(rtc_gpio_set_direction(APP_PIR_GPIO, RTC_GPIO_MODE_INPUT_ONLY), TAG, "rtc dir");
    ESP_RETURN_ON_ERROR(rtc_gpio_pulldown_en(APP_PIR_GPIO), TAG, "pulldown");
    ESP_RETURN_ON_ERROR(rtc_gpio_pullup_dis(APP_PIR_GPIO), TAG, "pullup dis");
#else
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << APP_PIR_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "gpio_config");
#endif
    return ESP_OK;
}

bool motion_is_active(void)
{
    return gpio_get_level(APP_PIR_GPIO) != 0;
}

bool motion_wait_until_clear(uint32_t timeout_ms)
{
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    while (motion_is_active()) {
        if ((int32_t)(deadline - xTaskGetTickCount()) <= 0) {
            ESP_LOGW(TAG, "PIR still HIGH after %lums", (unsigned long)timeout_ms);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    ESP_LOGI(TAG, "PIR cleared");
    return true;
}
