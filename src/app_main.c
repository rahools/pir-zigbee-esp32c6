#include "app_config.h"
#include "battery.h"
#include "deep_sleep.h"
#include "motion.h"
#include "zigbee_app.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "app";

static void antenna_init(void)
{
    /* Seeed XIAO ESP32-C6: GPIO3 enables the RF switch; GPIO14 selects the antenna. */
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << APP_RF_SWITCH_ENABLE_GPIO) | (1ULL << APP_RF_ANT_SELECT_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    ESP_ERROR_CHECK(gpio_set_level(APP_RF_SWITCH_ENABLE_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(APP_RF_ANT_SELECT_GPIO, 0));
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "RF switch on, internal antenna selected");
}

static void factory_reset_if_boot_held(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << APP_BOOT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    if (gpio_get_level(APP_BOOT_GPIO) != 0) {
        return;
    }

    ESP_LOGW(TAG, "BOOT held — hold %d ms for factory reset", APP_FACTORY_RESET_HOLD_MS);
    int held_ms = 0;
    while (gpio_get_level(APP_BOOT_GPIO) == 0 && held_ms < APP_FACTORY_RESET_HOLD_MS) {
        vTaskDelay(pdMS_TO_TICKS(50));
        held_ms += 50;
    }

    if (held_ms < APP_FACTORY_RESET_HOLD_MS) {
        ESP_LOGI(TAG, "BOOT released early; skip factory reset");
        return;
    }

    ESP_LOGW(TAG, "Factory reset — release BOOT");
    while (gpio_get_level(APP_BOOT_GPIO) == 0) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    ESP_ERROR_CHECK(nvs_flash_erase());
    esp_restart();
}

void app_main(void)
{
    antenna_init();
    factory_reset_if_boot_held();

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(motion_init());
    ESP_ERROR_CHECK(deep_sleep_init());
    ESP_ERROR_CHECK(battery_init());

    ESP_LOGI(TAG, "XIAO-PIR starting (PIR=GPIO%d ADC=GPIO%d)", APP_PIR_GPIO, APP_BATT_GPIO);
    ESP_ERROR_CHECK(zigbee_app_start());
}
