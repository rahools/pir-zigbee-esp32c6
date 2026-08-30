#include "battery.h"

#include "app_config.h"

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "battery";

#define ADC_SAMPLES 16

typedef struct {
    uint16_t mv;
    uint8_t percent;
} soc_point_t;

/* Typical single-cell Li-ion OCV. Mid-band is flat; do not use linear 3.0–4.2 V. */
static const soc_point_t s_soc_lut[] = {
    {4200, 100},
    {4080, 90},
    {3960, 80},
    {3830, 70},
    {3780, 60},
    {3740, 50},
    {3710, 40},
    {3670, 30},
    {3610, 20},
    {3490, 10},
    {3000, 0},
};

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static bool s_ready;

esp_err_t battery_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = APP_BATT_ADC_UNIT,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit_cfg, &s_adc), TAG, "adc unit");

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(s_adc, APP_BATT_ADC_CHANNEL, &chan_cfg), TAG, "adc chan");

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = APP_BATT_ADC_UNIT,
        .chan = APP_BATT_ADC_CHANNEL,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali), TAG, "adc cali");

    s_ready = true;
    return ESP_OK;
}

esp_err_t battery_read_mv(uint32_t *mv_out)
{
    ESP_RETURN_ON_FALSE(s_ready && mv_out, ESP_ERR_INVALID_STATE, TAG, "not ready");

    int32_t sum_mv = 0;
    for (int i = 0; i < ADC_SAMPLES; i++) {
        int raw = 0;
        int cali_mv = 0;
        ESP_RETURN_ON_ERROR(adc_oneshot_read(s_adc, APP_BATT_ADC_CHANNEL, &raw), TAG, "adc read");
        ESP_RETURN_ON_ERROR(adc_cali_raw_to_voltage(s_cali, raw, &cali_mv), TAG, "adc cali");
        sum_mv += cali_mv;
    }

    uint32_t pad_mv = (uint32_t)(sum_mv / ADC_SAMPLES);
    *mv_out = (uint32_t)(pad_mv * APP_BATT_DIVIDER_RATIO);
    ESP_LOGI(TAG, "Vpad=%lumV Vbat=%lumV", (unsigned long)pad_mv, (unsigned long)*mv_out);
    return ESP_OK;
}

uint8_t battery_voltage_to_percent(uint32_t mv)
{
    const size_t n = sizeof(s_soc_lut) / sizeof(s_soc_lut[0]);
    if (mv >= s_soc_lut[0].mv) {
        return 100;
    }
    if (mv <= s_soc_lut[n - 1].mv) {
        return 0;
    }

    for (size_t i = 0; i + 1 < n; i++) {
        if (mv >= s_soc_lut[i + 1].mv) {
            uint32_t v_hi = s_soc_lut[i].mv;
            uint32_t v_lo = s_soc_lut[i + 1].mv;
            uint32_t p_hi = s_soc_lut[i].percent;
            uint32_t p_lo = s_soc_lut[i + 1].percent;
            uint32_t span = v_hi - v_lo;
            if (span == 0) {
                return (uint8_t)p_hi;
            }
            return (uint8_t)(p_lo + ((mv - v_lo) * (p_hi - p_lo) + span / 2) / span);
        }
    }
    return 0;
}

uint8_t battery_percent_to_zcl(uint8_t percent)
{
    if (percent > 100) {
        percent = 100;
    }
    return (uint8_t)(percent * 2);
}

uint8_t battery_voltage_to_zcl(uint32_t mv)
{
    uint32_t units = (mv + 50) / 100;
    if (units > 255) {
        units = 255;
    }
    return (uint8_t)units;
}
