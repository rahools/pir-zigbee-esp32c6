#include "zigbee_app.h"

#include "app_config.h"
#include "battery.h"
#include "deep_sleep.h"
#include "motion.h"

#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_zigbee.h"
#include "ezbee/zha.h"
#include "ezbee/zcl/cluster/basic_desc.h"
#include "ezbee/zcl/cluster/identify_desc.h"
#include "ezbee/zcl/cluster/occupancy_sensing_desc.h"
#include "ezbee/zcl/cluster/power_config_desc.h"

static const char *TAG = "zigbee";

#define EVT_NET_READY BIT0

#define ESP_ZIGBEE_ZED_CONFIG()                                                                                        \
    {                                                                                                                  \
        .device_type = EZB_NWK_DEVICE_TYPE_END_DEVICE, .install_code_policy = false,                                   \
        .zed_config =                                                                                                  \
            {                                                                                                          \
                .ed_timeout = EZB_NWK_ED_TIMEOUT_64MIN,                                                                \
                .keep_alive = 4000,                                                                                    \
            },                                                                                                         \
    }

#if CONFIG_SOC_IEEE802154_SUPPORTED
#define ESP_ZIGBEE_PLATFORM_CONFIG()                                                                                   \
    {                                                                                                                  \
        .storage_partition_name = APP_ZB_STORAGE_PARTITION,                                                            \
        .radio_config =                                                                                                \
            {                                                                                                          \
                .radio_mode = ESP_ZIGBEE_RADIO_MODE_NATIVE,                                                            \
            },                                                                                                         \
    }
#endif

#define ESP_ZIGBEE_DEFAULT_CONFIG()                                                                                    \
    {                                                                                                                  \
        .device_config = ESP_ZIGBEE_ZED_CONFIG(),                                                                      \
        .platform_config = ESP_ZIGBEE_PLATFORM_CONFIG(),                                                               \
    }

#define COORD_SHORT_ADDR 0x0000
#define COORD_ENDPOINT   1

static EventGroupHandle_t s_events;
static bool s_factory_new;
static bool s_work_started;
static volatile bool s_left_network;
static esp_timer_handle_t s_comm_timer;
static uint32_t s_comm_mode;

static void commissioning_retry_cb(void *arg)
{
    (void)arg;
    if (esp_zigbee_lock_acquire(pdMS_TO_TICKS(2000))) {
        (void)ezb_bdb_start_top_level_commissioning((ezb_bdb_comm_mode_mask_t)s_comm_mode);
        esp_zigbee_lock_release();
    }
}

static void schedule_commissioning(uint32_t mode, uint32_t delay_ms)
{
    s_comm_mode = mode;
    if (s_comm_timer == NULL) {
        const esp_timer_create_args_t args = {
            .callback = commissioning_retry_cb,
            .name = "zb_comm",
        };
        ESP_ERROR_CHECK(esp_timer_create(&args, &s_comm_timer));
    }
    (void)esp_timer_stop(s_comm_timer);
    ESP_ERROR_CHECK(esp_timer_start_once(s_comm_timer, (uint64_t)delay_ms * 1000ULL));
}

static void set_sleepy(bool sleepy)
{
    ezb_nwk_set_rx_on_when_idle(!sleepy);
}

static void start_app_work(bool factory_new)
{
    if (s_work_started) {
        return;
    }
    s_work_started = true;
    s_factory_new = factory_new;
    s_left_network = false;
    xEventGroupSetBits(s_events, EVT_NET_READY);
}

static void set_occupancy(bool occupied)
{
    uint8_t val = occupied ? EZB_ZCL_OCCUPANCY_SENSING_OCCUPANCY_OCCUPIED
                           : EZB_ZCL_OCCUPANCY_SENSING_OCCUPANCY_UNOCCUPIED;
    if (!esp_zigbee_lock_acquire(pdMS_TO_TICKS(2000))) {
        ESP_LOGE(TAG, "lock timeout (occupancy)");
        return;
    }
    ezb_zcl_status_t err = ezb_zcl_set_attr_value(APP_ZB_ENDPOINT_ID, EZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING,
                                           EZB_ZCL_CLUSTER_SERVER, EZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID,
                                           EZB_ZCL_STD_MANUF_CODE, (uint8_t *)&val, false);
    esp_zigbee_lock_release();
    if (err != EZB_ZCL_STATUS_SUCCESS) {
        ESP_LOGE(TAG, "set occupancy failed (0x%04x)", err);
    }
}

static ezb_err_t report_attr(uint16_t cluster_id, uint16_t attr_id)
{
    /* Send to the coordinator directly. ADDR_MODE_NONE needs a Z2M binding from
     * a completed interview, which a first join / re-pair often does not have. */
    ezb_zcl_report_attr_cmd_t cmd = {
        .cmd_ctrl =
            {
                .fc.direction = EZB_ZCL_CMD_DIRECTION_TO_CLI,
                .dst_addr = EZB_ADDRESS_SHORT(COORD_SHORT_ADDR),
                .dst_ep = COORD_ENDPOINT,
                .src_ep = APP_ZB_ENDPOINT_ID,
                .cluster_id = cluster_id,
            },
        .payload =
            {
                .attr_id = attr_id,
            },
    };
    if (!esp_zigbee_lock_acquire(pdMS_TO_TICKS(2000))) {
        return EZB_ERR_FAIL;
    }
    ezb_err_t ret = ezb_zcl_report_attr_cmd_req(&cmd);
    esp_zigbee_lock_release();
    return ret;
}

static void report_occupancy(bool occupied)
{
    set_occupancy(occupied);
    ezb_err_t err = report_attr(EZB_ZCL_CLUSTER_ID_OCCUPANCY_SENSING, EZB_ZCL_ATTR_OCCUPANCY_SENSING_OCCUPANCY_ID);
    if (err == EZB_ERR_NONE) {
        ESP_LOGI(TAG, "Reported occupancy=%d", occupied);
    } else {
        ESP_LOGE(TAG, "Occupancy report failed (0x%04x)", err);
    }
}

static void report_battery(void)
{
    vTaskDelay(pdMS_TO_TICKS(APP_ADC_SETTLE_MS));

    uint32_t mv = 0;
    if (battery_read_mv(&mv) != ESP_OK) {
        ESP_LOGE(TAG, "ADC read failed");
        return;
    }

    uint8_t percent = battery_voltage_to_percent(mv);
    uint8_t zcl_pct = battery_percent_to_zcl(percent);
    uint8_t zcl_v = battery_voltage_to_zcl(mv);

    if (!esp_zigbee_lock_acquire(pdMS_TO_TICKS(2000))) {
        ESP_LOGE(TAG, "lock timeout (battery)");
        return;
    }
    (void)ezb_zcl_set_attr_value(APP_ZB_ENDPOINT_ID, EZB_ZCL_CLUSTER_ID_POWER_CONFIG, EZB_ZCL_CLUSTER_SERVER,
                                 EZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID, EZB_ZCL_STD_MANUF_CODE,
                                 &zcl_pct, false);
    (void)ezb_zcl_set_attr_value(APP_ZB_ENDPOINT_ID, EZB_ZCL_CLUSTER_ID_POWER_CONFIG, EZB_ZCL_CLUSTER_SERVER,
                                 EZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID, EZB_ZCL_STD_MANUF_CODE, &zcl_v, false);
    esp_zigbee_lock_release();

    ezb_err_t err =
        report_attr(EZB_ZCL_CLUSTER_ID_POWER_CONFIG, EZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID);
    if (err == EZB_ERR_NONE) {
        ESP_LOGI(TAG, "Reported battery %u%% (%lumV, zcl=%u)", percent, (unsigned long)mv, zcl_pct);
    } else {
        ESP_LOGE(TAG, "Battery report failed (0x%04x)", err);
    }
}

static void app_work_task(void *arg)
{
    (void)arg;

    for (;;) {
        xEventGroupWaitBits(s_events, EVT_NET_READY, pdTRUE, pdTRUE, portMAX_DELAY);

        if (s_factory_new) {
            ESP_LOGI(TAG, "First join: RX on for %d ms so Zigbee2MQTT can interview", APP_INTERVIEW_HOLD_MS);
            vTaskDelay(pdMS_TO_TICKS(APP_INTERVIEW_HOLD_MS));
            if (s_left_network) {
                ESP_LOGW(TAG, "Left during interview; waiting to rejoin");
                continue;
            }
            if (esp_zigbee_lock_acquire(pdMS_TO_TICKS(2000))) {
                set_sleepy(true);
                esp_zigbee_lock_release();
            }
            report_battery();
            report_occupancy(motion_is_active());
            vTaskDelay(pdMS_TO_TICKS(APP_TX_SETTLE_MS));
            if (s_left_network) {
                continue;
            }
            deep_sleep_enter();
        }

        const bool motion = motion_is_active() || deep_sleep_woke_from_pir();
        if (motion) {
            ESP_LOGI(TAG, "Motion path");
            report_occupancy(true);
            report_battery();
            motion_wait_until_clear(APP_PIR_CLEAR_TIMEOUT_MS);
            report_occupancy(false);
        } else {
            ESP_LOGI(TAG, "Timer / battery path");
            report_battery();
        }

        vTaskDelay(pdMS_TO_TICKS(APP_TX_SETTLE_MS));
        if (s_left_network) {
            ESP_LOGW(TAG, "Left network; waiting to rejoin");
            continue;
        }
        deep_sleep_enter();
    }
}

static bool esp_zigbee_app_signal_handler(const ezb_app_signal_t *app_signal)
{
    ezb_app_signal_type_t signal_type = ezb_app_signal_get_type(app_signal);

    switch (signal_type) {
    case EZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initialize Zigbee stack");
        ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION);
        break;
    case EZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case EZB_BDB_SIGNAL_DEVICE_REBOOT: {
        ezb_bdb_comm_status_t status = *((ezb_bdb_comm_status_t *)ezb_app_signal_get_params(app_signal));
        if (status == EZB_BDB_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Device started up in%s factory-reset mode", ezb_bdb_is_factory_new() ? "" : " non");
            if (ezb_bdb_is_factory_new()) {
                ESP_LOGI(TAG, "Factory-new: steering (Permit join must be on)");
                set_sleepy(false);
                ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING);
            } else {
                set_sleepy(true);
                start_app_work(false);
            }
        } else {
            ESP_LOGW(TAG, "%s failed (0x%02x), retry", ezb_app_signal_to_string(signal_type), status);
            schedule_commissioning(EZB_BDB_MODE_INITIALIZATION, 1000);
        }
    } break;
    case EZB_BDB_SIGNAL_STEERING: {
        ezb_bdb_comm_status_t status = *((ezb_bdb_comm_status_t *)ezb_app_signal_get_params(app_signal));
        if (status == EZB_BDB_STATUS_SUCCESS) {
            ezb_extpanid_t extended_pan_id;
            ezb_nwk_get_extended_panid(&extended_pan_id);
            ESP_LOGI(TAG, "Joined: PAN 0x%04hx EXT 0x%llx ch %d short 0x%04hx", ezb_nwk_get_panid(),
                     (unsigned long long)extended_pan_id.u64, ezb_nwk_get_current_channel(),
                     ezb_nwk_get_short_address());
            /* Stay reachable so Z2M can interview. Sleepy after the hold. */
            set_sleepy(false);
            start_app_work(true);
        } else {
            if (status == EZB_BDB_STATUS_NO_NETWORK) {
                ESP_LOGW(TAG, "No open Zigbee network (0x03). Enable Permit join in Zigbee2MQTT and keep the XIAO near the coordinator.");
            } else {
                ESP_LOGW(TAG, "Steering failed (0x%02x), retry", status);
            }
            schedule_commissioning(EZB_BDB_MODE_NETWORK_STEERING, 1000);
        }
    } break;
    case EZB_ZDO_SIGNAL_LEAVE: {
        const ezb_zdo_signal_leave_params_t *leave_params = ezb_app_signal_get_params(app_signal);
        ESP_LOGI(TAG, "Left network type=0x%02x", leave_params->leave_type);
        s_left_network = true;
        s_work_started = false;
        set_sleepy(false);
        if (leave_params->leave_type == EZB_ZDO_LEAVE_TYPE_REJOIN) {
            ESP_LOGI(TAG, "Leave-with-rejoin; steering");
        } else {
            ESP_LOGI(TAG, "Removed (e.g. Z2M delete); steering to rejoin");
        }
        schedule_commissioning(EZB_BDB_MODE_NETWORK_STEERING, 500);
    } break;
    case EZB_NWK_SIGNAL_PERMIT_JOIN_STATUS: {
        uint8_t duration = *(uint8_t *)ezb_app_signal_get_params(app_signal);
        if (duration) {
            ESP_LOGI(TAG, "Network open for %d s", duration);
        } else {
            ESP_LOGW(TAG, "Network closed");
        }
    } break;
    default:
        ESP_LOGI(TAG, "Signal %s (0x%02x)", ezb_app_signal_to_string(signal_type), signal_type);
        break;
    }
    return true;
}

static void esp_zigbee_zcl_core_action_handler(ezb_zcl_core_action_callback_id_t callback_id, void *message)
{
    switch (callback_id) {
    case EZB_ZCL_CORE_DEFAULT_RSP_CB_ID: {
        ezb_zcl_cmd_default_rsp_message_t *default_rsp = (ezb_zcl_cmd_default_rsp_message_t *)message;
        ESP_LOGI(TAG, "ZCL default response status=0x%02x", default_rsp->in.status_code);
    } break;
    default:
        ESP_LOGD(TAG, "ZCL action 0x%04lx", (unsigned long)callback_id);
        break;
    }
}

static esp_err_t create_occupancy_device(void)
{
    ezb_af_device_desc_t dev_desc = ezb_af_create_device_desc();
    ESP_RETURN_ON_FALSE(dev_desc != EZB_INVALID_AF_DEVICE_DESC, ESP_FAIL, TAG, "device desc");

    ezb_af_ep_config_t ep_cfg = {
        .ep_id = APP_ZB_ENDPOINT_ID,
        .app_profile_id = EZB_AF_HA_PROFILE_ID,
        .app_device_id = EZB_ZHA_OCCUPANCY_SENSOR_DEVICE_ID,
        .app_device_version = 1,
    };
    ezb_af_ep_desc_t ep_desc = ezb_af_create_endpoint_desc(&ep_cfg);
    ESP_RETURN_ON_FALSE(ep_desc != EZB_INVALID_AF_EP_DESC, ESP_FAIL, TAG, "endpoint desc");

    ezb_zcl_basic_cluster_server_config_t basic_cfg = {
        .zcl_version = EZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
        .power_source = EZB_ZCL_BASIC_POWER_SOURCE_BATTERY,
    };
    ezb_zcl_cluster_desc_t basic_desc = ezb_zcl_basic_create_cluster_desc(&basic_cfg, EZB_ZCL_CLUSTER_SERVER);
    ezb_zcl_basic_cluster_desc_add_attr(basic_desc, EZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID,
                                        (void *)APP_MANUFACTURER_NAME);
    ezb_zcl_basic_cluster_desc_add_attr(basic_desc, EZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID,
                                        (void *)APP_MODEL_IDENTIFIER);
    ESP_RETURN_ON_ERROR(esp_zigbee_err_to_esp(ezb_af_endpoint_add_cluster_desc(ep_desc, basic_desc)), TAG, "basic");

    ezb_zcl_identify_cluster_server_config_t identify_cfg = {
        .identify_time = EZB_ZCL_IDENTIFY_IDENTIFY_TIME_DEFAULT_VALUE,
    };
    ezb_zcl_cluster_desc_t identify_desc = ezb_zcl_identify_create_cluster_desc(&identify_cfg, EZB_ZCL_CLUSTER_SERVER);
    ESP_RETURN_ON_ERROR(esp_zigbee_err_to_esp(ezb_af_endpoint_add_cluster_desc(ep_desc, identify_desc)), TAG,
                        "identify");

    ezb_zcl_occupancy_sensing_cluster_server_config_t occ_cfg = {
        .occupancy = EZB_ZCL_OCCUPANCY_SENSING_OCCUPANCY_UNOCCUPIED,
        .occupancy_sensor_type = EZB_ZCL_OCCUPANCY_SENSING_OCCUPANCY_SENSOR_TYPE_PIR,
        .occupancy_sensor_type_bitmap = EZB_ZCL_OCCUPANCY_SENSING_OCCUPANCY_SENSOR_TYPE_BITMAP_PIR,
    };
    ezb_zcl_cluster_desc_t occ_desc = ezb_zcl_occupancy_sensing_create_cluster_desc(&occ_cfg, EZB_ZCL_CLUSTER_SERVER);
    ESP_RETURN_ON_ERROR(esp_zigbee_err_to_esp(ezb_af_endpoint_add_cluster_desc(ep_desc, occ_desc)), TAG, "occupancy");

    ezb_zcl_power_config_cluster_server_config_t pwr_cfg = {
        .mains_voltage = 0,
        .mains_voltage_min_threshold = 0,
        .mains_voltage_max_threshold = 0xffff,
    };
    ezb_zcl_cluster_desc_t pwr_desc = ezb_zcl_power_config_create_cluster_desc(&pwr_cfg, EZB_ZCL_CLUSTER_SERVER);
    uint8_t batt_pct = 0;
    uint8_t batt_v = 0;
    uint8_t batt_size = EZB_ZCL_POWER_CONFIG_BATTERY_SIZE_OTHER;
    uint8_t batt_qty = 1;
    ezb_zcl_power_config_cluster_desc_add_attr(pwr_desc, EZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID,
                                               &batt_pct);
    ezb_zcl_power_config_cluster_desc_add_attr(pwr_desc, EZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID, &batt_v);
    ezb_zcl_power_config_cluster_desc_add_attr(pwr_desc, EZB_ZCL_ATTR_POWER_CONFIG_BATTERY_SIZE_ID, &batt_size);
    ezb_zcl_power_config_cluster_desc_add_attr(pwr_desc, EZB_ZCL_ATTR_POWER_CONFIG_BATTERY_QUANTITY_ID, &batt_qty);
    ESP_RETURN_ON_ERROR(esp_zigbee_err_to_esp(ezb_af_endpoint_add_cluster_desc(ep_desc, pwr_desc)), TAG, "power");

    ESP_RETURN_ON_ERROR(esp_zigbee_err_to_esp(ezb_af_device_add_endpoint_desc(dev_desc, ep_desc)), TAG, "add ep");
    ESP_RETURN_ON_ERROR(esp_zigbee_err_to_esp(ezb_af_device_desc_register(dev_desc)), TAG, "register");

    ezb_af_node_power_desc_t node_pwr = {0};
    node_pwr.current_power_mode = EZB_AF_NODE_POWER_MODE_COME_ON_WHEN_SIMULATED;
    node_pwr.available_power_sources = EZB_AF_NODE_POWER_SOURCE_RECHARGEABLE_BATTERY;
    node_pwr.current_power_source = EZB_AF_NODE_POWER_SOURCE_RECHARGEABLE_BATTERY;
    node_pwr.current_power_source_level = EZB_AF_NODE_POWER_SOURCE_LEVEL_100_PERCENT;
    (void)ezb_af_set_node_power_desc(&node_pwr);

    ezb_zcl_core_action_handler_register(esp_zigbee_zcl_core_action_handler);
    return ESP_OK;
}

static esp_err_t setup_commissioning(void)
{
    ezb_aps_secur_enable_distributed_security(false);
    ESP_RETURN_ON_ERROR(esp_zigbee_err_to_esp(ezb_bdb_set_primary_channel_set(APP_ZB_CHANNEL_MASK)), TAG, "primary ch");
    ESP_RETURN_ON_ERROR(esp_zigbee_err_to_esp(ezb_bdb_set_secondary_channel_set(APP_ZB_CHANNEL_MASK)), TAG, "sec ch");
    ESP_RETURN_ON_ERROR(esp_zigbee_err_to_esp(ezb_app_signal_add_handler(esp_zigbee_app_signal_handler)), TAG,
                        "signal");
    /* Keep the receiver on until join succeeds. Sleepy mode is enabled after join. */
    ezb_nwk_set_rx_on_when_idle(true);
    ezb_nwk_set_min_join_lqi(0);
    return ESP_OK;
}

static void zigbee_stack_task(void *pv)
{
    (void)pv;
    esp_zigbee_config_t config = ESP_ZIGBEE_DEFAULT_CONFIG();

    ESP_ERROR_CHECK(esp_zigbee_init(&config));
    ESP_ERROR_CHECK(setup_commissioning());
    ESP_ERROR_CHECK(create_occupancy_device());
    ESP_ERROR_CHECK(esp_zigbee_start(false));
    esp_zigbee_launch_mainloop();
    esp_zigbee_deinit();
    vTaskDelete(NULL);
}

esp_err_t zigbee_app_start(void)
{
    s_events = xEventGroupCreate();
    ESP_RETURN_ON_FALSE(s_events != NULL, ESP_ERR_NO_MEM, TAG, "event group");

    BaseType_t ok = xTaskCreate(app_work_task, "app_work", 4096, NULL, 4, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "work task");

    ok = xTaskCreate(zigbee_stack_task, "Zigbee_main", 4096, NULL, 5, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "zb task");
    return ESP_OK;
}
