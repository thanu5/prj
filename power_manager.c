/*
 * power_manager.c
 * Light-sleep energy management for BLE Mesh nodes
 *
 * Strategy:
 *  - Idle detection via event group (MESH_EVENT_LOW_POWER_REQ)
 *  - Light sleep with timer wake source (preserves BLE state)
 *  - Automatic wake on incoming BLE advertising
 *  - Tracks energy savings for logging
 */

#include "power_manager.h"
#include "mesh_adaptive.h"

#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_pm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "POWER_MGR";

static bool     s_active_mode = true;
static uint64_t s_total_sleep_us = 0;
static uint64_t s_sleep_start_us = 0;

esp_err_t power_manager_init(void)
{
#if CONFIG_PM_ENABLE
    /* Configure ESP32 power management:
     * - Max frequency for active BLE operation
     * - Min frequency for idle (saves ~30% power)
     * - Allow light sleep in FreeRTOS idle hook
     */
    esp_pm_config_t pm_config = {
        .max_freq_mhz       = 240,
        .min_freq_mhz       = 80,    /* BLE requires ≥80MHz */
        .light_sleep_enable = true,  /* auto light-sleep in FreeRTOS idle */
    };
    esp_err_t err = esp_pm_configure(&pm_config);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PM configure failed: %s (may need menuconfig)", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "Power management configured (auto light-sleep enabled)");
    }
#else
    ESP_LOGW(TAG, "CONFIG_PM_ENABLE not set - light sleep unavailable");
#endif

    /* Configure wakeup sources for explicit light sleep */
    esp_sleep_enable_timer_wakeup(1);  /* Will be overridden at sleep time */

    ESP_LOGI(TAG, "Power manager initialized");
    return ESP_OK;
}

void power_manager_enter_light_sleep(uint32_t sleep_ms)
{
    if (!s_active_mode) return;  /* already sleeping */

    /*
     * Note: BLE Mesh light sleep requires the BLE stack's
     * Low Power / Friend feature. For full light-sleep with BLE,
     * use CONFIG_BLE_MESH_LOW_POWER and set the node as LPN.
     * Here we use FreeRTOS tickless idle which is the safest approach
     * for relay nodes that must stay available.
     *
     * For sensor-only Low Power Nodes, replace with:
     *   esp_ble_mesh_node_set_low_power_state(true);
     */
    ESP_LOGD(TAG, "Light sleep for %"PRIu32"ms (FreeRTOS tickless)", sleep_ms);

    s_active_mode   = false;
    s_sleep_start_us = esp_timer_get_time();

    /* FreeRTOS vTaskDelay leverages tickless idle + PM auto light-sleep */
    vTaskDelay(pdMS_TO_TICKS(sleep_ms));

    uint64_t slept = esp_timer_get_time() - s_sleep_start_us;
    s_total_sleep_us += slept;
    s_active_mode = true;

    ESP_LOGD(TAG, "Woke after %"PRIu64"us (total sleep: %"PRIu64"s)",
             slept, s_total_sleep_us / 1000000ULL);
}

void power_manager_ensure_active(void)
{
    s_active_mode = true;
    ESP_LOGD(TAG, "Active mode enforced");
}
