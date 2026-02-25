/*
 * task_manager.c
 *
 * FreeRTOS Tasks:
 *  1. relay_task      - handles relay backoff and forwarding
 *  2. monitor_task    - runs adaptation cycle, adjusts priorities
 *  3. power_task      - manages light-sleep / wake scheduling
 *
 * Dynamic priority adjustment:
 *  - High traffic  → raise relay_task priority (reduce latency)
 *  - Dense network → raise monitor_task priority (faster reaction)
 *  - Idle          → lower all priorities, enable sleep
 */

#include "task_manager.h"
#include "mesh_adaptive.h"
#include "power_manager.h"

#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_ble_mesh_networking_api.h"

static const char *TAG = "TASK_MGR";

/* ============================================================
 *  Global FreeRTOS objects
 * ============================================================ */
QueueHandle_t     g_mesh_rx_queue     = NULL;
QueueHandle_t     g_mesh_tx_queue     = NULL;
SemaphoreHandle_t g_density_mutex     = NULL;
EventGroupHandle_t g_mesh_events      = NULL;
TaskHandle_t      g_relay_task_handle = NULL;
TaskHandle_t      g_monitor_task_handle = NULL;
TaskHandle_t      g_power_task_handle  = NULL;

/* ============================================================
 *  Relay Task
 *  - Waits for TX messages in the tx queue
 *  - Applies adaptive relay delay before forwarding
 *  - Adjusts its own behavior based on current params
 * ============================================================ */
static void relay_task(void *arg)
{
    ESP_LOGI(TAG, "[RELAY] Task started, prio=%d", uxTaskPriorityGet(NULL));

    mesh_tx_msg_t tx_msg;
    adaptive_params_t params;

    for (;;) {
        /* Wait for a message to relay (up to 100ms) */
        BaseType_t got = xQueueReceive(g_mesh_tx_queue, &tx_msg,
                                        pdMS_TO_TICKS(100));

        if (got == pdTRUE) {
            /* Get current adaptive params */
            adaptive_mesh_get_params(&params);

            /* Apply relay delay - crucial for collision avoidance */
            uint16_t delay = params.relay_delay_ms;

            /* Urgent messages skip most of the delay */
            if (tx_msg.priority > 0) {
                delay = delay / 4;
                if (delay < RELAY_DELAY_MIN_MS) delay = RELAY_DELAY_MIN_MS;
            }

            /* Add a small random jitter (±20% of delay) */
            uint16_t jitter = (esp_random() % (delay / 5 + 1));
            delay += jitter;

            ESP_LOGD(TAG, "[RELAY] Queued -> 0x%04x delay=%dms",
                     tx_msg.dst_addr, delay);

            vTaskDelay(pdMS_TO_TICKS(delay));

            /* Check if provisioned before sending */
            EventBits_t bits = xEventGroupGetBits(g_mesh_events);
            if (bits & MESH_EVENT_PROVISIONED) {
                esp_ble_mesh_msg_ctx_t ctx = {
                    .net_idx  = 0x0000,
                    .app_idx  = 0x0000,
                    .addr     = tx_msg.dst_addr,
                    .send_ttl = tx_msg.ttl ? tx_msg.ttl : params.ttl,
                    .send_rel = false,
                };

                /* Send via vendor model */
                esp_err_t err = esp_ble_mesh_server_model_send_msg(
                    &vendor_models[0], &ctx,
                    MESH_VND_OP_METRICS_STATUS,
                    tx_msg.len, tx_msg.payload);

                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "[RELAY] Send err %d to 0x%04x", err, tx_msg.dst_addr);
                } else {
                    ESP_LOGD(TAG, "[RELAY] Sent %d bytes to 0x%04x (TTL=%d)",
                             tx_msg.len, tx_msg.dst_addr, ctx.send_ttl);
                }
            }
        }

        /* Yield to allow other tasks */
        taskYIELD();
    }
}

/* ============================================================
 *  Monitor Task
 *  - Periodic adaptation cycle (every 2s normally, 500ms if dense)
 *  - Can be woken early by task notification
 *  - Adjusts all task priorities based on results
 * ============================================================ */
static void monitor_task(void *arg)
{
    ESP_LOGI(TAG, "[MONITOR] Task started, prio=%d", uxTaskPriorityGet(NULL));

    TickType_t cycle_ticks = pdMS_TO_TICKS(2000);  /* 2 second default */
    uint32_t   notify_val  = 0;
    uint32_t   cycle_count = 0;

    for (;;) {
        /* Wait for either a cycle timeout or a notification */
        BaseType_t notified = xTaskNotifyWait(0, UINT32_MAX, &notify_val,
                                               cycle_ticks);

        if (notified == pdTRUE) {
            ESP_LOGD(TAG, "[MONITOR] Woken by notify 0x%08"PRIx32, notify_val);
        }

        /* Run the full adaptation cycle */
        adaptive_mesh_run_cycle();
        cycle_count++;

        /* Read back new params to adjust task priorities */
        adaptive_params_t params;
        adaptive_mesh_get_params(&params);
        task_manager_adjust_priorities(&params);

        /* Log summary every 10 cycles */
        if (cycle_count % 10 == 0) {
            ESP_LOGI(TAG,
                     "[MONITOR] cycle=%"PRIu32" density=%d traffic=%d "
                     "neighbors=%d TTL=%d relay_delay=%dms P_col=%.2f",
                     cycle_count, params.density, params.traffic,
                     params.neighbor_count, params.ttl,
                     params.relay_delay_ms, params.collision_prob);
        }

        /* Adapt cycle period: dense/high-traffic → faster cycles */
        if (params.density == DENSITY_DENSE || params.traffic >= TRAFFIC_HIGH) {
            cycle_ticks = pdMS_TO_TICKS(500);
        } else if (params.traffic == TRAFFIC_IDLE) {
            cycle_ticks = pdMS_TO_TICKS(5000);   /* sleep longer when idle */
        } else {
            cycle_ticks = pdMS_TO_TICKS(2000);
        }
    }
}

/* ============================================================
 *  Power Task
 *  - Monitors MESH_EVENT_LOW_POWER_REQ
 *  - Triggers light-sleep when idle
 *  - Ensures wake-up before scan/relay windows
 * ============================================================ */
static void power_task(void *arg)
{
    ESP_LOGI(TAG, "[POWER] Task started, prio=%d", uxTaskPriorityGet(NULL));

    const EventBits_t WAIT_BITS =
        MESH_EVENT_LOW_POWER_REQ | MESH_EVENT_HIGH_TRAFFIC;

    for (;;) {
        /* Wait for power-relevant events */
        EventBits_t bits = xEventGroupWaitBits(
            g_mesh_events, WAIT_BITS,
            pdFALSE,   /* don't clear on exit */
            pdFALSE,   /* any bit suffices */
            pdMS_TO_TICKS(10000));  /* 10s timeout */

        if (bits & MESH_EVENT_LOW_POWER_REQ) {
            /* Idle mode - enter light sleep */
            ESP_LOGI(TAG, "[POWER] Network idle, entering light sleep");
            power_manager_enter_light_sleep(2000);  /* 2s sleep */

            /* After waking, clear the bit to re-evaluate */
            xEventGroupClearBits(g_mesh_events, MESH_EVENT_LOW_POWER_REQ);

        } else if (bits & MESH_EVENT_HIGH_TRAFFIC) {
            /* Active mode - ensure full power */
            power_manager_ensure_active();
            ESP_LOGD(TAG, "[POWER] High traffic - full power mode");
            /* Wait until traffic subsides */
            xEventGroupWaitBits(g_mesh_events, MESH_EVENT_HIGH_TRAFFIC,
                                pdTRUE, pdFALSE, pdMS_TO_TICKS(5000));
        } else {
            /* Timeout: normal idle delay */
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
}

/* ============================================================
 *  Dynamic Priority Adjustment
 * ============================================================ */
void task_manager_adjust_priorities(const adaptive_params_t *params)
{
    UBaseType_t relay_prio   = TASK_PRIO_RELAY_BASE;
    UBaseType_t monitor_prio = TASK_PRIO_MONITOR_BASE;

    /* High traffic → relay needs to be responsive */
    if (params->traffic >= TRAFFIC_HIGH) {
        relay_prio   = TASK_PRIO_RELAY_HIGH;
        monitor_prio = TASK_PRIO_MONITOR_HIGH;
    } else if (params->traffic >= TRAFFIC_MEDIUM) {
        relay_prio   = TASK_PRIO_RELAY_BASE + 1;
        monitor_prio = TASK_PRIO_MONITOR_BASE;
    } else if (params->traffic == TRAFFIC_IDLE) {
        relay_prio   = TASK_PRIO_RELAY_LOW;
        monitor_prio = TASK_PRIO_IDLE_BASE;
    }

    /* Dense network: monitor needs fast reaction */
    if (params->density == DENSITY_DENSE) {
        if (monitor_prio < TASK_PRIO_MONITOR_HIGH)
            monitor_prio = TASK_PRIO_MONITOR_HIGH;
    }

    /* Apply only if changed (avoid unnecessary context switches) */
    if (g_relay_task_handle &&
        uxTaskPriorityGet(g_relay_task_handle) != relay_prio) {
        ESP_LOGD(TAG, "[PRIO] relay %d→%d",
                 uxTaskPriorityGet(g_relay_task_handle), relay_prio);
        vTaskPrioritySet(g_relay_task_handle, relay_prio);
    }

    if (g_monitor_task_handle &&
        uxTaskPriorityGet(g_monitor_task_handle) != monitor_prio) {
        ESP_LOGD(TAG, "[PRIO] monitor %d→%d",
                 uxTaskPriorityGet(g_monitor_task_handle), monitor_prio);
        vTaskPrioritySet(g_monitor_task_handle, monitor_prio);
    }
}

/* ============================================================
 *  Task Creation
 * ============================================================ */
esp_err_t task_manager_create_tasks(void)
{
    /* Create shared FreeRTOS primitives */
    g_mesh_rx_queue = xQueueCreate(MESH_RX_QUEUE_LEN,  sizeof(mesh_rx_msg_t));
    g_mesh_tx_queue = xQueueCreate(MESH_TX_QUEUE_LEN,  sizeof(mesh_tx_msg_t));
    g_density_mutex = xSemaphoreCreateMutex();
    g_mesh_events   = xEventGroupCreate();

    if (!g_mesh_rx_queue || !g_mesh_tx_queue ||
        !g_density_mutex || !g_mesh_events) {
        ESP_LOGE(TAG, "Failed to create FreeRTOS objects");
        return ESP_ERR_NO_MEM;
    }

    BaseType_t rc;

    /* Relay task - pinned to core 0 alongside BLE stack */
    rc = xTaskCreatePinnedToCore(
        relay_task, "ble_relay",
        TASK_STACK_RELAY, NULL,
        TASK_PRIO_RELAY_BASE,
        &g_relay_task_handle, 0);
    if (rc != pdPASS) {
        ESP_LOGE(TAG, "Failed to create relay task");
        return ESP_FAIL;
    }

    /* Monitor task - on core 1 to avoid contention with BLE */
    rc = xTaskCreatePinnedToCore(
        monitor_task, "mesh_monitor",
        TASK_STACK_MONITOR, NULL,
        TASK_PRIO_MONITOR_BASE,
        &g_monitor_task_handle, 1);
    if (rc != pdPASS) {
        ESP_LOGE(TAG, "Failed to create monitor task");
        return ESP_FAIL;
    }

    /* Power management task - core 1, low priority */
    rc = xTaskCreatePinnedToCore(
        power_task, "mesh_power",
        TASK_STACK_POWER, NULL,
        TASK_PRIO_POWER_BASE,
        &g_power_task_handle, 1);
    if (rc != pdPASS) {
        ESP_LOGE(TAG, "Failed to create power task");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "All tasks created. relay=%p monitor=%p power=%p",
             g_relay_task_handle, g_monitor_task_handle, g_power_task_handle);
    return ESP_OK;
}
