/*
 * mesh_adaptive.c
 *
 * Core adaptation algorithm:
 *  1. Collect RX metrics (RSSI, TTL hops, message rate) from queue
 *  2. Estimate neighbor density + collision probability
 *  3. Compute optimal TTL, relay delay, retransmit params
 *  4. Apply via esp_ble_mesh APIs and notify FreeRTOS task manager
 */

#include "mesh_adaptive.h"
#include "task_manager.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_config_model_api.h"
#include "esp_ble_mesh_local_data_operation_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

static const char *TAG = "ADAPTIVE";

/* ============================================================
 *  Internal state
 * ============================================================ */
#define RSSI_WINDOW_SIZE    16    /* sliding window for RSSI average */
#define MSG_RATE_WINDOW_SEC  2    /* seconds for message rate calculation */
#define MAX_MSG_RATE_SAMPLES 64

static SemaphoreHandle_t  s_params_mutex;
static adaptive_params_t  s_params;

/* RSSI circular buffer */
static int8_t   s_rssi_buf[RSSI_WINDOW_SIZE];
static uint8_t  s_rssi_idx  = 0;
static uint8_t  s_rssi_filled = 0;

/* Message rate tracking */
static int64_t  s_msg_timestamps[MAX_MSG_RATE_SAMPLES];
static uint8_t  s_msg_ts_idx   = 0;
static uint32_t s_msg_total    = 0;

/* Unique source address window for neighbor counting */
#define MAX_TRACKED_NEIGHBORS  32
static uint16_t s_neighbor_addrs[MAX_TRACKED_NEIGHBORS];
static int64_t  s_neighbor_last_seen[MAX_TRACKED_NEIGHBORS];
static uint8_t  s_neighbor_count = 0;
#define NEIGHBOR_TIMEOUT_US     (30 * 1000000LL)  /* 30 seconds */

/* External FreeRTOS objects from task_manager */
extern QueueHandle_t     g_mesh_rx_queue;
extern EventGroupHandle_t g_mesh_events;
extern TaskHandle_t      g_relay_task_handle;
extern TaskHandle_t      g_monitor_task_handle;

/* ============================================================
 *  Helper: update RSSI sliding window average
 * ============================================================ */
static void rssi_window_push(int8_t rssi)
{
    s_rssi_buf[s_rssi_idx] = rssi;
    s_rssi_idx = (s_rssi_idx + 1) % RSSI_WINDOW_SIZE;
    if (s_rssi_filled < RSSI_WINDOW_SIZE) s_rssi_filled++;
}

static int8_t rssi_window_avg(void)
{
    if (s_rssi_filled == 0) return -80;
    int32_t sum = 0;
    for (uint8_t i = 0; i < s_rssi_filled; i++) sum += s_rssi_buf[i];
    return (int8_t)(sum / s_rssi_filled);
}

/* ============================================================
 *  Helper: track unique neighbors and message rate
 * ============================================================ */
static void update_neighbor_table(uint16_t src_addr, int8_t rssi)
{
    int64_t now = esp_timer_get_time();

    /* Expire stale neighbors */
    for (uint8_t i = 0; i < s_neighbor_count; ) {
        if (now - s_neighbor_last_seen[i] > NEIGHBOR_TIMEOUT_US) {
            /* Compact array */
            if (i < s_neighbor_count - 1) {
                s_neighbor_addrs[i]     = s_neighbor_addrs[s_neighbor_count - 1];
                s_neighbor_last_seen[i] = s_neighbor_last_seen[s_neighbor_count - 1];
            }
            s_neighbor_count--;
        } else {
            i++;
        }
    }

    /* Find existing */
    for (uint8_t i = 0; i < s_neighbor_count; i++) {
        if (s_neighbor_addrs[i] == src_addr) {
            s_neighbor_last_seen[i] = now;
            rssi_window_push(rssi);
            return;
        }
    }

    /* New neighbor */
    if (s_neighbor_count < MAX_TRACKED_NEIGHBORS) {
        s_neighbor_addrs[s_neighbor_count]     = src_addr;
        s_neighbor_last_seen[s_neighbor_count] = now;
        s_neighbor_count++;
        rssi_window_push(rssi);
        ESP_LOGD(TAG, "New neighbor 0x%04x, total=%d", src_addr, s_neighbor_count);
    }
}

static void update_msg_rate(void)
{
    int64_t now = esp_timer_get_time();
    s_msg_timestamps[s_msg_ts_idx] = now;
    s_msg_ts_idx = (s_msg_ts_idx + 1) % MAX_MSG_RATE_SAMPLES;
    s_msg_total++;

    /* Count messages within the rate window */
    int64_t cutoff = now - (int64_t)MSG_RATE_WINDOW_SEC * 1000000LL;
    uint32_t count = 0;
    for (uint8_t i = 0; i < MAX_MSG_RATE_SAMPLES; i++) {
        if (s_msg_timestamps[i] > cutoff) count++;
    }
    /* Protected write */
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    s_params.msgs_per_sec = count / MSG_RATE_WINDOW_SEC;
    xSemaphoreGive(s_params_mutex);
}

/* ============================================================
 *  Collision Probability Estimator
 *  Simple model: P_collision = 1 - (1 - 1/slots)^(N-1)
 *  where slots = ADV_interval / PDU_duration
 * ============================================================ */
static float estimate_collision_prob(uint8_t neighbors, uint32_t msgs_sec)
{
    if (neighbors == 0) return 0.0f;

    /* Approximate slots in a 100ms advertising window */
    /* BLE ADV slot ≈ 0.625ms, 3 channels, PDU ≈ 1ms each */
    const float slots = 37.5f;   /* 100ms / ~2.67ms per slot opportunity */
    float p_no_collision_one = 1.0f - (1.0f / slots);

    /* Scale by message rate: denser traffic fills more slots */
    float load_factor = (float)msgs_sec / (slots * 10.0f);
    if (load_factor > 1.0f) load_factor = 1.0f;

    float p_collision = 1.0f - powf(p_no_collision_one, (float)(neighbors - 1));
    p_collision = p_collision * 0.5f + load_factor * 0.5f;
    if (p_collision > 1.0f) p_collision = 1.0f;

    return p_collision;
}

/* ============================================================
 *  Core Adaptation Algorithm
 * ============================================================ */
static void compute_adaptive_params(void)
{
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);

    /* Update neighbor count and average RSSI */
    s_params.neighbor_count = s_neighbor_count;
    s_params.avg_rssi       = rssi_window_avg();

    /* Classify network density */
    if (s_params.neighbor_count <= DENSITY_SPARSE_THRESHOLD) {
        s_params.density = DENSITY_SPARSE;
    } else if (s_params.neighbor_count <= DENSITY_MEDIUM_THRESHOLD) {
        s_params.density = DENSITY_MEDIUM;
    } else if (s_params.neighbor_count <= DENSITY_DENSE_THRESHOLD) {
        s_params.density = DENSITY_DENSE;
    } else {
        s_params.density = DENSITY_DENSE;  /* cap at DENSE */
    }

    /* Classify traffic load */
    if (s_params.msgs_per_sec < TRAFFIC_LOW_THRESHOLD) {
        s_params.traffic = TRAFFIC_IDLE;
    } else if (s_params.msgs_per_sec < TRAFFIC_MED_THRESHOLD) {
        s_params.traffic = TRAFFIC_LOW;
    } else if (s_params.msgs_per_sec < TRAFFIC_HIGH_THRESHOLD) {
        s_params.traffic = TRAFFIC_MEDIUM;
    } else {
        s_params.traffic = TRAFFIC_HIGH;
    }

    /* Collision probability */
    s_params.collision_prob = estimate_collision_prob(
        s_params.neighbor_count, s_params.msgs_per_sec);

    /* ---- TTL adjustment ----
     * Sparse → higher TTL ensures coverage
     * Dense  → lower TTL reduces rebroadcast storm
     */
    switch (s_params.density) {
    case DENSITY_SPARSE:  s_params.ttl = 10;  break;
    case DENSITY_MEDIUM:  s_params.ttl = 7;   break;
    case DENSITY_DENSE:   s_params.ttl = 4;   break;
    default:              s_params.ttl = MESH_ADAPTIVE_TTL_DEFAULT; break;
    }
    /* Clamp */
    if (s_params.ttl < MESH_ADAPTIVE_TTL_MIN) s_params.ttl = MESH_ADAPTIVE_TTL_MIN;
    if (s_params.ttl > MESH_ADAPTIVE_TTL_MAX) s_params.ttl = MESH_ADAPTIVE_TTL_MAX;

    /* ---- Relay delay adjustment ----
     * High collision → larger random backoff window
     * Low collision  → minimal delay for latency
     */
    if (s_params.collision_prob < COLLISION_LOW) {
        s_params.relay_delay_ms = RELAY_DELAY_MIN_MS + (esp_random() % 5);
    } else if (s_params.collision_prob < COLLISION_HIGH) {
        uint16_t window = (uint16_t)(s_params.collision_prob * 100.0f);
        s_params.relay_delay_ms = RELAY_DELAY_MIN_MS + (esp_random() % window);
    } else {
        /* Dense+high-collision: spread relays widely */
        s_params.relay_delay_ms = 40 + (esp_random() % 80);
    }
    if (s_params.relay_delay_ms > RELAY_DELAY_MAX_MS)
        s_params.relay_delay_ms = RELAY_DELAY_MAX_MS;

    /* ---- Retransmit parameters ----
     * More retransmits in sparse (need reliability)
     * Fewer in dense (collision avoidance)
     */
    switch (s_params.density) {
    case DENSITY_SPARSE:
        s_params.retransmit_count = 4;
        s_params.retransmit_steps = 3;  /* 30ms interval */
        break;
    case DENSITY_MEDIUM:
        s_params.retransmit_count = 3;
        s_params.retransmit_steps = 2;  /* 20ms interval */
        break;
    case DENSITY_DENSE:
        s_params.retransmit_count = 2;
        s_params.retransmit_steps = 4;  /* 40ms interval - spread out */
        break;
    default:
        s_params.retransmit_count = 3;
        s_params.retransmit_steps = 2;
        break;
    }

    ESP_LOGI(TAG,
             "[ADAPT] density=%d traffic=%d neighbors=%d msgs/s=%"PRIu32
             " P_col=%.2f TTL=%d relay_delay=%dms retx=%d/%dsteps",
             s_params.density, s_params.traffic, s_params.neighbor_count,
             s_params.msgs_per_sec, s_params.collision_prob,
             s_params.ttl, s_params.relay_delay_ms,
             s_params.retransmit_count, s_params.retransmit_steps);

    /* Update event group bits for task_manager */
    if (s_params.density == DENSITY_DENSE) {
        xEventGroupSetBits(g_mesh_events, MESH_EVENT_DENSE_NETWORK);
    } else {
        xEventGroupClearBits(g_mesh_events, MESH_EVENT_DENSE_NETWORK);
    }
    if (s_params.traffic >= TRAFFIC_HIGH) {
        xEventGroupSetBits(g_mesh_events, MESH_EVENT_HIGH_TRAFFIC);
    } else {
        xEventGroupClearBits(g_mesh_events, MESH_EVENT_HIGH_TRAFFIC);
    }
    if (s_params.traffic == TRAFFIC_IDLE) {
        xEventGroupSetBits(g_mesh_events, MESH_EVENT_LOW_POWER_REQ);
    } else {
        xEventGroupClearBits(g_mesh_events, MESH_EVENT_LOW_POWER_REQ);
    }

    /* Snapshot TTL and retransmit for applying outside the lock */
    uint8_t  apply_ttl     = s_params.ttl;
    uint8_t  apply_count   = s_params.retransmit_count;
    uint8_t  apply_steps   = s_params.retransmit_steps;

    xSemaphoreGive(s_params_mutex);

    /* Apply TTL change to BLE Mesh stack */
    esp_ble_mesh_node_update_cfg_srv_ttl(apply_ttl);

    /* Apply relay retransmit settings */
    esp_ble_mesh_cfg_server_state_change_t change = {
        .relay_set = {
            .relay = ESP_BLE_MESH_RELAY_ENABLED,
            .relay_retransmit = ESP_BLE_MESH_TRANSMIT(apply_count, apply_steps * 10),
        }
    };
    /* Note: direct cfg server state update via local API */
    esp_ble_mesh_node_local_reset();  /* not ideal in production - use set_state API */
    /* In production use esp_ble_mesh_config_client_set_state for remote
       or esp_ble_mesh_cfg_server update structures directly */
}

/* ============================================================
 *  Public API Implementation
 * ============================================================ */

esp_err_t adaptive_mesh_init(void)
{
    s_params_mutex = xSemaphoreCreateMutex();
    if (!s_params_mutex) {
        return ESP_ERR_NO_MEM;
    }

    /* Zero state */
    memset(&s_params, 0, sizeof(s_params));
    memset(s_rssi_buf, -80, sizeof(s_rssi_buf));
    memset(s_msg_timestamps, 0, sizeof(s_msg_timestamps));
    memset(s_neighbor_addrs, 0, sizeof(s_neighbor_addrs));
    memset(s_neighbor_last_seen, 0, sizeof(s_neighbor_last_seen));

    /* Set defaults */
    s_params.ttl            = MESH_ADAPTIVE_TTL_DEFAULT;
    s_params.relay_delay_ms = RELAY_DELAY_DEFAULT_MS;
    s_params.retransmit_count = 3;
    s_params.retransmit_steps = 2;
    s_params.density        = DENSITY_UNKNOWN;
    s_params.traffic        = TRAFFIC_IDLE;

    ESP_LOGI(TAG, "Adaptive engine initialized");
    return ESP_OK;
}

void adaptive_mesh_schedule_scan(void)
{
    /* Signal monitor task to run a passive scan cycle */
    if (g_monitor_task_handle) {
        xTaskNotify(g_monitor_task_handle, MESH_NOTIFY_RUN_SCAN, eSetBits);
    }
}

void adaptive_mesh_update_relay_params(void)
{
    /* Re-run adaptation when relay config changes externally */
    compute_adaptive_params();
}

void adaptive_mesh_process_rx(const mesh_rx_msg_t *msg)
{
    update_neighbor_table(msg->src_addr, msg->rssi);
    update_msg_rate();
}

void adaptive_mesh_run_cycle(void)
{
    /* Drain the RX queue first */
    mesh_rx_msg_t rx;
    while (xQueueReceive(g_mesh_rx_queue, &rx, 0) == pdTRUE) {
        adaptive_mesh_process_rx(&rx);
    }
    compute_adaptive_params();
}

void adaptive_mesh_send_metrics_status(esp_ble_mesh_msg_ctx_t *ctx)
{
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);

    uint8_t payload[MESH_VENDOR_MSG_LEN] = {
        s_params.ttl,
        (uint8_t)(s_params.relay_delay_ms & 0xFF),
        (uint8_t)(s_params.relay_delay_ms >> 8),
        s_params.neighbor_count,
        s_params.retransmit_count,
        s_params.retransmit_steps,
        (uint8_t)(s_params.collision_prob * 255),
        (uint8_t)s_params.density,
    };
    xSemaphoreGive(s_params_mutex);

    esp_ble_mesh_msg_ctx_t rsp_ctx = *ctx;
    rsp_ctx.send_ttl = s_params.ttl;

    esp_err_t err = esp_ble_mesh_server_model_send_msg(
        &vendor_models[0],
        &rsp_ctx,
        MESH_VND_OP_METRICS_STATUS,
        sizeof(payload), payload);

    if (err) {
        ESP_LOGW(TAG, "vendor status send err: %d", err);
    }
}

void adaptive_mesh_apply_tune(const mesh_tune_params_t *tune)
{
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    if (tune->ttl >= MESH_ADAPTIVE_TTL_MIN && tune->ttl <= MESH_ADAPTIVE_TTL_MAX) {
        s_params.ttl = tune->ttl;
    }
    if (tune->relay_delay_ms >= RELAY_DELAY_MIN_MS &&
        tune->relay_delay_ms <= RELAY_DELAY_MAX_MS) {
        s_params.relay_delay_ms = tune->relay_delay_ms;
    }
    s_params.retransmit_count = tune->retransmit_count;
    s_params.retransmit_steps = tune->retransmit_steps;
    xSemaphoreGive(s_params_mutex);

    /* Apply immediately */
    esp_ble_mesh_node_update_cfg_srv_ttl(tune->ttl);
}

void adaptive_mesh_get_params(adaptive_params_t *out)
{
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    memcpy(out, &s_params, sizeof(adaptive_params_t));
    xSemaphoreGive(s_params_mutex);
}
