/*
 * mesh_adaptive.h
 * Cross-layer adaptive engine: BLE Mesh params <-> FreeRTOS scheduling
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "esp_ble_mesh_defs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  Constants
 * ============================================================ */

/* TTL range */
#define MESH_ADAPTIVE_TTL_MIN       3
#define MESH_ADAPTIVE_TTL_DEFAULT   7
#define MESH_ADAPTIVE_TTL_MAX       127

/* Relay delay range (ms) */
#define RELAY_DELAY_MIN_MS          5
#define RELAY_DELAY_MAX_MS          200
#define RELAY_DELAY_DEFAULT_MS      20

/* Density thresholds (neighbor count) */
#define DENSITY_SPARSE_THRESHOLD    3
#define DENSITY_MEDIUM_THRESHOLD    8
#define DENSITY_DENSE_THRESHOLD     15

/* Traffic load thresholds (msgs/sec) */
#define TRAFFIC_LOW_THRESHOLD       2
#define TRAFFIC_MED_THRESHOLD       10
#define TRAFFIC_HIGH_THRESHOLD      25

/* Collision probability thresholds */
#define COLLISION_LOW               0.10f
#define COLLISION_HIGH              0.40f

/* Vendor model IDs */
#define MESH_MODEL_ID_ADAPTIVE      0x0001
#define MESH_VND_OP_METRICS_GET     ESP_BLE_MESH_MODEL_OP_3(0x00, MESH_COMPANY_ID)
#define MESH_VND_OP_METRICS_STATUS  ESP_BLE_MESH_MODEL_OP_3(0x01, MESH_COMPANY_ID)
#define MESH_VND_OP_TUNE_SET        ESP_BLE_MESH_MODEL_OP_3(0x02, MESH_COMPANY_ID)
#define MESH_VENDOR_MSG_LEN         8   /* bytes in metrics status payload */

/* Event group bits */
#define MESH_EVENT_PROVISIONED      BIT0
#define MESH_EVENT_DENSE_NETWORK    BIT1
#define MESH_EVENT_HIGH_TRAFFIC     BIT2
#define MESH_EVENT_LOW_POWER_REQ    BIT3
#define MESH_EVENT_SCAN_DONE        BIT4

/* ============================================================
 *  Data Structures
 * ============================================================ */

/** Network density state */
typedef enum {
    DENSITY_UNKNOWN = 0,
    DENSITY_SPARSE,
    DENSITY_MEDIUM,
    DENSITY_DENSE,
} network_density_t;

/** Traffic load state */
typedef enum {
    TRAFFIC_IDLE = 0,
    TRAFFIC_LOW,
    TRAFFIC_MEDIUM,
    TRAFFIC_HIGH,
} traffic_load_t;

/** Adaptive parameters - written by monitor, read by relay/power tasks */
typedef struct {
    uint8_t          ttl;               /* Current TTL setting */
    uint16_t         relay_delay_ms;    /* Computed relay backoff delay */
    uint8_t          retransmit_count;  /* Net/relay retransmit count */
    uint8_t          retransmit_steps;  /* Retransmit interval steps (10ms each) */
    network_density_t density;          /* Estimated density level */
    traffic_load_t   traffic;           /* Current traffic load */
    float            collision_prob;    /* Estimated collision probability [0,1] */
    uint8_t          neighbor_count;    /* RSSI-seen active neighbors */
    uint32_t         msgs_per_sec;      /* Rolling message rate */
    int8_t           avg_rssi;          /* Average neighbor RSSI (dBm) */
} adaptive_params_t;

/** Snapshot of a received mesh message for metric collection */
typedef struct {
    uint16_t src_addr;
    uint16_t dst_addr;
    int8_t   rssi;
    uint8_t  ttl;
    uint32_t opcode;
    int64_t  timestamp;   /* us from esp_timer_get_time() */
} mesh_rx_msg_t;

/** Tuning parameters sent via vendor model */
typedef struct {
    uint8_t  ttl;
    uint16_t relay_delay_ms;
    uint8_t  retransmit_count;
    uint8_t  retransmit_steps;
    uint8_t  reserved[3];
} __attribute__((packed)) mesh_tune_params_t;

/* ============================================================
 *  Public API
 * ============================================================ */

/**
 * @brief Initialize the adaptive mesh engine.
 *        Creates mutexes, initialises state to defaults.
 *        Must be called before ble_mesh_init().
 */
esp_err_t adaptive_mesh_init(void);

/**
 * @brief Trigger a neighbor scan to refresh density estimate.
 *        Schedules a one-shot passive advertising scan.
 */
void adaptive_mesh_schedule_scan(void);

/**
 * @brief Update relay parameters after config change.
 */
void adaptive_mesh_update_relay_params(void);

/**
 * @brief Feed a newly received message into the metrics engine.
 *        Called from the RX processing task.
 */
void adaptive_mesh_process_rx(const mesh_rx_msg_t *msg);

/**
 * @brief Run the adaptation algorithm; called periodically by monitor task.
 *        Re-computes TTL, relay delay, retransmit params and applies them.
 */
void adaptive_mesh_run_cycle(void);

/**
 * @brief Send current adaptive metrics via vendor model STATUS message.
 */
void adaptive_mesh_send_metrics_status(esp_ble_mesh_msg_ctx_t *ctx);

/**
 * @brief Apply externally commanded tuning parameters.
 */
void adaptive_mesh_apply_tune(const mesh_tune_params_t *tune);

/**
 * @brief Read a snapshot of current adaptive parameters (thread-safe).
 */
void adaptive_mesh_get_params(adaptive_params_t *out);

#ifdef __cplusplus
}
#endif
