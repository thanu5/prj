/*
 * =============================================================================
 *  Adaptive Low-Latency BLE Mesh + FreeRTOS Framework
 *  Target: ESP32-WROOM-32U / ESP32-NodeMCU
 *  Framework: ESP-IDF v5.x
 *
 *  Features:
 *   - Dynamic TTL adjustment based on network density
 *   - Adaptive relay delay using collision probability estimation
 *   - FreeRTOS task priority scaling under traffic load
 *   - Light-sleep idle management for energy efficiency
 *   - Vendor model for cross-layer metric exchange
 *   - RSSI-based neighbor density estimation
 * =============================================================================
 */

#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#include "esp_ble_mesh_defs.h"
#include "esp_ble_mesh_common_api.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_provisioning_api.h"
#include "esp_ble_mesh_config_model_api.h"
#include "esp_ble_mesh_generic_model_api.h"
#include "esp_ble_mesh_sensor_model_api.h"
#include "esp_ble_mesh_local_data_operation_api.h"

#include "mesh_adaptive.h"
#include "task_manager.h"
#include "power_manager.h"

static const char *TAG = "BLE_MESH_ADAPTIVE";

/* ============================================================
 *  BLE Mesh Static Configuration
 * ============================================================ */
#define MESH_COMPANY_ID         0x02E5   /* Espressif */
#define MESH_PRODUCT_ID         0x0001
#define MESH_VERSION_ID         0x0001
#define MESH_PROV_OOB_INFO      0x0000
#define MESH_PROV_URI           "https://adaptive-mesh.local"

/* Device UUID - last 2 bytes will be overwritten with chip ID */
static uint8_t dev_uuid[16] = {
    0xAD, 0xAP, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00
};

/* ============================================================
 *  BLE Mesh Model Declarations
 * ============================================================ */

/* Config Server - mandatory on all nodes */
static esp_ble_mesh_cfg_srv_t cfg_server = {
    .relay           = ESP_BLE_MESH_RELAY_ENABLED,
    .beacon          = ESP_BLE_MESH_BEACON_ENABLED,
    .friend_state    = ESP_BLE_MESH_FRIEND_NOT_SUPPORTED,
    .gatt_proxy      = ESP_BLE_MESH_GATT_PROXY_ENABLED,
    .default_ttl     = MESH_ADAPTIVE_TTL_DEFAULT,
    /* Relay retransmit: count=3, interval steps=1 (10ms) */
    .net_transmit    = ESP_BLE_MESH_TRANSMIT(3, 20),
    .relay_retransmit = ESP_BLE_MESH_TRANSMIT(3, 20),
};

/* Generic OnOff Server (used as data model for demo payloads) */
ESP_BLE_MESH_MODEL_PUB_DEFINE(onoff_pub, 2 + 3, ROLE_NODE);

static esp_ble_mesh_gen_onoff_srv_t onoff_server = {
    .rsp_ctrl = {
        .get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
        .set_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    },
};

/* Vendor Model for adaptive metrics exchange */
ESP_BLE_MESH_MODEL_PUB_DEFINE(vendor_pub, 3 + MESH_VENDOR_MSG_LEN, ROLE_NODE);

static esp_ble_mesh_model_op_t vendor_op[] = {
    ESP_BLE_MESH_MODEL_OP(MESH_VND_OP_METRICS_GET,   0),
    ESP_BLE_MESH_MODEL_OP(MESH_VND_OP_METRICS_STATUS, MESH_VENDOR_MSG_LEN),
    ESP_BLE_MESH_MODEL_OP(MESH_VND_OP_TUNE_SET,      sizeof(mesh_tune_params_t)),
    ESP_BLE_MESH_MODEL_OP_END,
};

static esp_ble_mesh_model_t vendor_models[] = {
    ESP_BLE_MESH_VENDOR_MODEL(MESH_COMPANY_ID, MESH_MODEL_ID_ADAPTIVE,
                               vendor_op, &vendor_pub, NULL),
};

/* SIG models on Element 0 */
static esp_ble_mesh_model_t root_models[] = {
    ESP_BLE_MESH_MODEL_CFG_SRV(&cfg_server),
    ESP_BLE_MESH_MODEL_GEN_ONOFF_SRV(&onoff_pub, &onoff_server),
};

/* Element array */
static esp_ble_mesh_elem_t elements[] = {
    ESP_BLE_MESH_ELEMENT(0, root_models, vendor_models),
};

/* Composition data */
static esp_ble_mesh_comp_t composition = {
    .cid          = MESH_COMPANY_ID,
    .pid          = MESH_PRODUCT_ID,
    .vid          = MESH_VERSION_ID,
    .element_count = ARRAY_SIZE(elements),
    .elements     = elements,
};

/* Provisioning data */
static esp_ble_mesh_prov_t provision = {
    .uuid             = dev_uuid,
    .output_size      = 0,
    .output_actions   = 0,
    .input_size       = 0,
    .input_actions    = 0,
};

/* ============================================================
 *  FreeRTOS Objects (defined in task_manager.c, extern here)
 * ============================================================ */
extern QueueHandle_t    g_mesh_rx_queue;
extern QueueHandle_t    g_mesh_tx_queue;
extern SemaphoreHandle_t g_density_mutex;
extern EventGroupHandle_t g_mesh_events;
extern TaskHandle_t     g_relay_task_handle;
extern TaskHandle_t     g_monitor_task_handle;
extern TaskHandle_t     g_power_task_handle;

/* ============================================================
 *  BLE Mesh Provisioning Callback
 * ============================================================ */
static void mesh_prov_cb(esp_ble_mesh_prov_cb_event_t event,
                          esp_ble_mesh_prov_cb_param_t *param)
{
    switch (event) {
    case ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT:
        ESP_LOGI(TAG, "[PROV] Node provisioned. Addr=0x%04x, NetIdx=0x%04x",
                 param->node_prov_complete.addr,
                 param->node_prov_complete.net_idx);
        /* Signal provisioning done to tasks */
        xEventGroupSetBits(g_mesh_events, MESH_EVENT_PROVISIONED);
        /* Trigger initial density estimation */
        adaptive_mesh_schedule_scan();
        break;

    case ESP_BLE_MESH_NODE_PROV_RESET_EVT:
        ESP_LOGW(TAG, "[PROV] Node reset - returning to unprovisioned");
        xEventGroupClearBits(g_mesh_events, MESH_EVENT_PROVISIONED);
        break;

    case ESP_BLE_MESH_PROV_REGISTER_COMP_EVT:
        ESP_LOGI(TAG, "[PROV] Register complete, err=%d", param->prov_register_comp.err_code);
        break;

    default:
        break;
    }
}

/* ============================================================
 *  BLE Mesh Config Model Callback
 * ============================================================ */
static void mesh_config_cb(esp_ble_mesh_cfg_server_cb_event_t event,
                            esp_ble_mesh_cfg_server_cb_param_t *param)
{
    if (event == ESP_BLE_MESH_CFG_SERVER_STATE_CHANGE_EVT) {
        switch (param->ctx.recv_op) {
        case ESP_BLE_MESH_MODEL_OP_NODE_RESET:
            ESP_LOGW(TAG, "[CFG] Node reset via Config Server");
            esp_ble_mesh_node_local_reset();
            break;
        case ESP_BLE_MESH_MODEL_OP_RELAY_SET:
            ESP_LOGI(TAG, "[CFG] Relay state changed");
            /* Re-evaluate relay parameters after state change */
            adaptive_mesh_update_relay_params();
            break;
        default:
            break;
        }
    }
}

/* ============================================================
 *  Generic OnOff Model Callback
 * ============================================================ */
static void mesh_generic_cb(esp_ble_mesh_generic_server_cb_event_t event,
                              esp_ble_mesh_generic_server_cb_param_t *param)
{
    if (event == ESP_BLE_MESH_GENERIC_SERVER_STATE_CHANGE_EVT) {
        mesh_rx_msg_t rx_msg = {
            .src_addr  = param->ctx.addr,
            .dst_addr  = param->ctx.recv_dst,
            .rssi      = param->ctx.recv_rssi,
            .ttl       = param->ctx.recv_ttl,
            .timestamp = esp_timer_get_time(),
            .opcode    = param->ctx.recv_op,
        };
        /* Feed received message metrics into adaptive engine */
        if (xQueueSend(g_mesh_rx_queue, &rx_msg, 0) != pdTRUE) {
            ESP_LOGW(TAG, "[GEN] RX queue full, dropping metric");
        }
    }
}

/* ============================================================
 *  Vendor Model Callback
 * ============================================================ */
static void mesh_vendor_cb(esp_ble_mesh_model_cb_event_t event,
                            esp_ble_mesh_model_cb_param_t *param)
{
    switch (event) {
    case ESP_BLE_MESH_MODEL_OPERATION_EVT: {
        uint32_t opcode = param->model_operation.opcode;
        uint8_t *data   = param->model_operation.msg;
        uint16_t len    = param->model_operation.length;

        ESP_LOGD(TAG, "[VENDOR] Op=0x%06"PRIx32" len=%d from 0x%04x",
                 opcode, len, param->model_operation.ctx->addr);

        if (opcode == MESH_VND_OP_METRICS_GET) {
            /* Respond with our current adaptive metrics */
            adaptive_mesh_send_metrics_status(param->model_operation.ctx);

        } else if (opcode == MESH_VND_OP_TUNE_SET && len == sizeof(mesh_tune_params_t)) {
            mesh_tune_params_t *tune = (mesh_tune_params_t *)data;
            adaptive_mesh_apply_tune(tune);
            ESP_LOGI(TAG, "[VENDOR] Tune applied: TTL=%d relay_delay=%dms",
                     tune->ttl, tune->relay_delay_ms);
        }
        break;
    }
    case ESP_BLE_MESH_MODEL_SEND_COMP_EVT:
        if (param->model_send_comp.err_code) {
            ESP_LOGW(TAG, "[VENDOR] Send failed: %d", param->model_send_comp.err_code);
        }
        break;
    default:
        break;
    }
}

/* ============================================================
 *  BLE Mesh Initialization
 * ============================================================ */
static esp_err_t ble_mesh_init(void)
{
    esp_err_t err;

    /* Patch UUID with chip ID for uniqueness */
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    memcpy(dev_uuid + 10, mac, 6);

    /* Register callbacks */
    esp_ble_mesh_register_prov_callback(mesh_prov_cb);
    esp_ble_mesh_register_config_server_callback(mesh_config_cb);
    esp_ble_mesh_register_generic_server_callback(mesh_generic_cb);
    esp_ble_mesh_register_custom_model_callback(mesh_vendor_cb);

    err = esp_ble_mesh_init(&provision, &composition);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_mesh_init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_ble_mesh_node_prov_enable(
        ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ble_mesh_node_prov_enable failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "BLE Mesh initialized. UUID: "
             "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
             dev_uuid[0],  dev_uuid[1],  dev_uuid[2],  dev_uuid[3],
             dev_uuid[4],  dev_uuid[5],  dev_uuid[6],  dev_uuid[7],
             dev_uuid[8],  dev_uuid[9],  dev_uuid[10], dev_uuid[11],
             dev_uuid[12], dev_uuid[13], dev_uuid[14], dev_uuid[15]);

    return ESP_OK;
}

/* ============================================================
 *  app_main
 * ============================================================ */
void app_main(void)
{
    esp_err_t err;

    ESP_LOGI(TAG, "=== Adaptive BLE Mesh Framework Starting ===");
    ESP_LOGI(TAG, "ESP-IDF: %s | FreeRTOS: %s", esp_get_idf_version(), tskKERNEL_VERSION_NUMBER);

    /* NVS - required by BLE stack */
    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    /* Initialize adaptive mesh engine (state + mutexes + queues) */
    err = adaptive_mesh_init();
    ESP_ERROR_CHECK(err);

    /* Initialize power manager (light sleep config) */
    err = power_manager_init();
    ESP_ERROR_CHECK(err);

    /* Create FreeRTOS tasks with initial priorities */
    err = task_manager_create_tasks();
    ESP_ERROR_CHECK(err);

    /* Initialize and start BLE Mesh */
    err = ble_mesh_init();
    ESP_ERROR_CHECK(err);

    ESP_LOGI(TAG, "Startup complete. Awaiting provisioning...");
    /* app_main can exit; FreeRTOS scheduler keeps tasks alive */
}
