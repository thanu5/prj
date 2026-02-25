/*
 * task_manager.h
 * FreeRTOS task management with dynamic priority scaling
 */
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_err.h"
#include "mesh_adaptive.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  Task priorities (1=lowest, configMAX_PRIORITIES-1=highest)
 * ============================================================ */
#define TASK_PRIO_IDLE_BASE         2
#define TASK_PRIO_RELAY_BASE        5
#define TASK_PRIO_MONITOR_BASE      4
#define TASK_PRIO_POWER_BASE        3

#define TASK_PRIO_RELAY_HIGH        7   /* elevated under high traffic */
#define TASK_PRIO_MONITOR_HIGH      6
#define TASK_PRIO_RELAY_LOW         3   /* reduced when idle/sparse */

/* ============================================================
 *  Task stack sizes
 * ============================================================ */
#define TASK_STACK_RELAY            3072
#define TASK_STACK_MONITOR          4096
#define TASK_STACK_POWER            2048

/* ============================================================
 *  Task notification values
 * ============================================================ */
#define MESH_NOTIFY_RUN_SCAN        BIT0
#define MESH_NOTIFY_SEND_NOW        BIT1
#define MESH_NOTIFY_SLEEP_NOW       BIT2
#define MESH_NOTIFY_WAKE_UP         BIT3

/* ============================================================
 *  Queue parameters
 * ============================================================ */
#define MESH_RX_QUEUE_LEN           32
#define MESH_TX_QUEUE_LEN           16

/* ============================================================
 *  Global FreeRTOS objects (defined in task_manager.c)
 * ============================================================ */
extern QueueHandle_t     g_mesh_rx_queue;
extern QueueHandle_t     g_mesh_tx_queue;
extern SemaphoreHandle_t g_density_mutex;
extern EventGroupHandle_t g_mesh_events;
extern TaskHandle_t      g_relay_task_handle;
extern TaskHandle_t      g_monitor_task_handle;
extern TaskHandle_t      g_power_task_handle;

/* ============================================================
 *  TX message structure
 * ============================================================ */
typedef struct {
    uint16_t dst_addr;
    uint8_t  ttl;
    uint8_t  payload[11];   /* max unsegmented vendor payload */
    uint8_t  len;
    uint8_t  priority;       /* 0=normal, 1=urgent */
} mesh_tx_msg_t;

/* ============================================================
 *  Public API
 * ============================================================ */

/**
 * @brief Create and start all FreeRTOS tasks.
 */
esp_err_t task_manager_create_tasks(void);

/**
 * @brief Dynamically adjust task priorities based on network state.
 *        Called by monitor task after each adaptation cycle.
 */
void task_manager_adjust_priorities(const adaptive_params_t *params);

#ifdef __cplusplus
}
#endif
