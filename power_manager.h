/*
 * power_manager.h / power_manager.c (combined for brevity)
 * Light-sleep scheduling for energy efficiency
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize power management.
 *        Configures light-sleep wake sources (timer + BLE activity).
 */
esp_err_t power_manager_init(void);

/**
 * @brief Enter light sleep for the specified duration (ms).
 *        BLE activity or timer expiry will wake the device.
 */
void power_manager_enter_light_sleep(uint32_t sleep_ms);

/**
 * @brief Ensure device is in full-power mode (cancel pending sleep).
 */
void power_manager_ensure_active(void);

#ifdef __cplusplus
}
#endif
