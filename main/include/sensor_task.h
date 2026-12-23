/**
 * ==============================================================================
 * @file    sensor_task.h
 * @brief   Header interface for the I2C environmental sensor & Vin ADC task.
 * ==============================================================================
 */
#ifndef SENSOR_TASK_H
#define SENSOR_TASK_H

#include "esp_err.h"

void bme280_task(void *pvParameters);
void sensor_prepare_for_sleep(void);

/**
 * @brief Loads Vin calibration slope (m) and offset (b) from NVS, falling back
 *        to VIN_CAL_DEFAULT_M (0.0028) and VIN_CAL_DEFAULT_B (0.1522).
 */
void load_vin_calibration_from_nvs(void);

/**
 * @brief Atomically updates active Vin calibration coefficients and saves them
 *        into Non-Volatile Storage (NVS) flash so they persist across reboots/sleep.
 */
esp_err_t save_vin_calibration_to_nvs(float new_m, float new_b);

/**
 * @brief Thread-safe getter for active Vin calibration parameters.
 */
void get_vin_calibration(float *out_m, float *out_b);

#endif // SENSOR_TASK_H
