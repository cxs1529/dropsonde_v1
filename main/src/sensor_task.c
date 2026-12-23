/**
 * ==============================================================================
 * @file    sensor_task.c
 * @brief   I2C Environmental Sensor (BME280/BMP280) & Calibrated Vin ADC Task.
 * 
 * @details
 * Operates at 1Hz:
 * - Polls BME280/BMP280 over I2C (Temperature, Humidity, Pressure).
 * - Immediately takes 50 consecutive raw 12-bit ADC readings (0 - 4095) on
 *   VIN_ADC_CHANNEL (GPIO 4 / ADC1_CH4), computes their arithmetic mean, passes
 *   it through the EMA filter (`filt_V`), and converts to real input voltage:
 *       Vin = (vin_cal_m * clean_raw) + vin_cal_b
 *   using defaults m = 0.0028, b = 0.1522 unless overridden by user calibration
 *   stored in NVS flash (`vin_cal` namespace).
 * - Exposes both calibrated `voltage` (V) and `raw_adc` atomically via
 *   `sensor_data_mutex` for 1Hz SD logging, Live Dashboard, and Calibration UI.
 * ==============================================================================
 */

#include "sensor_task.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "bmp280.h"
#include "config.h"
#include "ema_filter.h"
#include <string.h>
#include <math.h>

static const char *TAG = "SENSOR_TASK";

// Initial global EMA smoothing alpha values
float ema_alpha_temp  = 0.15f;
float ema_alpha_rh    = 0.15f;
float ema_alpha_press = 0.1f;
float ema_alpha_volt  = 0.2f;

// Active linear Vin calibration coefficients: Vin = (vin_cal_m * rawADC) + vin_cal_b
float vin_cal_m = VIN_CAL_DEFAULT_M;
float vin_cal_b = VIN_CAL_DEFAULT_B;

static i2c_master_bus_handle_t bus_handle = NULL;
static i2c_master_dev_handle_t dev_handle = NULL;
static adc_oneshot_unit_handle_t adc1_handle = NULL;

void load_vin_calibration_from_nvs(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(VIN_CAL_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "No custom Vin calibration in NVS; using defaults m=%.6f, b=%.6f",
                 (double)vin_cal_m, (double)vin_cal_b);
        return;
    }

    float stored_m = VIN_CAL_DEFAULT_M;
    float stored_b = VIN_CAL_DEFAULT_B;
    size_t len_m = sizeof(float);
    size_t len_b = sizeof(float);

    esp_err_t err_m = nvs_get_blob(handle, "cal_m", &stored_m, &len_m);
    esp_err_t err_b = nvs_get_blob(handle, "cal_b", &stored_b, &len_b);
    nvs_close(handle);

    if (err_m == ESP_OK && err_b == ESP_OK && isfinite(stored_m) && isfinite(stored_b)) {
        if (sensor_data_mutex) xSemaphoreTake(sensor_data_mutex, portMAX_DELAY);
        vin_cal_m = stored_m;
        vin_cal_b = stored_b;
        if (sensor_data_mutex) xSemaphoreGive(sensor_data_mutex);
        ESP_LOGI(TAG, "Loaded Vin calibration from NVS: m=%.6f, b=%.6f",
                 (double)stored_m, (double)stored_b);
    } else {
        ESP_LOGW(TAG, "NVS calibration incomplete; using defaults m=%.6f, b=%.6f",
                 (double)vin_cal_m, (double)vin_cal_b);
    }
}

esp_err_t save_vin_calibration_to_nvs(float new_m, float new_b) {
    if (!isfinite(new_m) || !isfinite(new_b)) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(VIN_CAL_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS namespace '%s': %s", VIN_CAL_NVS_NAMESPACE, esp_err_to_name(err));
        return err;
    }

    err = nvs_set_blob(handle, "cal_m", &new_m, sizeof(float));
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, "cal_b", &new_b, sizeof(float));
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err == ESP_OK) {
        if (sensor_data_mutex) xSemaphoreTake(sensor_data_mutex, portMAX_DELAY);
        vin_cal_m = new_m;
        vin_cal_b = new_b;
        // Immediately recalculate displayed voltage from latest raw_adc
        float updated_v = (vin_cal_m * current_sensor_data.raw_adc) + vin_cal_b;
        if (updated_v < 0.0f) updated_v = 0.0f;
        current_sensor_data.voltage = updated_v;
        if (sensor_data_mutex) xSemaphoreGive(sensor_data_mutex);

        ESP_LOGI(TAG, "Saved new Vin calibration to NVS: m=%.6f, b=%.6f",
                 (double)new_m, (double)new_b);
    }
    return err;
}

void get_vin_calibration(float *out_m, float *out_b) {
    if (sensor_data_mutex) xSemaphoreTake(sensor_data_mutex, portMAX_DELAY);
    if (out_m) *out_m = vin_cal_m;
    if (out_b) *out_b = vin_cal_b;
    if (sensor_data_mutex) xSemaphoreGive(sensor_data_mutex);
}

static void init_vin_adc(void) {
    if (adc1_handle != NULL) return;

    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = VIN_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    if (adc_oneshot_new_unit(&init_cfg, &adc1_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize ADC1 unit for Vin");
        adc1_handle = NULL;
        return;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT, // 12-bit raw digital output (0 - 4095)
        .atten = VIN_ADC_ATTEN,
    };
    if (adc_oneshot_config_channel(adc1_handle, VIN_ADC_CHANNEL, &chan_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure ADC1 channel %d", VIN_ADC_CHANNEL);
    } else {
        ESP_LOGI(TAG, "Vin ADC initialized on ADC1_CH%d (GPIO 4), averaging %d samples/cycle",
                 VIN_ADC_CHANNEL, VIN_ADC_SAMPLES);
    }
}

/**
 * @brief Acquires 50 consecutive raw analog samples and returns their arithmetic mean.
 */
static float read_vin_raw_average(void) {
    if (adc1_handle == NULL) return 0.0f;

    int64_t sum = 0;
    int valid_count = 0;
    for (int i = 0; i < VIN_ADC_SAMPLES; i++) {
        int raw_val = 0;
        if (adc_oneshot_read(adc1_handle, VIN_ADC_CHANNEL, &raw_val) == ESP_OK) {
            sum += raw_val;
            valid_count++;
        }
    }
    return (valid_count > 0) ? ((float)sum / (float)valid_count) : 0.0f;
}

void sensor_prepare_for_sleep(void) {
    // 1. Power down SAR ADC unit cleanly
    if (adc1_handle != NULL) {
        adc_oneshot_del_unit(adc1_handle);
        adc1_handle = NULL;
    }

    // 2. Release I2C bus and isolate SDA/SCL in High-Z (no pull-downs/pull-ups)
    // so IRLD024 low-side ground switching does not leak current through GPIO 5/6.
    if (dev_handle != NULL && bus_handle != NULL) {
        i2c_master_bus_rm_device(dev_handle);
        dev_handle = NULL;
    }
    if (bus_handle != NULL) {
        i2c_del_master_bus(bus_handle);
        bus_handle = NULL;
    }
    gpio_pullup_dis(I2C_SDA_PIN);
    gpio_pullup_dis(I2C_SCL_PIN);
    gpio_pulldown_dis(I2C_SDA_PIN);
    gpio_pulldown_dis(I2C_SCL_PIN);
    gpio_set_direction(I2C_SDA_PIN, GPIO_MODE_DISABLE);
    gpio_set_direction(I2C_SCL_PIN, GPIO_MODE_DISABLE);
}

static bool init_bme_hardware(bmp280_t *dev, bool *is_bme280) {
    if (bus_handle == NULL) {
        i2c_master_bus_config_t i2c_bus_config = {
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .i2c_port = -1, 
            .scl_io_num = I2C_SCL_PIN,
            .sda_io_num = I2C_SDA_PIN,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        if (i2c_new_master_bus(&i2c_bus_config, &bus_handle) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to create I2C master bus");
            return false;
        }
    }

    if (dev_handle == NULL) {
        i2c_device_config_t dev_config = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = BMP280_I2C_ADDRESS_0,
            .scl_speed_hz = 100000, 
        };
        if (i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to add BMP/BME280 to I2C bus");
            return false;
        }
    }

    bmp280_params_t params;
    bmp280_init_default_params(&params);
    memset(dev, 0, sizeof(bmp280_t));
    bmp280_init_desc(dev, dev_handle);

    if (bmp280_init(dev, &params) != ESP_OK) {
        ESP_LOGE(TAG, "BME280/BMP280 initialization failed! Check wiring.");
        return false;
    }

    *is_bme280 = (dev->id == BME280_CHIP_ID);
    ESP_LOGI(TAG, "I2C Sensor found: %s", *is_bme280 ? "BME280" : "BMP280");
    return true;
}

void bme280_task(void *pvParameters) {
    // 1. Initialize Vin Oneshot ADC (GPIO 4 / ADC1_CH4)
    init_vin_adc();

    // 2. Initialize BME280/BMP280 over I2C
    bmp280_t dev = {0};
    bool is_bme280 = false;
    bool sensor_ready = init_bme_hardware(&dev, &is_bme280);

    // 3. Initialize EMA Filters
    ema_filter_t filt_T, filt_RH, filt_P, filt_V;
    ema_filter_init(&filt_T, ema_alpha_temp);
    ema_filter_init(&filt_RH, ema_alpha_rh);
    ema_filter_init(&filt_P, ema_alpha_press);
    ema_filter_init(&filt_V, ema_alpha_volt);

    float pressure = 0.0f, temperature = 0.0f, humidity = 0.0f;

    // 4. 1Hz Synchronous Acquisition Loop (BME280 + 50x Consecutive Vin ADC)
    while (1) {
        if (periph_bus_paused || system_going_to_sleep) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!sensor_ready) {
            sensor_ready = init_bme_hardware(&dev, &is_bme280);
        }

        bool bme_ok = false;
        if (sensor_ready) {
            bme_ok = (bmp280_read_float(&dev, &temperature, &pressure, &humidity) == ESP_OK);
            if (!bme_ok) {
                ESP_LOGE(TAG, "Failed to read BME280/BMP280 sensor data");
                sensor_ready = false;
            }
        }

        // Read 50 consecutive analog samples immediately after BME280 acquisition
        float raw_vin_avg = read_vin_raw_average();
        filt_V.alpha = ema_alpha_volt;
        float clean_raw = ema_filter_update(&filt_V, raw_vin_avg);

        float local_m = VIN_CAL_DEFAULT_M;
        float local_b = VIN_CAL_DEFAULT_B;
        get_vin_calibration(&local_m, &local_b);

        float cal_vin = (local_m * clean_raw) + local_b;
        if (cal_vin < 0.0f) cal_vin = 0.0f;

        if (bme_ok) {
            float pressure_mbar = pressure / 100.0f;

            filt_T.alpha = ema_alpha_temp;
            filt_RH.alpha = ema_alpha_rh;
            filt_P.alpha = ema_alpha_press;

            float clean_t = ema_filter_update(&filt_T, temperature);
            float clean_rh = ema_filter_update(&filt_RH, humidity);
            float clean_p = ema_filter_update(&filt_P, pressure_mbar);

            if (sensor_data_mutex) {
                xSemaphoreTake(sensor_data_mutex, portMAX_DELAY);
                current_sensor_data.temperature = clean_t;
                current_sensor_data.humidity = clean_rh;
                current_sensor_data.pressure = clean_p;
                current_sensor_data.raw_adc_inst = raw_vin_avg;
                current_sensor_data.raw_adc = clean_raw;
                current_sensor_data.voltage = cal_vin;
                xSemaphoreGive(sensor_data_mutex);
            }

            if (is_bme280) {
                printf("[BME280] Temp: %.2f *C | RH: %.2f %% | Press: %.2f mbar | Vin: %.2f V (raw: %.1f)\n",
                       clean_t, clean_rh, clean_p, cal_vin, clean_raw);
            } else {
                printf("[BMP280] Temp: %.2f *C | Press: %.2f mbar | Vin: %.2f V (raw: %.1f)\n",
                       clean_t, clean_p, cal_vin, clean_raw);
            }
        } else {
            // Even if BME280 is temporarily disconnected, keep Vin and raw ADC updated at 1Hz
            if (sensor_data_mutex) {
                xSemaphoreTake(sensor_data_mutex, portMAX_DELAY);
                current_sensor_data.raw_adc_inst = raw_vin_avg;
                current_sensor_data.raw_adc = clean_raw;
                current_sensor_data.voltage = cal_vin;
                xSemaphoreGive(sensor_data_mutex);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
