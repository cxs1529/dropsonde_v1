/**
 * ==============================================================================
 * @file    main.c
 * @brief   Application Entry Point, Two-Stage IO2 Wakeup & Web Deep-Sleep Supervisor.
 * 
 * @details
 * POWER ARCHITECTURE:
 * -------------------
 * 1. OPTION 3 TWO-STAGE WAKEUP VERIFICATION ON IO2 (GPIO 2):
 *    - When woken from Deep Sleep via `WAKEUP_REED_PIN` (GPIO 2), `app_main()`
 *      checks `IO2` every 50 ms for 2.0 continuous seconds BEFORE enabling GPIO 8
 *      (GPS/BME280 power), mounting the SD card, or turning on Wi-Fi.
 *    - If the magnet was present for less than 2 seconds (e.g., spurious shock,
 *      EMI transient, or accidental magnet brush), the ESP32-C3 immediately re-arms
 *      the RTC GPIO wakeup and drops back into Deep Sleep in <100 ms.
 *    - Once 2.0 seconds of continuous magnet presence is verified (or on normal
 *      cold power-on / USB flash), GPIO holds are released, GPIO 8 goes HIGH to
 *      power up the BME280 and GPS, the SD card mounts and begins 1Hz logging,
 *      and the Wi-Fi Captive Portal starts.
 *
 * 2. SAFE SHUTDOWN SEQUENCE (Web Dashboard 2s Hold + "sleep" Keyword):
 *    - Broadcasts `"sleeping": true` on `/api/live` so the dashboard displays
 *      the shutdown status modal.
 *    - Waits for `gps_log_task` to `fflush()` + `fsync()`, write final metadata,
 *      and close both `GPSDATA_*.txt` and `BMEDATA_*.txt`.
 *    - Pauses peripheral tasks, shuts down ADC1, places I2C (GPIO 5/6) and UART
 *      RX (GPIO 7) into High-Z, and drives GPIO 8 LOW (held via `gpio_hold_en`)
 *      to cut power to BME280 and GPS via the IRLD024 MOSFET.
 *    - Unmounts FATFS and latches SD CS (GPIO 10) HIGH so the SD card enters
 *      <100 uA SPI standby.
 *    - Stops HTTP/DNS/Wi-Fi, verifies no magnet is currently stuck on IO2, and
 *      calls `esp_deep_sleep_start()`.
 * ==============================================================================
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include <sys/time.h>

#include "config.h"
#include "gps_parser.h"
#include "sd_logger.h"
#include "web_server.h"
#include "sensor_task.h"

static const char *TAG = "MAIN";

// =================--- GLOBAL RTOS PRIMITIVES ---=================
QueueHandle_t gps_queue = NULL;
SemaphoreHandle_t live_data_mutex = NULL;
gps_msg_t live_gps_data = {0}; 
bool live_is_logging = false;
char live_active_file[64] = ""; 
bool force_new_file_flag = false;

volatile bool web_sleep_requested = false;
volatile bool system_going_to_sleep = false;
volatile bool sd_safe_to_sleep = false;
volatile bool periph_bus_paused = false;

sensor_data_t current_sensor_data = {0};
SemaphoreHandle_t sensor_data_mutex = NULL;

static void configure_wakeup_pin_input(void) {
    gpio_config_t wake_conf = {
        .pin_bit_mask = (1ULL << WAKEUP_REED_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = (WAKEUP_ACTIVE_LEVEL == 0) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = (WAKEUP_ACTIVE_LEVEL == 1) ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&wake_conf);
}

static void arm_io2_and_enter_deep_sleep(void) {
    // Keep internal pull resistor matched to active polarity so open reed switch never floats
    if (WAKEUP_ACTIVE_LEVEL == 0) {
        gpio_pulldown_dis(WAKEUP_REED_PIN);
        gpio_pullup_en(WAKEUP_REED_PIN);
    } else {
        gpio_pullup_dis(WAKEUP_REED_PIN);
        gpio_pulldown_en(WAKEUP_REED_PIN);
    }

    // Hold GPIO 8 LOW (GPS/BME280 OFF) and SD CS HIGH (SD SPI standby) throughout Deep Sleep
    gpio_hold_en(PERIPH_PWR_PIN);
    gpio_deep_sleep_hold_en();

    esp_sleep_gpio_wake_up_mode_t wake_mode =
        (WAKEUP_ACTIVE_LEVEL == 0) ? ESP_GPIO_WAKEUP_GPIO_LOW : ESP_GPIO_WAKEUP_GPIO_HIGH;

    ESP_ERROR_CHECK(esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown((1ULL << WAKEUP_REED_PIN), wake_mode));
    fflush(stdout);
    esp_deep_sleep_start();
}

static void init_active_power_gpios(void) {
    // Release any Deep-Sleep pad holds once wakeup is verified
    gpio_deep_sleep_hold_dis();
    gpio_hold_dis(PERIPH_PWR_PIN);
    gpio_hold_dis(PIN_NUM_CS);

    configure_wakeup_pin_input();

    // Configure GPIO 8 (PERIPH_PWR_PIN) as push-pull output for IRLD024 MOSFET
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << PERIPH_PWR_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&out_conf);
}

extern void gps_prepare_for_sleep(void);

static void power_supervisor_task(void *arg) {
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(100));

        if (web_sleep_requested) {
            ESP_LOGW(TAG, "=== WEB DEEP-SLEEP SEQUENCE INITIATED ===");

            // Step 1: Notify Dashboard & SD Logger
            sd_safe_to_sleep = false;
            system_going_to_sleep = true;

            // Step 2: Wait up to 3 seconds for SD Logger to flush & close active files
            TickType_t wait_start = xTaskGetTickCount();
            while (!sd_safe_to_sleep && (xTaskGetTickCount() - wait_start) < pdMS_TO_TICKS(3000)) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }

            // Step 3: Pause buses, deinit ADC/I2C/UART pins to High-Z, and drive GPIO 8 LOW
            periph_bus_paused = true;
            vTaskDelay(pdMS_TO_TICKS(150));
            sensor_prepare_for_sleep();
            gps_prepare_for_sleep();
            gpio_set_level(PERIPH_PWR_PIN, PERIPH_PWR_OFF_LEVEL);
            ESP_LOGI(TAG, "GPIO 8 set LOW: BME280 and GPS powered down.");

            // Step 4: Unmount FATFS cleanly and hold SD CS HIGH for standby
            unmount_sd_card();

            // Step 5: Keep HTTP server alive ~2s so browser receives sleep confirmation
            vTaskDelay(pdMS_TO_TICKS(2000));
            stop_network_services();

            // Step 6: If magnet is resting on IO2 during shutdown, wait up to 10s for removal
            TickType_t magnet_wait = xTaskGetTickCount();
            while (gpio_get_level(WAKEUP_REED_PIN) == WAKEUP_ACTIVE_LEVEL &&
                   (xTaskGetTickCount() - magnet_wait) < pdMS_TO_TICKS(10000)) {
                ESP_LOGW(TAG, "Magnet currently present on IO2 - remove magnet to complete sleep...");
                vTaskDelay(pdMS_TO_TICKS(250));
            }

            ESP_LOGI(TAG, "Entering Deep Sleep. Hold magnet on IO2 for >= 2s to wake.");
            arm_io2_and_enter_deep_sleep();
        }
    }
}

void app_main(void) {
    uint32_t wakeup_causes = esp_sleep_get_wakeup_causes();
    bool woke_from_gpio = (wakeup_causes & (1ULL << ESP_SLEEP_WAKEUP_GPIO)) != 0;

    // =================--- OPTION 3: TWO-STAGE WAKEUP VERIFICATION ---=================
    // Executed BEFORE turning on GPIO 8 (GPS/BME280), mounting SD, or starting Wi-Fi.
    if (woke_from_gpio) {
        configure_wakeup_pin_input();
        ESP_LOGI(TAG, "IO2 wakeup edge detected. Verifying magnet remains for %d ms...", WAKEUP_HOLD_TIME_MS);

        const int sample_period_ms = 50;
        const int required_samples = WAKEUP_HOLD_TIME_MS / sample_period_ms; // 40 samples = 2.0s
        bool hold_verified = true;

        for (int i = 0; i < required_samples; i++) {
            if (gpio_get_level(WAKEUP_REED_PIN) != WAKEUP_ACTIVE_LEVEL) {
                hold_verified = false;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(sample_period_ms));
        }

        if (!hold_verified) {
            ESP_LOGW(TAG, "Magnet removed before 2s (spurious wakeup rejected). Returning to Deep Sleep...");
            arm_io2_and_enter_deep_sleep();
        }

        ESP_LOGI(TAG, "IO2 2-second hold verified! Transitioning to Active Mode...");
    } else {
        ESP_LOGI(TAG, "Cold Booting NOAA/AOML Dropsonde Logger...");
    }

    // 1. Release holds & enable power to BME280 and GPS via GPIO 8 (IRLD024 MOSFET ON)
    init_active_power_gpios();
    gpio_set_level(PERIPH_PWR_PIN, PERIPH_PWR_ON_LEVEL);
    vTaskDelay(pdMS_TO_TICKS(150)); // Allow power rail & BME280 POR to stabilize

    // 2. Initialize System Clock to Epoch 0 on cold boot (preserve RTC clock across Deep Sleep)
    if (!woke_from_gpio) {
        struct timeval tv = { .tv_sec = 0, .tv_usec = 0 };
        settimeofday(&tv, NULL);
    }

    // 3. Initialize Non-Volatile Storage (NVS)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_flash_init();
    }

    // 4. Create RTOS Primitives & Load Saved Vin Calibration from NVS
    live_data_mutex = xSemaphoreCreateMutex();
    sensor_data_mutex = xSemaphoreCreateMutex();
    gps_queue = xQueueCreate(10, sizeof(gps_msg_t));
    load_vin_calibration_from_nvs();

    // 5. Mount SD Card & Start Wi-Fi / Web Dashboard
    if (init_sd_card() == ESP_OK) {
        cleanup_orphaned_metadata();
    }
    init_wifi_base();
    start_network_services();

    // 6. Spawn FreeRTOS Tasks
    if (gps_queue != NULL && live_data_mutex != NULL && sensor_data_mutex != NULL) {
        xTaskCreate(gps_rx_task, "gps_rx", 4096, NULL, 10, NULL);
        xTaskCreate(power_supervisor_task, "pwr_sup", 4096, NULL, 8, NULL);
        xTaskCreate(gps_log_task, "gps_log", 4096, NULL, 6, NULL);
        xTaskCreate(bme280_task, "bme280", 4096, NULL, 5, NULL);
        xTaskCreate(gps_tail_task, "gps_tail", 8192, NULL, 2, NULL);
    } else {
        ESP_LOGE(TAG, "CRITICAL ERROR: Failed to create FreeRTOS objects!");
    }
}
