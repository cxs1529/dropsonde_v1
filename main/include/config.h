/**
 * ==============================================================================
 * @file    config.h
 * @brief   Global hardware configurations, pin definitions, and shared RTOS handles.
 * 
 * @details
 * Centralizes hardware mapping for the SparkFun Pro Micro ESP32-C3:
 * - IO2 (GPIO 2): RTC Deep-Sleep Wakeup via Reed Switch with 2-second two-stage
 *   software hold verification (Option 3) + passive RC noise filter (Option 1).
 * - GPIO 8: Controls IRLD024 low-side MOSFET to supply power to BME280 and GPS.
 * - GPIO 4 (A4 / ADC1_CH4): Reads Vin (average of 50 consecutive raw ADC readings
 *   passed through EMA filter, then converted to Volts via linear calibration
 *   Vin = m * rawADC + b, persisted in NVS flash).
 * - GPIO 10: SD Card SPI Chip Select (remapped from GPIO 4 to free ADC1_CH4).
 * ==============================================================================
 */
#ifndef CONFIG_H
#define CONFIG_H

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_adc/adc_oneshot.h"
#include <stdbool.h>

// =================--- HARDWARE PIN MAP ---=================

/**
 * Reed Switch Deep-Sleep Wakeup (Option 3 Two-Stage Verification on IO2):
 * - Connect 100 kOhm pull-up from 3.3V to Reed Switch node, Normally-Open Reed Switch
 *   to GND, 1 kOhm series resistor to GPIO 2, and 100 nF ceramic cap from GPIO 2 to GND.
 * - Closing Reed Switch pulls IO2 LOW (WAKEUP_ACTIVE_LEVEL = 0).
 * - Magnet must remain present continuously for WAKEUP_HOLD_TIME_MS (2000 ms) on wakeup,
 *   otherwise the ESP32-C3 aborts boot and immediately returns to Deep Sleep.
 */
#define WAKEUP_REED_PIN         (GPIO_NUM_2)  ///< RTC Deep-Sleep Wakeup Pin (IO2 / Pin A2)
#define WAKEUP_ACTIVE_LEVEL     (0)           ///< 0 = Active-LOW (Reed switch to GND + pull-up to 3.3V)
#define WAKEUP_HOLD_TIME_MS     (2000)        ///< 2-second continuous magnet hold required to confirm wakeup

/**
 * Peripheral Power Control (IRLD024 Low-Side MOSFET):
 * - Gate -> GPIO 8 (with 100 kOhm pull-down resistor to System GND)
 * - Source -> System GND
 * - Drain -> Common GND of GPS and BME280 modules
 */
#define PERIPH_PWR_PIN          (GPIO_NUM_7)  ///< Controls power to BME280 & GPS modules
#define PERIPH_PWR_ON_LEVEL     (1)           ///< GPIO 7 HIGH = MOSFET ON (BME280 + GPS Powered)
#define PERIPH_PWR_OFF_LEVEL    (0)           ///< GPIO 7 LOW  = MOSFET OFF (BME280 + GPS Disabled)

/**
 * Vin Analog-to-Digital Converter (ADC1) & Linear Calibration Defaults:
 * - Uses GPIO 4 (Pin A4 on SparkFun Pro Micro ESP32-C3 = ADC1_CH4).
 * - Records the average of 50 consecutive raw 12-bit readings (0 - 4095) per 1Hz cycle.
 * - Linear calibration: Vin = (m * rawADC) + b, stored in NVS namespace "vin_cal".
 */
#define VIN_ADC_UNIT            (ADC_UNIT_1)
#define VIN_ADC_CHANNEL         (ADC_CHANNEL_4)    ///< Maps to GPIO 4 on ESP32-C3
#define VIN_ADC_ATTEN           (ADC_ATTEN_DB_12)  ///< Full-scale input range (~0V to ~2.5V linear, 3.3V max)
#define VIN_ADC_SAMPLES         (50)               ///< Consecutive readings averaged per BME280 cycle

#define VIN_CAL_DEFAULT_M       (0.0028f)          ///< Default calibration slope m (V / count)
#define VIN_CAL_DEFAULT_B       (0.1522f)          ///< Default calibration intercept b (V)
#define VIN_CAL_NVS_NAMESPACE   "vin_cal"          ///< NVS namespace for storing calibrated m & b

/**
 * GPS UART Pins: Routed via the ESP32-C3 GPIO Matrix.
 */
#define UART1_RXD_PIN   (GPIO_NUM_8)          ///< ESP32 RX <- Connects to GPS Module TX
#define UART1_TXD_PIN   (UART_PIN_NO_CHANGE)  ///< Unused (GPS module is transmit-only)
#define UART1_BAUD      (9600)                ///< Standard NMEA 0183 baud rate

/**
 * SD Card SPI Bus Pins:
 * Note: CS is assigned to GPIO 10 so GPIO 4 (ADC1_CH4) is dedicated to Vin ADC readings.
 */
#define PIN_NUM_CLK     (GPIO_NUM_0)  ///< SPI Clock (SCK)
#define PIN_NUM_MOSI    (GPIO_NUM_1)  ///< Master Out Slave In (DI)
#define PIN_NUM_MISO    (GPIO_NUM_3)  ///< Master In Slave Out (DO)
#define PIN_NUM_CS      (GPIO_NUM_10) ///< Chip Select (SS) - Moved from GPIO 4 to free ADC1_CH4

/**
 * Environmental Sensor I2C Bus Pins:
 */
#define I2C_SDA_PIN     (GPIO_NUM_5)  ///< I2C Data Line (SDA) for BME280/BMP280
#define I2C_SCL_PIN     (GPIO_NUM_6)  ///< I2C Clock Line (SCL) for BME280/BMP280

// =================--- NETWORK CONFIGURATION ---=================
#define WIFI_AP_SSID    "DROPSONDE_WIFI"   ///< SSID broadcast by the ESP32 Access Point
#define WIFI_AP_PASS    "dropsonde"        ///< WPA2 Password for the Access Point
#define MAX_STA_CONN    4                  ///< Max simultaneous clients allowed

// =================--- FILE SYSTEM PATHS ---=================
#define MOUNT_POINT     "/sdcard"            ///< Virtual root mount for FATFS
#define DATA_DIR        MOUNT_POINT "/DATA"  ///< Target directory for GPSDATA and BMEDATA logs
#define META_DIR        MOUNT_POINT "/.META" ///< Hidden folder for system cache and notes
#define MAX_LINE_LEN    (256)                ///< Maximum character buffer size for two-line payloads

// =================--- SENSOR FILTER & CALIBRATION CONFIG ---=================
extern float ema_alpha_temp;
extern float ema_alpha_rh;
extern float ema_alpha_press;
extern float ema_alpha_volt;

extern float vin_cal_m;                    ///< Active linear calibration slope m in Vin = m*rawADC + b
extern float vin_cal_b;                    ///< Active linear calibration offset b in Vin = m*rawADC + b

/**
 * @brief Discrete GPS telemetry message passed across FreeRTOS task boundaries.
 */
typedef struct {
    int year, month, day;
    int hour, min, sec;
    float lat, lon;
    float pdop;
    int fix_type;
    char fix_desc[16];
    float pressure;
    float temperature;
    float conductivity;
    char payload[MAX_LINE_LEN];
} gps_msg_t;

/**
 * @brief Real-time struct holding the latest I2C sensor & Vin ADC acquisitions.
 * Protected by `sensor_data_mutex`.
 */
typedef struct {
    float temperature;         ///< Ambient temperature in Celsius (*C)
    float humidity;            ///< Relative Humidity in percentage (%)
    float pressure;            ///< Barometric pressure in hectoPascals / mbar
    float voltage;             ///< Calibrated input voltage in Volts (Vin = m * raw_adc + b)
    float raw_adc;             ///< EMA-filtered 50-sample average raw ADC count (0 - 4095)
    float raw_adc_inst;        ///< Latest un-smoothed 50-sample average raw ADC count (0 - 4095)
} sensor_data_t;

// =================--- EXTERN DECLARATIONS ---=================
extern QueueHandle_t gps_queue;
extern SemaphoreHandle_t live_data_mutex;
extern gps_msg_t live_gps_data;
extern bool live_is_logging;
extern char live_active_file[64];
extern bool force_new_file_flag;

extern volatile bool web_sleep_requested;   ///< Asserted by POST /api/sleep after keyword "sleep"
extern volatile bool system_going_to_sleep; ///< Broadcasts shutdown transition to tasks & Web UI
extern volatile bool sd_safe_to_sleep;      ///< Set true once SD logger flushes and closes all files
extern volatile bool periph_bus_paused;     ///< Halts UART/I2C/ADC transactions prior to power-down

extern sensor_data_t current_sensor_data;
extern SemaphoreHandle_t sensor_data_mutex;

#endif // CONFIG_H
