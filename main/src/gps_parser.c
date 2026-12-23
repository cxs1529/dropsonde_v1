/**
 * ==============================================================================
 * @file    gps_parser.c
 * @brief   GPS UART communication, NMEA sentence parsing, and RTC clock sync.
 * ==============================================================================
 */

#include "gps_parser.h"
#include "config.h"
#include "minmea.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include <stdio.h>
#include <string.h>
#include <sys/time.h> 
#include <time.h>     
#include <math.h>     

#define BUF_SIZE (1024)

typedef struct {
    float pdop;
    int fix_type;
    int fix_quality;
} gps_state_t;

static gps_state_t current_gps = { .pdop = 0.0, .fix_type = 0, .fix_quality = 0 };

static void convert_coordinate(float raw_coord, char pos_char, char neg_char, int *degrees, float *minutes, char *direction) {
    *direction = raw_coord >= 0 ? pos_char : neg_char;
    float abs_coord = raw_coord < 0 ? -raw_coord : raw_coord;
    *degrees = (int)(abs_coord / 100);
    *minutes = abs_coord - (*degrees * 100);
}

static void handle_gga_sentence(const char *line) {
    struct minmea_sentence_gga frame;
    if (minmea_parse_gga(&frame, line)) {
        current_gps.fix_quality = frame.fix_quality;
    }
}

static void handle_gsa_sentence(const char *line) {
    struct minmea_sentence_gsa frame;
    if (minmea_parse_gsa(&frame, line)) {
        if (frame.pdop.scale != 0) {
            current_gps.pdop = minmea_tofloat(&frame.pdop);
        }
        current_gps.fix_type = frame.fix_type;
    }
}

static void generate_rtc_dummy_message(void) {
    time_t boot_sec = xTaskGetTickCount() * portTICK_PERIOD_MS / 1000;
    struct tm fake_tm; 
    gmtime_r(&boot_sec, &fake_tm);
    
    gps_msg_t msg = {0};
    msg.fix_type = 0; 
    msg.pdop = 0.0;
    msg.lat = 0.0;
    msg.lon = 0.0;
    strcpy(msg.fix_desc, "no fix");
    
    msg.year = 70;
    msg.month = 1;
    msg.day = fake_tm.tm_mday;
    msg.hour = fake_tm.tm_hour;
    msg.min = fake_tm.tm_min;
    msg.sec = fake_tm.tm_sec;
    
    msg.pressure = 0.0;
    msg.temperature = 0.0;
    msg.conductivity = 0.0;

    snprintf(msg.payload, sizeof(msg.payload), 
        "%02d/%02d/%02d  %02d:%02d:%02d  00 00.000000N  000 00.000000E  PDOP: 00.0 FIX TYPE: 0 (no fix)\n"
        "P= %05.0f  T= %05.0f  C= %05.0f",
        msg.month, msg.day, msg.year, msg.hour, msg.min, msg.sec,
        msg.pressure, msg.temperature, msg.conductivity
    );
    
    xQueueSend(gps_queue, &msg, 0);
}

static bool handle_rmc_sentence(const char *line) {
    struct minmea_sentence_rmc frame;
    if (!minmea_parse_rmc(&frame, line)) return false; 
    
    gps_msg_t msg = {0};

    // Synchronize ESP32 internal RTC immediately when valid GPS date/time arrives
    if (frame.date.year > 0) {
        struct tm t = {0};
        t.tm_year = frame.date.year + 100;
        t.tm_mon  = frame.date.month - 1;
        t.tm_mday = frame.date.day;
        t.tm_hour = frame.time.hours;
        t.tm_min  = frame.time.minutes;
        t.tm_sec  = frame.time.seconds;
        
        struct timeval tv = { .tv_sec = mktime(&t), .tv_usec = 0 };
        settimeofday(&tv, NULL);
    }

    int lat_deg = 0, lon_deg = 0;
    float lat_min = 0.0, lon_min = 0.0;
    char lat_dir = 'N', lon_dir = 'E';

    if (frame.valid) {
        msg.year = frame.date.year;
        msg.month = frame.date.month;
        msg.day = frame.date.day;
        msg.hour = frame.time.hours;
        msg.min = frame.time.minutes;
        msg.sec = frame.time.seconds;

        msg.lat = minmea_tocoord(&frame.latitude);
        msg.lon = minmea_tocoord(&frame.longitude);
        if (isnan(msg.lat)) msg.lat = 0.0;
        if (isnan(msg.lon)) msg.lon = 0.0;

        convert_coordinate(minmea_tofloat(&frame.latitude), 'N', 'S', &lat_deg, &lat_min, &lat_dir);
        convert_coordinate(minmea_tofloat(&frame.longitude), 'E', 'W', &lon_deg, &lon_min, &lon_dir);
        
        msg.pdop = current_gps.pdop;
        msg.fix_type = current_gps.fix_type;
        strcpy(msg.fix_desc, current_gps.fix_type == 3 ? "3D fix" : (current_gps.fix_type == 2 ? "2D fix" : "no fix"));
    } else {
        time_t boot_sec = xTaskGetTickCount() * portTICK_PERIOD_MS / 1000;
        struct tm fake_tm; 
        gmtime_r(&boot_sec, &fake_tm);

        msg.year = 70;
        msg.month = 1;
        msg.day = fake_tm.tm_mday;
        msg.hour = fake_tm.tm_hour;
        msg.min = fake_tm.tm_min;
        msg.sec = fake_tm.tm_sec;

        msg.lat = 0.0; 
        msg.lon = 0.0;
        msg.pdop = 0.0;
        msg.fix_type = 0;
        strcpy(msg.fix_desc, "no fix");

        msg.pressure = 0.0;
        msg.temperature = 0.0;
        msg.conductivity = 0.0;
    }

    snprintf(msg.payload, sizeof(msg.payload), 
            "%02d/%02d/%02d  %02d:%02d:%02d  %02d %09.6f%c  %03d %09.6f%c  PDOP: %04.1f FIX TYPE: %d (%s)\n"
            "P= %05.0f  T= %05.0f  C= %05.0f",
            msg.month, msg.day, msg.year, msg.hour, msg.min, msg.sec,
            lat_deg, lat_min, lat_dir, lon_deg, lon_min, lon_dir,
            msg.pdop, msg.fix_type, msg.fix_desc,
            msg.pressure, msg.temperature, msg.conductivity
    );
    
    xQueueSend(gps_queue, &msg, 0); 
    return true; 
}

static bool process_nmea_line(const char *line) {
    if (!minmea_check(line, false)) return false; 
    switch (minmea_sentence_id(line, false)) {
        case MINMEA_SENTENCE_GGA: handle_gga_sentence(line); return false;
        case MINMEA_SENTENCE_GSA: handle_gsa_sentence(line); return false;
        case MINMEA_SENTENCE_RMC: return handle_rmc_sentence(line);
        default: return false; 
    }
}

static void init_gps_uart(void) {
    uart_config_t uart_config = {
        .baud_rate = UART1_BAUD, 
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, 
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, 
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(UART_NUM_1, BUF_SIZE * 2, 0, 0, NULL, 0);
    uart_param_config(UART_NUM_1, &uart_config);
    uart_set_pin(UART_NUM_1, UART_PIN_NO_CHANGE, UART1_RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void gps_prepare_for_sleep(void) {
    // Isolate RXD pin into High-Z (no pull-up / no pull-down) so no current flows
    // when IRLD024 disconnects GPS GND on GPIO 8 LOW.
    gpio_pullup_dis(UART1_RXD_PIN);
    gpio_pulldown_dis(UART1_RXD_PIN);
    gpio_set_direction(UART1_RXD_PIN, GPIO_MODE_DISABLE);
}

void gps_rx_task(void *arg) {
    init_gps_uart();
    uint8_t *data = (uint8_t *) malloc(BUF_SIZE);
    char line_buffer[MAX_LINE_LEN]; 
    int line_len = 0;
    TickType_t last_msg_tick = xTaskGetTickCount();
    
    while (1) {
        if (periph_bus_paused || system_going_to_sleep) {
            line_len = 0;
            vTaskDelay(pdMS_TO_TICKS(100));
            last_msg_tick = xTaskGetTickCount();
            continue;
        }

        int length = uart_read_bytes(UART_NUM_1, data, BUF_SIZE - 1, 100 / portTICK_PERIOD_MS);
        
        for (int i = 0; i < length; i++) {
            char c = (char)data[i];
            if (c == '\n' || c == '\r') {
                if (line_len > 0) {
                    line_buffer[line_len] = '\0'; 
                    if (process_nmea_line(line_buffer)) {
                        last_msg_tick = xTaskGetTickCount();
                    }
                    line_len = 0;                  
                }
            } else {
                if (line_len < MAX_LINE_LEN - 1) line_buffer[line_len++] = c;
            }
        }
        
        if ((xTaskGetTickCount() - last_msg_tick) >= pdMS_TO_TICKS(1000)) {
            generate_rtc_dummy_message();
            last_msg_tick = xTaskGetTickCount();
        }
    }
}
