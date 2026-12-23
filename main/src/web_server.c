/**
 * ==============================================================================
 * @file    web_server.c
 * @brief   Wi-Fi Access Point, HTTP REST API Handlers, and Sleep Mode Endpoint.
 * ==============================================================================
 */

#include "web_server.h"
#include "dns_server.h"
#include "config.h"
#include "sensor_task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_vfs_fat.h"
#include "ff.h"
#include "driver/gpio.h"
#include <sys/statvfs.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <sys/unistd.h>
#include <sys/stat.h>
#include <dirent.h>
#include <math.h>

#define FLT_INT(x)  ((int)(x))
#define FLT_DEC(x)  (abs((int)((x) * 100.0) % 100))
#define FMT_F       "%d.%02d"
#define VAL_F(x)    FLT_INT(x), FLT_DEC(x)

static const char *TAG = "WEB_SERVER";
static httpd_handle_t web_server_handle = NULL;
extern char force_new_file_note[256];

extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");
extern const uint8_t favicon_ico_start[] asm("_binary_favicon_ico_start");
extern const uint8_t favicon_ico_end[]   asm("_binary_favicon_ico_end");

static esp_err_t send_503_sleeping(httpd_req_t *req) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    httpd_resp_set_hdr(req, "Connection", "close");
    httpd_resp_sendstr(req, "Entering sleep mode");
    return ESP_FAIL;
}

static esp_err_t index_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_set_hdr(req, "Connection", "close");
    size_t idx_len = (size_t)(index_html_end - index_html_start);
    if (idx_len > 0 && index_html_start[idx_len - 1] == '\0') idx_len--;
    httpd_resp_send(req, (const char *)index_html_start, idx_len);
    return ESP_OK; 
}


static esp_err_t calibration_api_get_handler(httpd_req_t *req) {
    if (system_going_to_sleep) { return send_503_sleeping(req); }
    float raw_ema = 0.0f, raw_inst = 0.0f, volt = 0.0f, m = VIN_CAL_DEFAULT_M, b = VIN_CAL_DEFAULT_B;
    if (sensor_data_mutex) {
        xSemaphoreTake(sensor_data_mutex, portMAX_DELAY);
        raw_ema  = current_sensor_data.raw_adc;
        raw_inst = current_sensor_data.raw_adc_inst;
        volt     = current_sensor_data.voltage;
        m        = vin_cal_m;
        b        = vin_cal_b;
        xSemaphoreGive(sensor_data_mutex);
    }

    char json_resp[256];
    snprintf(json_resp, sizeof(json_resp),
             "{\"m\":%.6f,\"b\":%.6f,\"default_m\":%.6f,\"default_b\":%.6f,\"raw_adc\":%.2f,\"raw_adc_inst\":%.2f,\"volt\":%.2f}",
             (double)m, (double)b, (double)VIN_CAL_DEFAULT_M, (double)VIN_CAL_DEFAULT_B,
             (double)raw_ema, (double)raw_inst, (double)volt);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close");
    httpd_resp_send(req, json_resp, strlen(json_resp));
    return ESP_OK;
}

static esp_err_t calibration_api_post_handler(httpd_req_t *req) {
    if (system_going_to_sleep) { return send_503_sleeping(req); }
    httpd_resp_set_hdr(req, "Connection", "close");

    char query[160] = {0};
    char m_str[32] = {0};
    char b_str[32] = {0};

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        httpd_query_key_value(query, "m", m_str, sizeof(m_str));
        httpd_query_key_value(query, "b", b_str, sizeof(b_str));
    }

    // Fallback: also accept form-encoded or simple m=...&b=... in POST body
    if ((m_str[0] == '\0' || b_str[0] == '\0') && req->content_len > 0 && req->content_len < (int)sizeof(query)) {
        int ret = httpd_req_recv(req, query, req->content_len);
        if (ret > 0) {
            query[ret] = '\0';
            httpd_query_key_value(query, "m", m_str, sizeof(m_str));
            httpd_query_key_value(query, "b", b_str, sizeof(b_str));
        }
    }

    if (m_str[0] == '\0' || b_str[0] == '\0') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing m or b parameter");
        return ESP_FAIL;
    }

    char *end_m = NULL;
    char *end_b = NULL;
    float new_m = strtof(m_str, &end_m);
    float new_b = strtof(b_str, &end_b);

    if (end_m == m_str || end_b == b_str || !isfinite(new_m) || !isfinite(new_b) || new_m <= 0.0f || new_m > 1.0f || fabsf(new_b) > 50.0f) {
        ESP_LOGW(TAG, "Rejected invalid calibration values: m='%s', b='%s'", m_str, b_str);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Calibration parameters out of valid physical range");
        return ESP_FAIL;
    }

    if (save_vin_calibration_to_nvs(new_m, new_b) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to persist calibration to NVS");
        return ESP_FAIL;
    }

    char json_resp[128];
    snprintf(json_resp, sizeof(json_resp), "{\"status\":\"saved\",\"m\":%.6f,\"b\":%.6f}", (double)new_m, (double)new_b);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_resp, strlen(json_resp));
    return ESP_OK;
}

static esp_err_t live_api_get_handler(httpd_req_t *req) {
    char json_resp[620]; 
    gps_msg_t local_data; 
    bool local_logging;
    bool local_sleeping = system_going_to_sleep;
    char local_active_file[64];

    xSemaphoreTake(live_data_mutex, portMAX_DELAY);
    memcpy(&local_data, &live_gps_data, sizeof(gps_msg_t));
    local_logging = live_is_logging;
    strncpy(local_active_file, live_active_file, sizeof(local_active_file));
    xSemaphoreGive(live_data_mutex);

    float t = 0, h = 0, p = 0, v = 0, raw_v = 0;
    if (sensor_data_mutex) {
        xSemaphoreTake(sensor_data_mutex, portMAX_DELAY);
        t     = current_sensor_data.temperature;
        h     = current_sensor_data.humidity;
        p     = current_sensor_data.pressure;
        v     = current_sensor_data.voltage;
        raw_v = current_sensor_data.raw_adc;
        xSemaphoreGive(sensor_data_mutex);
    }

    snprintf(json_resp, sizeof(json_resp), 
        "{\"date\":\"%02d/%02d/%02d\",\"time\":\"%02d:%02d:%02d\",\"lat\":\"%.6f\",\"lon\":\"%.6f\",\"pdop\":\"%.1f\",\"fix\":\"%s\",\"logging\":%s,\"sleeping\":%s,\"active_file\":\"%s\",\"temp\":\"%.2f\",\"rh\":\"%.2f\",\"press\":\"%.2f\",\"volt\":\"%.2f\",\"raw_adc\":\"%.2f\"}", 
        local_data.month, local_data.day, local_data.year, local_data.hour, local_data.min, local_data.sec, 
        local_data.lat, local_data.lon, local_data.pdop, local_data.fix_desc,
        local_logging ? "true" : "false",
        local_sleeping ? "true" : "false",
        local_active_file,
        (double)t, (double)h, (double)p, (double)v, (double)raw_v);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close"); 
    httpd_resp_send(req, json_resp, strlen(json_resp));
    return ESP_OK; 
}

/**
 * @brief POST /api/sleep?keyword=sleep
 * Validates the confirmation keyword ("sleep") and initiates Deep Sleep shutdown.
 */
static esp_err_t sleep_post_handler(httpd_req_t *req) {
    char query[128] = {0};
    char keyword[32] = {0};

    httpd_resp_set_hdr(req, "Connection", "close");

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        httpd_query_key_value(query, "keyword", keyword, sizeof(keyword));
    }
    if (keyword[0] == '\0' && req->content_len > 0 && req->content_len < (int)sizeof(keyword)) {
        int ret = httpd_req_recv(req, keyword, req->content_len);
        if (ret > 0) keyword[ret] = '\0';
    }

    char cleaned[32] = {0};
    int w = 0;
    for (int i = 0; keyword[i] != '\0' && w < (int)sizeof(cleaned) - 1; i++) {
        if (!isspace((unsigned char)keyword[i])) {
            cleaned[w++] = (char)tolower((unsigned char)keyword[i]);
        }
    }
    cleaned[w] = '\0';

    if (strcmp(cleaned, "sleep") != 0) {
        ESP_LOGW(TAG, "Rejected /api/sleep request: invalid keyword '%s'", cleaned);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid keyword. Type 'sleep'.");
        return ESP_FAIL;
    }

    ESP_LOGW(TAG, "Sleep keyword verified! Initiating safe Deep Sleep sequence...");
    system_going_to_sleep = true;
    web_sleep_requested = true;

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"sleeping\"}");
    return ESP_OK;
}

static esp_err_t list_get_handler(httpd_req_t *req) {
    if (system_going_to_sleep) {
        return send_503_sleeping(req);
    }

    DIR *dir = opendir(DATA_DIR);
    if (!dir) { httpd_resp_send_500(req); return ESP_FAIL; }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Connection", "close"); 
    httpd_resp_send_chunk(req, "[", 1); 
    
    struct dirent *ent; 
    bool first_item = true; 
    char chunk[1024]; 
    
    while ((ent = readdir(dir)) != NULL) {
        char *ext = strstr(ent->d_name, ".txt");
        if (ext == NULL || strcmp(ext, ".txt") != 0) continue;
        if (strncmp(ent->d_name, "GPSDATA_", 8) != 0) continue;

        struct stat st; 
        char path[300]; 
        snprintf(path, sizeof(path), "%s/%s", DATA_DIR, ent->d_name);
        stat(path, &st);
        
        char meta_path[300];
        char note_path[300];
        int base_len = strlen(ent->d_name) - 4; 
        
        snprintf(meta_path, sizeof(meta_path), "%s/%.*s_meta.txt", META_DIR, base_len, ent->d_name);
        snprintf(note_path, sizeof(note_path), "%s/%.*s_note.txt", META_DIR, base_len, ent->d_name);
        
        long lines = 0; 
        char first_line[64] = "N/A", last_line[64] = "N/A", note_line[256] = "N/A";
        
        float t_min = 0, t_sum = 0, t_max = 0;
        float rh_min = 0, rh_sum = 0, rh_max = 0;
        float p_min = 0, p_sum = 0, p_max = 0;
        float v_min = 0, v_sum = 0, v_max = 0;
        long s_count = 0;
        
        FILE *fm = fopen(meta_path, "r");
        if (fm) {
            char buf[128];
            if (fgets(buf, sizeof(buf), fm)) lines = atol(buf);
            if (fgets(buf, sizeof(buf), fm)) { buf[strcspn(buf, "\r\n")] = 0; strncpy(first_line, buf, 63); }
            if (fgets(buf, sizeof(buf), fm)) { buf[strcspn(buf, "\r\n")] = 0; strncpy(last_line, buf, 63); }
            
            if (fgets(buf, sizeof(buf), fm)) sscanf(buf, "%f,%f,%f,%ld", &t_min, &t_sum, &t_max, &s_count);
            if (fgets(buf, sizeof(buf), fm)) sscanf(buf, "%f,%f,%f", &rh_min, &rh_sum, &rh_max);
            if (fgets(buf, sizeof(buf), fm)) sscanf(buf, "%f,%f,%f", &p_min, &p_sum, &p_max);
            if (fgets(buf, sizeof(buf), fm)) sscanf(buf, "%f,%f,%f", &v_min, &v_sum, &v_max);
            fclose(fm);
        }

        FILE *fn = fopen(note_path, "r");
        if (fn) {
            char buf[256];
            if (fgets(buf, sizeof(buf), fn)) { buf[strcspn(buf, "\r\n")] = 0; strncpy(note_line, buf, 255); }
            fclose(fn);
        }
        
        float t_avg = (s_count > 0) ? (t_sum / s_count) : 0;
        float rh_avg = (s_count > 0) ? (rh_sum / s_count) : 0;
        float p_avg = (s_count > 0) ? (p_sum / s_count) : 0;
        float v_avg = (s_count > 0) ? (v_sum / s_count) : 0;
        
        if(s_count == 0) { 
            t_min = 0; t_max = 0; 
            rh_min = 0; rh_max = 0; 
            p_min = 0; p_max = 0; 
            v_min = 0; v_max = 0;
        }

        snprintf(chunk, sizeof(chunk), 
            "%s{\"name\":\"%s\",\"size\":%ld,\"lines\":%ld,\"first\":\"%s\",\"last\":\"%s\",\"note\":\"%s\","
            "\"t_stats\":["FMT_F","FMT_F","FMT_F"],\"rh_stats\":["FMT_F","FMT_F","FMT_F"],\"p_stats\":["FMT_F","FMT_F","FMT_F"],\"v_stats\":["FMT_F","FMT_F","FMT_F"]}", 
            first_item ? "" : ",", ent->d_name, (long)st.st_size, lines, first_line, last_line, note_line,
            VAL_F(t_min), VAL_F(t_avg), VAL_F(t_max), 
            VAL_F(rh_min), VAL_F(rh_avg), VAL_F(rh_max), 
            VAL_F(p_min), VAL_F(p_avg), VAL_F(p_max), 
            VAL_F(v_min), VAL_F(v_avg), VAL_F(v_max));
            
        httpd_resp_send_chunk(req, chunk, strlen(chunk));
        first_item = false;
    }
    
    closedir(dir);
    httpd_resp_send_chunk(req, "]", 1);
    httpd_resp_send_chunk(req, NULL, 0); 
    return ESP_OK;
}

static esp_err_t download_get_handler(httpd_req_t *req) {
    if (system_going_to_sleep) { return send_503_sleeping(req); }
    char filepath[256]; 
    char filename[128];
    
    if (httpd_req_get_url_query_str(req, filename, sizeof(filename)) != ESP_OK ||
        httpd_query_key_value(filename, "file", filename, sizeof(filename)) != ESP_OK) {
        httpd_resp_send_404(req); 
        return ESP_FAIL;
    }

    snprintf(filepath, sizeof(filepath), "%s/%s", DATA_DIR, filename);
    FILE *fd = fopen(filepath, "r");
    if (!fd) { 
        httpd_resp_send_404(req); 
        return ESP_FAIL; 
    }

    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Connection", "close");

    char header_val[160];
    snprintf(header_val, sizeof(header_val), "attachment; filename=\"%s\"", filename);
    httpd_resp_set_hdr(req, "Content-Disposition", header_val);

    char chunk[1024]; 
    size_t chunksize;
    do {
        chunksize = fread(chunk, 1, sizeof(chunk), fd);
        if (chunksize > 0) {
            httpd_resp_send_chunk(req, chunk, chunksize);
        }
    } while (chunksize != 0);

    fclose(fd);
    httpd_resp_send_chunk(req, NULL, 0); 
    return ESP_OK;
}

static esp_err_t view_get_handler(httpd_req_t *req) {
    if (system_going_to_sleep) { return send_503_sleeping(req); }
    char filepath[256]; char filename[128];
    if (httpd_req_get_url_query_str(req, filename, sizeof(filename)) != ESP_OK ||
        httpd_query_key_value(filename, "file", filename, sizeof(filename)) != ESP_OK) {
        httpd_resp_send_404(req); return ESP_FAIL;
    }
    snprintf(filepath, sizeof(filepath), "%s/%s", DATA_DIR, filename);
    FILE *fd = fopen(filepath, "r");
    if (!fd) { httpd_resp_send_404(req); return ESP_FAIL; }

    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Connection", "close");
    char chunk[1024]; size_t chunksize;
    do {
        chunksize = fread(chunk, 1, sizeof(chunk), fd);
        if (chunksize > 0) httpd_resp_send_chunk(req, chunk, chunksize);
    } while (chunksize != 0);
    fclose(fd);
    httpd_resp_send_chunk(req, NULL, 0); 
    return ESP_OK;
}

static esp_err_t manage_post_handler(httpd_req_t *req) {
    if (system_going_to_sleep) { return send_503_sleeping(req); }
    char query[512]; 
    char action[32], file[64], path[128];
    
    httpd_resp_set_hdr(req, "Connection", "close");

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) return ESP_FAIL;
    httpd_query_key_value(query, "action", action, sizeof(action));

    if (strcmp(action, "new_file") == 0) {
        char url_decoded_note[256] = "N/A";
        char raw_note[256] = "";
        
        if (httpd_query_key_value(query, "note", raw_note, sizeof(raw_note)) == ESP_OK) {
            int r = 0, w = 0;
            while(raw_note[r] != '\0' && w < 255) {
                if (raw_note[r] == '%' && raw_note[r+1] != '\0' && raw_note[r+2] != '\0') {
                    int val;
                    if (sscanf(&raw_note[r+1], "%2x", &val) == 1) {
                        url_decoded_note[w++] = (char)val;
                        r += 3;
                    } else {
                        url_decoded_note[w++] = raw_note[r++];
                    }
                } else if (raw_note[r] == '+') {
                    url_decoded_note[w++] = ' ';
                    r++;
                } else {
                    url_decoded_note[w++] = raw_note[r++];
                }
            }
            url_decoded_note[w] = '\0';
        }

        xSemaphoreTake(live_data_mutex, portMAX_DELAY);
        strncpy(force_new_file_note, url_decoded_note, sizeof(force_new_file_note) - 1);
        force_new_file_note[255] = '\0'; 
        force_new_file_flag = true; 
        xSemaphoreGive(live_data_mutex);
        
        httpd_resp_sendstr(req, "OK");
        return ESP_OK;
    }

    if (strcmp(action, "delete") == 0) {
        httpd_query_key_value(query, "file", file, sizeof(file));

        xSemaphoreTake(live_data_mutex, portMAX_DELAY);
        bool is_protected = (strcmp(file, live_active_file) == 0);
        xSemaphoreGive(live_data_mutex);

        if (is_protected) {
            ESP_LOGW(TAG, "Rejected attempt to delete ACTIVE file: %s", file);
            httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Cannot delete active file.");
            return ESP_FAIL;
        }

        snprintf(path, sizeof(path), "%s/%s", DATA_DIR, file);
        
        char meta_path[128];
        char note_path[128];
        int base_len = strlen(file) - 4; 
        
        snprintf(meta_path, sizeof(meta_path), "%s/%.*s_meta.txt", META_DIR, base_len, file);
        snprintf(note_path, sizeof(note_path), "%s/%.*s_note.txt", META_DIR, base_len, file);

        unlink(path);
        unlink(meta_path);
        unlink(note_path);
        
        char base_timestamp[32] = {0};
        sscanf(file, "GPSDATA_%[^.]", base_timestamp);
        char bme_file[64];
        snprintf(bme_file, sizeof(bme_file), "BMEDATA_%s.txt", base_timestamp);
        char bme_path[128];
        snprintf(bme_path, sizeof(bme_path), "%s/%s", DATA_DIR, bme_file);
        unlink(bme_path);

        ESP_LOGI(TAG, "[WEB SERVER DELETE] Deleted %s and associated files", file);
    }
    
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

static esp_err_t captive_portal_catch_all_handler(httpd_req_t *req) {
    if (req->method == HTTP_POST && req->content_len > 0) {
        char buf[256];
        int remaining = req->content_len;
        while (remaining > 0) {
            int to_recv = remaining < sizeof(buf) ? remaining : sizeof(buf);
            if (httpd_req_recv(req, buf, to_recv) <= 0) break;
            remaining -= to_recv;
        }
    }
    
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "http://aomldropsonde.com/");
    httpd_resp_set_hdr(req, "Connection", "close"); 
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

void init_wifi_base(void) {
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI_AP_SSID, 
            .ssid_len = strlen(WIFI_AP_SSID),
            .channel = 1, 
            .password = WIFI_AP_PASS,
            .max_connection = MAX_STA_CONN, 
            .authmode = WIFI_AUTH_WPA_WPA2_PSK
        },
    };
    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &wifi_config);
}

static esp_err_t map_asset_get_handler(httpd_req_t *req) {
    if (system_going_to_sleep) { return send_503_sleeping(req); }
    char filepath[256]; char filename[128];
    if (httpd_req_get_url_query_str(req, filename, sizeof(filename)) != ESP_OK ||
        httpd_query_key_value(filename, "file", filename, sizeof(filename)) != ESP_OK) {
        httpd_resp_send_404(req); return ESP_FAIL;
    }

    snprintf(filepath, sizeof(filepath), "%s/.WEB/%s", MOUNT_POINT, filename);
    FILE *fd = fopen(filepath, "r");
    if (!fd) { httpd_resp_send_404(req); return ESP_FAIL; }

    if (strstr(filename, ".css")) httpd_resp_set_type(req, "text/css");
    else if (strstr(filename, ".js")) httpd_resp_set_type(req, "application/javascript");
    else if (strstr(filename, ".geojson") || strstr(filename, ".json") || strstr(filename, ".csv")) {
        httpd_resp_set_type(req, "text/plain");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    }
    else if (strstr(filename, ".html")) httpd_resp_set_type(req, "text/html");
    else httpd_resp_set_type(req, "text/plain");

    if (strstr(filename, ".html") != NULL) {
        httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    } else if (strstr(filename, ".csv") == NULL && strstr(filename, ".json") == NULL && strstr(filename, ".geojson") == NULL) {
        httpd_resp_set_hdr(req, "Cache-Control", "public, max-age=172800");
    }
    
    httpd_resp_set_hdr(req, "Connection", "close");

    char chunk[1024]; size_t chunksize;
    do {
        chunksize = fread(chunk, 1, sizeof(chunk), fd);
        if (chunksize > 0) httpd_resp_send_chunk(req, chunk, chunksize);
    } while (chunksize != 0);
    fclose(fd);
    
    httpd_resp_send_chunk(req, NULL, 0); 
    return ESP_OK;
}

static esp_err_t favicon_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "image/x-icon");
    httpd_resp_set_hdr(req, "Cache-Control", "public, max-age=172800");
    httpd_resp_set_hdr(req, "Connection", "close");
    const size_t favicon_size = (favicon_ico_end - favicon_ico_start);
    httpd_resp_send(req, (const char *)favicon_ico_start, favicon_size);
    return ESP_OK;
}

static esp_err_t storage_api_get_handler(httpd_req_t *req) {
    if (system_going_to_sleep) { return send_503_sleeping(req); }
    FATFS *fs = NULL;
    DWORD fre_clust = 0;

    FRESULT res = f_getfree("0:", &fre_clust, &fs);
    if (res != FR_OK || fs == NULL) {
        res = f_getfree("", &fre_clust, &fs);
    }

    uint64_t total_bytes = 0, free_bytes = 0, used_bytes = 0;

    if (res == FR_OK && fs != NULL) {
        uint64_t tot_sect = (uint64_t)(fs->n_fatent - 2) * fs->csize;
        uint64_t fre_sect = (uint64_t)fre_clust * fs->csize;
#if FF_MAX_SS != FF_MIN_SS
        uint64_t sector_size = fs->ssize;
#else
        uint64_t sector_size = 512;
#endif
        total_bytes = tot_sect * sector_size;
        free_bytes  = fre_sect * sector_size;
        used_bytes  = (total_bytes > free_bytes) ? (total_bytes - free_bytes) : 0;
    }

    char json_response[128];
    snprintf(json_response, sizeof(json_response), 
             "{\"total\":%llu,\"used\":%llu,\"free\":%llu}", 
             (unsigned long long)total_bytes, 
             (unsigned long long)used_bytes, 
             (unsigned long long)free_bytes);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Connection", "close"); 
    httpd_resp_send(req, json_response, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t upload_targets_post_handler(httpd_req_t *req) {
    if (system_going_to_sleep) { return send_503_sleeping(req); }
    char filepath[128];
    snprintf(filepath, sizeof(filepath), "%s/.WEB/targets.csv", MOUNT_POINT);
    httpd_resp_set_hdr(req, "Connection", "close");
    
    FILE *fd = fopen(filepath, "w");
    if (!fd) {
        ESP_LOGE(TAG, "Failed to open targets file for writing");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "File open failed");
        return ESP_FAIL;
    }

    char buf[1024];
    int received;
    int remaining = req->content_len;

    while (remaining > 0) {
        int to_recv = (remaining < sizeof(buf)) ? remaining : sizeof(buf);
        if ((received = httpd_req_recv(req, buf, to_recv)) <= 0) {
            if (received == HTTPD_SOCK_ERR_TIMEOUT) continue;
            fclose(fd);
            unlink(filepath); 
            return ESP_FAIL;
        }
        fwrite(buf, 1, received, fd);
        remaining -= received;
    }
    
    fclose(fd);
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

static void start_webserver(void) {
    if (web_server_handle != NULL) return;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.uri_match_fn = httpd_uri_match_wildcard;
    config.max_req_hdr_len = 2048;
    config.lru_purge_enable = true;
    config.max_uri_handlers = 16; 
    config.stack_size = 8192;
    config.max_open_sockets = 7;
    config.recv_wait_timeout = 2;
    config.send_wait_timeout = 2;
    config.keep_alive_enable = false;

    if (httpd_start(&web_server_handle, &config) == ESP_OK) {
        httpd_uri_t index_uri = { .uri = "/", .method = HTTP_GET, .handler = index_get_handler };
        httpd_uri_t live_uri  = { .uri = "/api/live", .method = HTTP_GET, .handler = live_api_get_handler };
        httpd_uri_t sleep_uri = { .uri = "/api/sleep*", .method = HTTP_POST, .handler = sleep_post_handler };
        httpd_uri_t list_uri  = { .uri = "/api/list", .method = HTTP_GET, .handler = list_get_handler };
        httpd_uri_t dl_uri    = { .uri = "/download*", .method = HTTP_GET, .handler = download_get_handler };
        httpd_uri_t view_uri  = { .uri = "/view*", .method = HTTP_GET, .handler = view_get_handler };
        httpd_uri_t mng_uri   = { .uri = "/api/manage*", .method = HTTP_POST, .handler = manage_post_handler };
        httpd_uri_t map_asset_uri = { .uri = "/map_asset*", .method = HTTP_GET, .handler = map_asset_get_handler };
        httpd_uri_t favicon_uri = { .uri = "/favicon.ico", .method = HTTP_GET, .handler = favicon_get_handler };
        httpd_uri_t storage_uri = { .uri = "/api/storage", .method = HTTP_GET, .handler = storage_api_get_handler };
        httpd_uri_t upload_targets_uri = { .uri = "/api/upload_targets", .method = HTTP_POST, .handler = upload_targets_post_handler };
        httpd_uri_t cal_get_uri        = { .uri = "/api/calibration", .method = HTTP_GET, .handler = calibration_api_get_handler };
        httpd_uri_t cal_post_uri       = { .uri = "/api/calibration*", .method = HTTP_POST, .handler = calibration_api_post_handler };
        
        httpd_register_uri_handler(web_server_handle, &index_uri);
        httpd_register_uri_handler(web_server_handle, &live_uri);
        httpd_register_uri_handler(web_server_handle, &sleep_uri);
        httpd_register_uri_handler(web_server_handle, &list_uri);
        httpd_register_uri_handler(web_server_handle, &dl_uri);
        httpd_register_uri_handler(web_server_handle, &view_uri);
        httpd_register_uri_handler(web_server_handle, &mng_uri);
        httpd_register_uri_handler(web_server_handle, &map_asset_uri);
        httpd_register_uri_handler(web_server_handle, &favicon_uri);
        httpd_register_uri_handler(web_server_handle, &storage_uri);
        httpd_register_uri_handler(web_server_handle, &upload_targets_uri);
        httpd_register_uri_handler(web_server_handle, &cal_get_uri);
        httpd_register_uri_handler(web_server_handle, &cal_post_uri);
        
        httpd_uri_t catch_all_get = { .uri = "/*", .method = HTTP_GET, .handler = captive_portal_catch_all_handler };
        httpd_uri_t catch_all_post = { .uri = "/*", .method = HTTP_POST, .handler = captive_portal_catch_all_handler };
        httpd_register_uri_handler(web_server_handle, &catch_all_get);
        httpd_register_uri_handler(web_server_handle, &catch_all_post);
    }
}

void start_network_services(void) {
    esp_wifi_start();
    start_webserver();
    start_dns_server();

    printf("\n======================================================================\n");
    printf("  NOAA DASHBOARD ACTIVE\n");
    printf("  1. Connect your device to Wi-Fi Network : %s\n", WIFI_AP_SSID);
    printf("  2. Open any web browser and navigate to : http://aomldropsonde.com\n");
    printf("======================================================================\n\n");
}

void stop_network_services(void) {
    if (web_server_handle != NULL) {
        httpd_stop(web_server_handle);
        web_server_handle = NULL;
    }
    stop_dns_server();
    esp_wifi_stop();
    ESP_LOGI(TAG, "Wi-Fi AP, HTTP Server, and DNS Server stopped.");
}
