/**
 * ==============================================================================
 * @file    sd_logger.h
 * @brief   Header interface for SD card FATFS filesystem operations.
 * ==============================================================================
 */
#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include "esp_err.h"

esp_err_t init_sd_card(void);
esp_err_t unmount_sd_card(void);
void cleanup_orphaned_metadata(void);
void gps_log_task(void *arg);
void gps_tail_task(void *arg);

#endif // SD_LOGGER_H
