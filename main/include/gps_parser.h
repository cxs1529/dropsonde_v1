/**
 * ==============================================================================
 * @file    gps_parser.h
 * @brief   Header interface for the GPS UART driver and NMEA sentence parser.
 * ==============================================================================
 */
#ifndef GPS_PARSER_H
#define GPS_PARSER_H

void gps_rx_task(void *arg);
void gps_prepare_for_sleep(void);

#endif // GPS_PARSER_H
