/**
 * ==============================================================================
 * @file    web_server.h
 * @brief   Header interface for Wi-Fi Access Point, HTTP REST API, and Sleep Mode.
 * 
 * @details
 * Declares initialization and lifecycle controls for the ESP32-C3 SoftAP,
 * Captive DNS server, HTTP REST endpoints (including `POST /api/sleep` keyword
 * validation and HTTP 503 shutdown guards), and SD-backed static assets.
 * 
 * FUNCTIONS SUMMARY:
 * - init_wifi_base(): Initializes TCP/IP stack, event loop, and Wi-Fi AP config.
 * - start_network_services(): Starts Wi-Fi AP, HTTP server, and DNS server.
 * - stop_network_services(): Stops HTTP server, DNS server, and Wi-Fi radio.
 * ==============================================================================
 */

#ifndef WEB_SERVER_H
#define WEB_SERVER_H

void init_wifi_base(void);
void start_network_services(void);
void stop_network_services(void);

#endif // WEB_SERVER_H
