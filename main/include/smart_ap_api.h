#ifndef SMART_AP_API_H
#define SMART_AP_API_H

// ============================================================================
// PUBLIC FUNCTION PROTOTYPES
// Grouped by module — minimal includes for type resolution.
// ============================================================================

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_event.h"
// Bug #9.2 fix: this header declares beep_handler(httpd_req_t *) and
// wifi_event_handler, but httpd_req_t requires esp_http_server.h. Previously
// it only worked because smart_ap_common.h included smart_ap_types.h first,
// which pulls in esp_http_server.h. Include it explicitly so this header
// is self-contained.
#include "esp_http_server.h"

// --- buzzer.c ---
void buzzer_off(void);
void buzzer_on(void);
void buzzer_gpio_init(void);
void beep_task(void *pvParameters);
esp_err_t beep_handler(httpd_req_t *req);

// --- dns_server.c ---
void dns_server_task(void *pvParameters);
void start_dns_server(void);
void stop_dns_server(void);

// --- web_server.c ---
// Bug #1.6 fix: start_webserver now returns esp_err_t so the caller
// (orchestrator) can detect a failed httpd_start and avoid setting
// EVT_SERVERS_RUNNING_BIT when the HTTP server is not actually running.
esp_err_t start_webserver(void);
void stop_webserver(void);

// --- orchestrator.c ---
void server_orchestrator_task(void *pvParameters);

// --- power_mgmt.c ---
#ifdef CONFIG_SMART_AP_BATTERY_CONTROL_ENABLED
uint32_t get_battery_voltage(void);
void battery_monitor_task(void *pvParameters);
void enter_deep_sleep(uint64_t time_us);
#endif
bool free_proc(void);
void reset_timer_task(void *pvParameters);

// --- wifi_ap.c ---
void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data);
uint8_t find_best_channel(void);
void smart_ap_task(void *pvParameters);

// --- storage.c ---
esp_err_t storage_init(void);
void storage_deinit(void);
bool storage_is_spiffs_mounted(void);
bool storage_is_sd_mounted(void);
const char *storage_get_captive_path(void);
const char *storage_get_primary_path(void);
const char *storage_get_secondary_path(void);

#endif // SMART_AP_API_H
