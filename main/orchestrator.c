// Server orchestrator — serializes ALL server lifecycle operations
// Solves: TOCTOU race in wifi_event_handler, event loop blocking,
//         DNS task restart on error

#include "smart_ap_common.h"

#include <stdbool.h>

#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "esp_timer.h"   /* esp_timer_get_time() for non-blocking DNS backoff */

void server_orchestrator_task(void *pvParameters)
{
    CTX_CHECK();

    ESP_LOGI(TAG, "Server orchestrator task started");

    server_cmd_msg_t msg;
    int dns_error_count = 0;
    int64_t dns_restart_at_us = 0; /* 0 = no pending DNS restart */

    while (1)
    {
        /* Short wait so we can honour the DNS restart deadline and SHUTDOWN
         * without blocking the orchestrator for up to 30 s inside vTaskDelay.
         * Default poll is 200 ms; if a DNS restart is pending we cap the wait
         * at the remaining time so it fires as soon as it is due. */
        TickType_t wait_ticks = pdMS_TO_TICKS(200);
        if (dns_restart_at_us != 0)
        {
            int64_t left_us = dns_restart_at_us - esp_timer_get_time();
            if (left_us <= 0)
                wait_ticks = 0;
            else
            {
                TickType_t left_ticks = pdMS_TO_TICKS((uint32_t)(left_us / 1000));
                if (left_ticks < wait_ticks)
                    wait_ticks = left_ticks ? left_ticks : 1;
            }
        }

        if (xQueueReceive(ctx->server_cmd_queue, &msg, wait_ticks) != pdTRUE)
        {
            if (xEventGroupGetBits(ctx->events) & EVT_SHUTDOWN_BIT)
                goto orch_exit;

            /* Deadline reached for a delayed DNS restart after an error. */
            if (dns_restart_at_us != 0 &&
                esp_timer_get_time() >= dns_restart_at_us)
            {
                dns_restart_at_us = 0;
                if ((xEventGroupGetBits(ctx->events) & EVT_SHUTDOWN_BIT) == 0 &&
                    (xEventGroupGetBits(ctx->events) & EVT_SERVERS_RUNNING_BIT))
                {
                    ESP_LOGI(TAG, "Orchestrator: delayed DNS restart now (error #%d)",
                             dns_error_count);
                    start_dns_server();
                    ESP_LOGI(TAG, "Orchestrator: DNS RESTARTED after error (attempt #%d)",
                             dns_error_count);
                }
            }
            continue;
        }

        switch (msg.cmd)
        {
        case SERVER_CMD_START:
            dns_restart_at_us = 0;
            if (xEventGroupGetBits(ctx->events) & EVT_SERVERS_RUNNING_BIT)
            {
                ESP_LOGD(TAG, "Orchestrator: START ignored (already running)");
                break;
            }
            // Double-check: are there any clients still connected?
            // Handles the race: START queued → client disconnects → STOP queued
            // → STOP processed first (servers not running, ignored) → START
            // processed → would start servers with NO clients connected!
            {
                wifi_sta_list_t sta_list;
                // Bug #4.3 fix: be conservative on error, matching the STOP
                // handler's behavior. Previously, if esp_wifi_ap_get_sta_list()
                // returned an error, the condition was false and servers would
                // start despite not knowing if any client is connected. Now we
                // skip START on error to avoid starting servers blindly.
                esp_err_t sta_ret = esp_wifi_ap_get_sta_list(&sta_list);
                if (sta_ret != ESP_OK)
                {
                    ESP_LOGW(TAG, "Orchestrator: START — sta_list failed (0x%x), skipping to be safe", sta_ret);
                    break;
                }
                if (sta_list.num == 0)
                {
                    ESP_LOGI(TAG, "Orchestrator: START skipped — no clients connected");
                    break;
                }
            }
            start_dns_server();
            // Bug #1.6 fix: start_webserver now returns esp_err_t. If it fails,
            // stop DNS and don't set EVT_SERVERS_RUNNING_BIT — otherwise the
            // system would think servers are running when only DNS is up.
            esp_err_t web_ret = start_webserver();
            if (web_ret != ESP_OK)
            {
                ESP_LOGE(TAG, "Orchestrator: START — webserver failed (0x%x), stopping DNS", web_ret);
                stop_dns_server();
                break;
            }
            xEventGroupSetBits(ctx->events, EVT_SERVERS_RUNNING_BIT);
            dns_error_count = 0; // Reset backoff — fresh connection, clean slate
            ESP_LOGI(TAG, "Orchestrator: servers STARTED (heap free: %u, min: %u)",
                     (unsigned)esp_get_free_heap_size(),
                     (unsigned)esp_get_minimum_free_heap_size());
            break;

        case SERVER_CMD_STOP:
            dns_restart_at_us = 0;
            if (xEventGroupGetBits(ctx->events) & EVT_SERVERS_RUNNING_BIT)
            {
                // Double-check client count to handle the race
                // where a new client connects between the STADISCONNECTED
                // event and this STOP being processed.
                wifi_sta_list_t sta_list;
                esp_err_t ret = esp_wifi_ap_get_sta_list(&sta_list);
                if (ret != ESP_OK)
                {
                    ESP_LOGE(TAG, "Orchestrator: STOP — sta_list failed (0x%x), skipping to be safe", ret);
                    break;
                }
                if (sta_list.num > 0)
                {
                    ESP_LOGI(TAG, "Orchestrator: STOP skipped — %d client(s) still connected", sta_list.num);
                    break;
                }
                xEventGroupClearBits(ctx->events, EVT_SERVERS_RUNNING_BIT);
                stop_dns_server();
                stop_webserver();
                ESP_LOGI(TAG, "Orchestrator: servers STOPPED (heap free: %u, min: %u)",
                         (unsigned)esp_get_free_heap_size(),
                         (unsigned)esp_get_minimum_free_heap_size());
                xEventGroupSetBits(ctx->events, EVT_SERVERS_STOPPED_BIT);
            }
            else
            {
                ESP_LOGD(TAG, "Orchestrator: STOP ignored (not running)");
                xEventGroupSetBits(ctx->events, EVT_SERVERS_STOPPED_BIT);
            }
            break;

        case SERVER_CMD_DNS_ERROR:
            if (xEventGroupGetBits(ctx->events) & EVT_DNS_RUNNING_BIT)
            {
                // Bug #10.2 fix: cap the error counter to prevent theoretical
                // int overflow after ~2 billion increments (not reachable in
                // practice, but cheap to guard). The backoff shift is already
                // capped at 31, so capping the count at 1000 has no effect on
                // backoff behavior.
                if (dns_error_count < 1000)
                    dns_error_count++;

                // Exponential backoff: 1s, 2s, 4s, 8s, 16s, 30s, 30s, ...
                // Prevents CPU/heap thrashing in crash-loop scenarios.
                // Fix: cap shift at 31 to avoid UB — `1U << 32` is undefined
                // behavior for uint32_t (shift count >= type width). Without
                // the cap, after 32 consecutive DNS errors the shift would
                // be UB; on most architectures it wraps to 1, masking the
                // intended backoff. The cap keeps semantics correct and safe.
                uint32_t shift = (dns_error_count - 1);
                if (shift > 31)
                    shift = 31;
                uint32_t delay_sec = 1U << shift;
                if (delay_sec > CONFIG_SMART_AP_DNS_BACKOFF_MAX_SEC)
                    delay_sec = CONFIG_SMART_AP_DNS_BACKOFF_MAX_SEC;

                // Jitter: 0..500ms random offset to avoid thundering herd
                // if multiple devices restart DNS simultaneously
                uint32_t jitter_ms = esp_random() % 500;

                ESP_LOGW(TAG, "Orchestrator: DNS error #%d, restarting in %us (+%ums)...",
                         dns_error_count, delay_sec, jitter_ms);

                stop_dns_server();

                /* Schedule the restart instead of blocking the orchestrator
                 * with vTaskDelay. This keeps SHUTDOWN/STOP/START responsive
                 * while the backoff timer runs. */
                dns_restart_at_us = esp_timer_get_time() +
                    (int64_t)delay_sec * 1000000LL +
                    (int64_t)jitter_ms * 1000LL;
                ESP_LOGI(TAG, "Orchestrator: DNS restart scheduled in %us (+%ums)",
                         delay_sec, jitter_ms);
            }
            else
            {
                dns_restart_at_us = 0;
                ESP_LOGD(TAG, "Orchestrator: DNS error ignored (not supposed to be running)");
            }
            break;

        case SERVER_CMD_SHUTDOWN:
            dns_restart_at_us = 0;
            if (xEventGroupGetBits(ctx->events) & EVT_SERVERS_RUNNING_BIT)
            {
                xEventGroupClearBits(ctx->events, EVT_SERVERS_RUNNING_BIT);
                stop_dns_server();
                stop_webserver();
            }
            ESP_LOGI(TAG, "Orchestrator: shutdown complete, exiting");
            xEventGroupSetBits(ctx->events, EVT_SERVERS_STOPPED_BIT);
            xEventGroupSetBits(ctx->events, EVT_ORCHESTRATOR_DONE_BIT);
            vTaskDelete(NULL);
            return;

        default:
            ESP_LOGW(TAG, "Orchestrator: unknown command %d", msg.cmd);
            break;
        }

        if (xEventGroupGetBits(ctx->events) & EVT_SHUTDOWN_BIT)
            goto orch_exit;
    }

orch_exit:
    if (xEventGroupGetBits(ctx->events) & EVT_SERVERS_RUNNING_BIT)
    {
        xEventGroupClearBits(ctx->events, EVT_SERVERS_RUNNING_BIT);
        stop_dns_server();
        stop_webserver();
    }
    xEventGroupSetBits(ctx->events, EVT_SERVERS_STOPPED_BIT);
    ESP_LOGI(TAG, "Orchestrator task exiting gracefully");
    xEventGroupSetBits(ctx->events, EVT_ORCHESTRATOR_DONE_BIT);
    vTaskDelete(NULL);
}
