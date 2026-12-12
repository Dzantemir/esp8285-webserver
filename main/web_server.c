// Web server module — MODERN STYLE using the local esp_http_server component.
//
// Architecture: single HTTP_ANY /* handler — one entry point for ALL requests.
//   - GET  + valid file path  → serve file from SPIFFS / SD
//   - GET  + captive detect   → 302 redirect to /
//   - GET  + captive page     → index.html
//   - HEAD + any path         → 200 OK, no body, Connection: close
//                               (phone connectivity check — MUST NOT redirect,
//                                otherwise phone loops HEAD → 302 → HEAD → 302)
//   - POST /beep              → beep_handler (delegate)
//   - POST anything else      → drain body + 302 close
//   - PUT/DELETE/PATCH etc.   → drain body + 302 close
//
// CRITICAL: All handlers return ESP_FAIL to force IMMEDIATE socket closure.
// The framework uses the handler's return value to decide socket fate:
//   ESP_OK  → socket stays open for keep-alive (waits for next request)
//   ESP_FAIL → httpd_sess_delete() → close(fd) → socket freed instantly
// We set Connection: close in every response, but the framework does NOT
// interpret that header — it only looks at the return value. With ESP_OK,
// sockets stay open until recv timeout (5 sec), which causes exhaustion
// when the phone floods 60+ HEAD/POST requests in 3 seconds.
//
// SO_LINGER is DISABLED to prevent close() from blocking the single-threaded
// server for up to 2 seconds per socket. Without linger, close() returns
// immediately and the OS handles FIN delivery in the background.
//
// Parse error handlers (400,408,411,413,414,431) return ESP_FAIL without
// sending a response — the socket may be in a bad state after parse failure,
// so trying to send a response is risky and pointless for malformed requests.
//
// Side effect: framework logs "uri handler execution failed" for every
// request because we return ESP_FAIL. This is cosmetic, not a real error.
//
// Idempotent: repeated calls to stop_webserver are safe (web_server==NULL check)
// Supports: SPIFFS only, SD only, SPIFFS + SD (dual mode)
// In dual mode: captive portal from SPIFFS, media files from SD,
//               SD takes priority for duplicate file names.

#include "smart_ap_common.h"

#include <string.h>
#include <stdlib.h>
#include <limits.h>
#include <stdbool.h>
#include <errno.h>

#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_http_server.h"

// ============================================================================
// MIME TYPES
// ============================================================================

static const char *get_mime_type(const char *filepath)
{
    const char *ext = strrchr(filepath, '.');
    if (!ext || ext[1] == '\0')
        return "text/plain";

    switch (ext[1])
    {
    case 'a':
        if (strcmp(ext, ".apk") == 0) return "application/vnd.android.package-archive";
        if (strcmp(ext, ".avi") == 0) return "video/x-msvideo";
        if (strcmp(ext, ".aac") == 0) return "audio/aac";
        if (strcmp(ext, ".amr") == 0) return "audio/amr";
        break;
    case 'b':
        if (strcmp(ext, ".bin") == 0) return "application/octet-stream";
        if (strcmp(ext, ".bmp") == 0) return "image/bmp";
        if (strcmp(ext, ".bz2") == 0) return "application/x-bzip2";
        break;
    case 'c':
        if (strcmp(ext, ".css") == 0) return "text/css";
        break;
    case 'e':
        if (strcmp(ext, ".exe") == 0) return "application/octet-stream";
        break;
    case 'f':
        if (strcmp(ext, ".flac") == 0) return "audio/flac";
        if (strcmp(ext, ".flv") == 0) return "video/x-flv";
        break;
    case 'g':
        if (strcmp(ext, ".gif") == 0) return "image/gif";
        if (strcmp(ext, ".gz") == 0) return "application/gzip";
        break;
    case 'h':
        if (strcmp(ext, ".html") == 0 || strcmp(ext, ".htm") == 0) return "text/html";
        break;
    case 'i':
        if (strcmp(ext, ".ico") == 0) return "image/x-icon";
        if (strcmp(ext, ".iso") == 0) return "application/x-iso9660-image";
        break;
    case 'j':
        if (strcmp(ext, ".js") == 0) return "application/javascript";
        if (strcmp(ext, ".json") == 0) return "application/json";
        if (strcmp(ext, ".jpg") == 0 || strcmp(ext, ".jpeg") == 0) return "image/jpeg";
        break;
    case 'm':
        if (strcmp(ext, ".mp3") == 0) return "audio/mpeg";
        if (strcmp(ext, ".mp4") == 0) return "video/mp4";
        if (strcmp(ext, ".m4a") == 0) return "audio/mp4";
        if (strcmp(ext, ".m4v") == 0) return "video/x-m4v";
        if (strcmp(ext, ".mkv") == 0) return "video/x-matroska";
        if (strcmp(ext, ".mov") == 0) return "video/quicktime";
        if (strcmp(ext, ".mid") == 0 || strcmp(ext, ".midi") == 0) return "audio/midi";
        if (strcmp(ext, ".mpeg") == 0 || strcmp(ext, ".mpg") == 0) return "video/mpeg";
        break;
    case 'n':
        if (strcmp(ext, ".ncsi") == 0) return "text/plain";
        break;
    case 'o':
        if (strcmp(ext, ".ogg") == 0 || strcmp(ext, ".oga") == 0) return "audio/ogg";
        if (strcmp(ext, ".opus") == 0) return "audio/opus";
        if (strcmp(ext, ".otf") == 0) return "font/otf";
        break;
    case 'p':
        if (strcmp(ext, ".png") == 0) return "image/png";
        if (strcmp(ext, ".pdf") == 0) return "application/pdf";
        break;
    case 'r':
        if (strcmp(ext, ".rar") == 0) return "application/vnd.rar";
        break;
    case 's':
        if (strcmp(ext, ".svg") == 0) return "image/svg+xml";
        break;
    case 't':
        if (strcmp(ext, ".txt") == 0) return "text/plain";
        if (strcmp(ext, ".ttf") == 0) return "font/ttf";
        if (strcmp(ext, ".ts") == 0) return "video/mp2t";
        if (strcmp(ext, ".tar") == 0) return "application/x-tar";
        break;
    case 'w':
        if (strcmp(ext, ".woff2") == 0) return "font/woff2";
        if (strcmp(ext, ".woff") == 0) return "font/woff";
        if (strcmp(ext, ".webm") == 0) return "video/webm";
        if (strcmp(ext, ".webp") == 0) return "image/webp";
        if (strcmp(ext, ".wav") == 0) return "audio/wav";
        if (strcmp(ext, ".wmv") == 0) return "video/x-ms-wmv";
        if (strcmp(ext, ".wma") == 0) return "audio/x-ms-wma";
        break;
    case 'x':
        if (strcmp(ext, ".xml") == 0) return "application/xml";
        if (strcmp(ext, ".xz") == 0) return "application/x-xz";
        break;
    case 'z':
        if (strcmp(ext, ".zip") == 0) return "application/zip";
        break;
    case '3':
        if (strcmp(ext, ".3gp") == 0) return "video/3gpp";
        if (strcmp(ext, ".3g2") == 0) return "video/3gpp2";
        break;
    case '7':
        if (strcmp(ext, ".7z") == 0) return "application/x-7z-compressed";
        break;
    }

    return "application/octet-stream";
}

// ============================================================================
// HELPERS
// ============================================================================

/**
 * @brief Send 302 redirect to / with Connection: close, then force socket closure.
 *
 * Used for captive portal redirects and "go away" responses.
 *
 * CRITICAL: Returns ESP_FAIL to force the framework to close the socket IMMEDIATELY.
 * Returning ESP_OK would keep the socket open for keep-alive, even though we
 * sent Connection: close — the framework does NOT interpret that header to decide
 * whether to close the socket. It only looks at the handler's return value:
 *   ESP_OK  → socket stays open (keep-alive)
 *   ESP_FAIL → httpd_sess_delete() → close(fd) → socket freed
 *
 * On ESP8285 with 4-7 sockets and phones flooding HEAD/POST requests,
 * we MUST close sockets immediately after every response to prevent exhaustion.
 */
static esp_err_t send_302_close(httpd_req_t *req)
{
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/");
    httpd_resp_set_hdr(req, "Connection", "close");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");
    httpd_resp_set_type(req, HTTPD_TYPE_TEXT);
    httpd_resp_send(req, NULL, 0);
    return ESP_FAIL;  // Force socket closure — MUST NOT return ESP_OK
}

// ============================================================================
// PATH VALIDATION — prevents path traversal attacks
// ============================================================================

/**
 * @brief Validate filepath before passing to fopen().
 *
 * Security checks:
 *   1. Must start with '/' (absolute path)
 *   2. No ".." anywhere — blocks traversal: /spiffs/../../etc/passwd
 *   3. Must start with an allowed mount point (/spiffs/ or /sdcard/)
 *
 * NOTE: query string must be stripped BEFORE calling this function,
 * otherwise paths like /api/v1/domain/list?terminalType=... will be
 * rejected because they don't start with /spiffs/ or /sdcard/.
 */
static bool is_path_safe(const char *path)
{
    if (path == NULL || path[0] != '/')
        return false;

    // Reject ".." anywhere in path (directory traversal)
    if (strstr(path, "..") != NULL)
        return false;

    // Path must start with one of the allowed VFS mount points
    bool allowed = false;

#if STORAGE_USES_SPIFFS
    {
        const size_t prefix_len = strlen(SPIFFS_BASE_PATH);
        if (strncmp(path, SPIFFS_BASE_PATH, prefix_len) == 0 &&
            (path[prefix_len] == '/' || path[prefix_len] == '\0'))
            allowed = true;
    }
#endif

#if STORAGE_USES_SD
    {
        const size_t prefix_len = strlen(SD_BASE_PATH);
        if (strncmp(path, SD_BASE_PATH, prefix_len) == 0 &&
            (path[prefix_len] == '/' || path[prefix_len] == '\0'))
            allowed = true;
    }
#endif

    return allowed;
}

// ============================================================================
// SINGLE HTTP_ANY WILDCARD HANDLER
//
// One handler to rule them all. HTTP_ANY /* matches EVERY method + path.
// Dispatch logic:
//
//   POST /beep              → beep_handler (delegate)
//   HEAD + any path         → 200 OK, no body, Connection: close
//                              (MUST NOT redirect — phone loops HEAD→302→HEAD→302)
//   non-GET/non-HEAD        → drain body + 302 close
//   GET + captive detect URI→ 302 redirect to /
//   GET + captive page      → index.html
//   GET + valid path        → serve file from SPIFFS / SD
//   GET + bad path          → 302 close (is_path_safe failed)
//   GET + no file           → 302 close (file not found)
// ============================================================================

static esp_err_t main_handler(httpd_req_t *req)
{
    // Bug #2.1 defensive: ctx is guaranteed non-NULL after sys_ctx_create()
    // in app_main(), but add a guard for robustness.
    CTX_CHECK_RET(ESP_FAIL);

    // ================================================================
    // 1. POST /beep → delegate to beep_handler
    //    Ignore beep_handler's return value — we ALWAYS close the socket
    //    after the response (ESP_FAIL) to prevent socket exhaustion.
    // ================================================================
    if (req->method == HTTP_POST && strcmp(req->uri, "/beep") == 0)
    {
        beep_handler(req);
        return ESP_FAIL;  // Force socket closure regardless of beep_handler result
    }

    // ================================================================
    // 2. HEAD → 200 OK, Connection: close, no body
    //
    //    Phones use HEAD / to check if the server is alive.
    //    MUST NOT send 302 redirect — the phone will follow it and
    //    send another HEAD /, creating an infinite loop:
    //      HEAD / → 302 / → HEAD / → 302 / → ... (60+ in 3 sec!)
    //    A simple 200 OK tells the phone "I'm here".
    //
    //    Returns ESP_FAIL to force socket closure. ESP_OK would keep
    //    the socket open for keep-alive, and with 60+ rapid HEAD
    //    requests from the phone, sockets pile up → server hang.
    // ================================================================
    if (req->method == HTTP_HEAD)
    {
        httpd_resp_set_hdr(req, "Connection", "close");
        httpd_resp_send(req, NULL, 0);
        return ESP_FAIL;  // Force socket closure — MUST NOT return ESP_OK
    }

    // ================================================================
    // 3. Non-GET methods (POST without /beep, PUT, DELETE, PATCH...)
    //    → 302 close (skip drain)
    //    Phones send background POST/PUT/DELETE to random URIs.
    //    We send 302 + return ESP_FAIL → socket closed → kernel discards
    //    unread body bytes automatically. No need to drain — drain is
    //    only needed for keep-alive (ESP_OK), where leftover body would
    //    corrupt the next request on the same socket.
    // ================================================================
    if (req->method != HTTP_GET)
    {
        ESP_LOGI(TAG, "%s %s → 302 (body %u bytes, skip drain)",
                 http_method_str(req->method), req->uri, (unsigned)req->content_len);
        return send_302_close(req);
    }

    // ================================================================
    // 4. GET — captive portal detection URIs → 302 redirect to /
    //    Returns ESP_FAIL to force socket closure.
    // ================================================================
    char filepath[CONFIG_SMART_AP_MAX_PATH_LEN];
    // Bug #1.3 fix: track whether this request is a captive-portal page.
    // If index.html is missing, we return 404 instead of 302 → / to avoid
    // an infinite redirect loop (GET / → 302 / → GET / → 302 / → ...).
    bool is_captive_page = false;
    bool is_favicon = false;

    const char *qmark = strchr(req->uri, '?');
    size_t uri_path_len = qmark ? (size_t)(qmark - req->uri) : strlen(req->uri);

    static const char *captive_detect_uris[] = {
        "/generate_204", "/gen_204", "/hotspot-detect.html",
        "/library/test/success.html", "/success.txt", "/connecttest.txt",
        "/ncsi.txt", "/redirect", "/canonical.html", "/wpad.dat"};
    for (uint32_t i = 0; i < sizeof(captive_detect_uris) / sizeof(captive_detect_uris[0]); i++)
    {
        if (strlen(captive_detect_uris[i]) == uri_path_len &&
            strncmp(req->uri, captive_detect_uris[i], uri_path_len) == 0)
        {
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");
            httpd_resp_set_hdr(req, "Pragma", "no-cache");
            httpd_resp_set_status(req, "302 Found");
            httpd_resp_set_hdr(req, "Location", "/");
            httpd_resp_set_type(req, HTTPD_TYPE_TEXT);
            httpd_resp_send(req, NULL, 0);
            return ESP_FAIL;  // Force socket closure
        }
    }

    // ================================================================
    // 5. GET — captive portal pages → index.html, and /favicon.ico
    // ================================================================
    static const char *captive_page_uris[] = {"/", "/portal"};
    for (uint32_t i = 0; i < sizeof(captive_page_uris) / sizeof(captive_page_uris[0]); i++)
    {
        if (strlen(captive_page_uris[i]) == uri_path_len &&
            strncmp(req->uri, captive_page_uris[i], uri_path_len) == 0)
        {
            snprintf(filepath, sizeof(filepath), "%s/index.html", storage_get_captive_path());
            is_captive_page = true;
            goto serve_file;
        }
    }

    if (uri_path_len == 12 && strncmp(req->uri, "/favicon.ico", 12) == 0)
    {
        snprintf(filepath, sizeof(filepath), "%s/favicon.ico", storage_get_captive_path());
        is_favicon = true;
        goto serve_file;
    }

    // ================================================================
    // 6. GET — regular file: URI as VFS path (strip query string first)
    // ================================================================
    if (uri_path_len >= sizeof(filepath))
    {
        ESP_LOGW(TAG, "Path too long: %s", req->uri);
        return send_302_close(req);
    }
    memcpy(filepath, req->uri, uri_path_len);
    filepath[uri_path_len] = '\0';

    // SECURITY: validate filepath before opening
    if (!is_path_safe(filepath))
    {
        ESP_LOGW(TAG, "Path rejected (traversal or invalid mount): %s", req->uri);
        return send_302_close(req);
    }

serve_file:;

    FILE *fd = fopen(filepath, "rb");

    // --- Fallback in dual mode: if file not found on one storage, try the other ---
    if (!fd && storage_is_spiffs_mounted() && storage_is_sd_mounted())
    {
        const char *alt_prefix = NULL;
        size_t match_len = 0;
        const size_t spiffs_len = strlen(SPIFFS_BASE_PATH);
        const size_t sd_len = strlen(SD_BASE_PATH);

        if (spiffs_len > 0 && strncmp(filepath, SPIFFS_BASE_PATH, spiffs_len) == 0 &&
            (filepath[spiffs_len] == '/' || filepath[spiffs_len] == '\0'))
        {
            alt_prefix = SD_BASE_PATH;
            match_len = spiffs_len;
        }
        else if (sd_len > 0 && strncmp(filepath, SD_BASE_PATH, sd_len) == 0 &&
                 (filepath[sd_len] == '/' || filepath[sd_len] == '\0'))
        {
            alt_prefix = SPIFFS_BASE_PATH;
            match_len = sd_len;
        }

        if (alt_prefix != NULL)
        {
            const char *rel = filepath + match_len;
            size_t alt_prefix_len = strlen(alt_prefix);
            size_t rel_len = strlen(rel);
            if (alt_prefix_len + rel_len < sizeof(filepath))
            {
                char alt_path[CONFIG_SMART_AP_MAX_PATH_LEN];
                memcpy(alt_path, alt_prefix, alt_prefix_len);
                memcpy(alt_path + alt_prefix_len, rel, rel_len + 1);
                if (is_path_safe(alt_path))
                {
                    fd = fopen(alt_path, "rb");
                    if (fd)
                        strlcpy(filepath, alt_path, sizeof(filepath));
                }
            }
        }
    }

    if (!fd)
    {
        // Bug #1.3 fix: if this was a captive-portal page request and
        // index.html is missing (storage not mounted, file deleted, etc.),
        // return 404 instead of 302 → /.
        if (is_captive_page)
        {
            ESP_LOGE(TAG, "Captive portal index.html not found: %s", filepath);
            httpd_resp_set_status(req, "404 Not Found");
            httpd_resp_set_type(req, HTTPD_TYPE_TEXT);
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            httpd_resp_send(req, "Captive portal index.html not found", HTTPD_RESP_USE_STRLEN);
            return ESP_FAIL;  // Force socket closure
        }
        if (is_favicon)
        {
            httpd_resp_set_status(req, "404 Not Found");
            httpd_resp_set_type(req, HTTPD_TYPE_TEXT);
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, NULL, 0);
            return ESP_FAIL;
        }
        // File not found → redirect to / for captive portal
        // send_302_close returns ESP_FAIL → socket closed
        return send_302_close(req);
    }

    // --- Determine file size ---
    if (fseek(fd, 0, SEEK_END) != 0)
    {
        ESP_LOGE(TAG, "fseek SEEK_END failed for %s (errno %d)", filepath, errno);
        fclose(fd);
        httpd_resp_set_hdr(req, "Connection", "close");
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    long file_size = ftell(fd);
    if (file_size < 0)
    {
        ESP_LOGE(TAG, "ftell failed for %s (errno %d)", filepath, errno);
        fclose(fd);
        httpd_resp_set_hdr(req, "Connection", "close");
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    // --- Parse Range header (single range only, no multipart) ---
    char range_hdr[64] = {0};
    bool has_range = (file_size > 0 &&
                      httpd_req_get_hdr_value_str(req, "Range", range_hdr, sizeof(range_hdr)) == ESP_OK &&
                      range_hdr[0] != '\0' &&
                      strchr(range_hdr, ',') == NULL &&
                      strncmp(range_hdr, "bytes=", 6) == 0);

    long range_start = -1, range_end = -1;
    bool using_range = false;

    if (has_range)
    {
        const char *p = range_hdr + 6;
        if (*p >= '0' && *p <= '9')
        {
            bool overflow = false;
            range_start = 0;
            while (*p >= '0' && *p <= '9')
            {
                int digit = *p - '0';
                if (range_start > (LONG_MAX - digit) / 10L)
                {
                    overflow = true;
                    break;
                }
                range_start = range_start * 10L + digit;
                p++;
            }
            if (!overflow && *p == '-')
            {
                p++;
                if (*p >= '0' && *p <= '9')
                {
                    range_end = 0;
                    while (*p >= '0' && *p <= '9')
                    {
                        int digit = *p - '0';
                        if (range_end > (LONG_MAX - digit) / 10L)
                        {
                            overflow = true;
                            break;
                        }
                        range_end = range_end * 10L + digit;
                        p++;
                    }
                }
                while (*p == ' ' || *p == '\t')
                    p++;

                // Validate and clamp range (reject trailing junk)
                if (!overflow && *p == '\0' && range_start < file_size)
                {
                    if (range_end < 0 || range_end >= file_size)
                        range_end = file_size - 1;
                    if (range_start <= range_end)
                        using_range = true;
                }
            }
        }
    }

    long target_offset = using_range ? range_start : 0;
    long bytes_to_send = using_range ? (range_end - range_start + 1) : file_size;
    if (fseek(fd, target_offset, SEEK_SET) != 0)
    {
        ESP_LOGE(TAG, "fseek SEEK_SET(%ld) failed for %s (errno %d)", target_offset, filepath, errno);
        fclose(fd);
        httpd_resp_set_hdr(req, "Connection", "close");
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    char *chunk = NULL;
    if (bytes_to_send > 0)
    {
        chunk = malloc(CONFIG_SMART_AP_HTTPD_SCRATCH_BUFSIZE);
        if (chunk == NULL)
        {
            ESP_LOGE(TAG, "OOM allocating %d-byte send buffer", CONFIG_SMART_AP_HTTPD_SCRATCH_BUFSIZE);
            fclose(fd);
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }
    }

    // ================================================================
    // 7. Serve file (with HTTP Range support — Bug #10.4)
    // ================================================================
    httpd_resp_set_type(req, get_mime_type(filepath));
    httpd_resp_set_hdr(req, "Connection", "close");
    httpd_resp_set_hdr(req, "Cache-Control", "public, max-age=3600");
    httpd_resp_set_hdr(req, "Accept-Ranges", "bytes");

    if (using_range)
    {
        httpd_resp_set_status(req, "206 Partial Content");
        char content_range[80];
        snprintf(content_range, sizeof(content_range),
                 "bytes %ld-%ld/%ld", range_start, range_end, file_size);
        httpd_resp_set_hdr(req, "Content-Range", content_range);
        ESP_LOGD(TAG, "Range: %s %ld-%ld/%ld", filepath, range_start, range_end, file_size);
    }

    esp_err_t ret = ESP_OK;
    int chunk_count = 0;

    // Bug #10.4: unified send loop — sends either the full file or the
    // requested byte range, depending on using_range above.
    while (bytes_to_send > 0)
    {
        size_t to_read = ((size_t)bytes_to_send < CONFIG_SMART_AP_HTTPD_SCRATCH_BUFSIZE)
                             ? (size_t)bytes_to_send
                             : CONFIG_SMART_AP_HTTPD_SCRATCH_BUFSIZE;
        size_t chunksize = fread(chunk, 1, to_read, fd);
        if (chunksize == 0)
            break;

        EventBits_t bits = xEventGroupGetBits(ctx->events);
        if ((bits & EVT_SHUTDOWN_BIT) || !(bits & EVT_SERVERS_RUNNING_BIT))
        {
            ESP_LOGW(TAG, "Transfer aborted (servers stopping): %s", filepath);
            ret = ESP_FAIL;
            break;
        }
        if (httpd_resp_send_chunk(req, (const char *)chunk, chunksize) != ESP_OK)
        {
            ESP_LOGE(TAG, "Send failed");
            ret = ESP_FAIL;
            break;
        }

        bytes_to_send -= (long)chunksize;
        if (++chunk_count % CONFIG_SMART_AP_HTTP_YIELD_EVERY_N_CHUNKS == 0)
            vTaskDelay(pdMS_TO_TICKS(CONFIG_SMART_AP_HTTP_YIELD_DELAY_MS));
    }

    if (ret == ESP_OK && ferror(fd))
    {
        ESP_LOGE(TAG, "fread error occurred! errno: %d", errno);
        ret = ESP_FAIL;
    }

    free(chunk);
    fclose(fd);

    if (ret == ESP_OK)
    {
        httpd_resp_send_chunk(req, NULL, 0);
        ESP_LOGD(TAG, "WEB server send file: %s (%s)",
                 filepath, using_range ? "partial" : "full");
    }
    else
    {
        ESP_LOGE(TAG, "Failed to send complete file: %s", filepath);
    }

    // ALWAYS return ESP_FAIL to force socket closure.
    // Side effect: framework logs "uri handler execution failed"
    // for every request — this is cosmetic, not a real error.
    return ESP_FAIL;
}

// ============================================================================
// ERROR HANDLERS
//
// Parse-level errors (400, 408, 411, 413, 414, 431) happen BEFORE our
// main_handler runs. The framework's default error handler:
//   1. Sends error response (no Connection: close)
//   2. Does NOT drain the request body
//   3. Returns ESP_FAIL → socket closed, but body data left in TCP buffer
//      can corrupt the next connection if the same socket fd is reused
//
// Our custom handlers:
//   1. Try to send 302 redirect + Connection: close
//   2. Return ESP_FAIL to force immediate socket closure
//   3. Socket close discards any remaining TCP buffer data
//
// Safety-net 404/405 handlers should never fire with HTTP_ANY /*,
// but are registered as defense in depth.
// ============================================================================

/**
 * @brief Generic parse error handler — force socket closure.
 *
 * Used for: 400 (bad request syntax), 408 (timeout), 411 (length required),
 * 413 (content too large), 414 (URI too long), 431 (headers too large).
 *
 * These errors occur BEFORE our main_handler runs — the HTTP parser
 * failed on a malformed/incomplete request.
 *
 * Does NOT try to send a response because:
 *   - The request may be only partially parsed (uri/method may be invalid)
 *   - httpd_resp_send() on a partially parsed request can fail or behave
 *     unexpectedly
 *   - The socket is being closed anyway (ESP_FAIL) — the client will
 *     see TCP RST/FIN, which is sufficient for a malformed request
 *   - Sending a 302 redirect to a client that can't even format a valid
 *     HTTP request is pointless
 *
 * Returns ESP_FAIL to force immediate socket closure via httpd_sess_delete().
 */
static esp_err_t parse_err_handler(httpd_req_t *req, httpd_err_code_t err)
{
    ESP_LOGW(TAG, "Parse error %d → force close", err);
    // Do NOT try to send a response — socket may be in a bad state.
    // Just return ESP_FAIL to force socket closure.
    return ESP_FAIL;
}

/** 404 safety-net — should never fire with HTTP_ANY  */
static esp_err_t custom_404_handler(httpd_req_t *req, httpd_err_code_t err)
{
    ESP_LOGW(TAG, "404 fallback (should not happen): %s", req->uri);
    return send_302_close(req);
}

/** 405 safety-net — should never fire with HTTP_ANY  */
static esp_err_t custom_405_handler(httpd_req_t *req, httpd_err_code_t err)
{
    ESP_LOGW(TAG, "405 fallback (should not happen): %s %s (body %u bytes)",
             http_method_str(req->method), req->uri, (unsigned)req->content_len);
    // No drain needed — send_302_close returns ESP_FAIL → socket closed
    // → kernel discards unread body automatically
    return send_302_close(req);
}

// ============================================================================
// START WEBSERVER
//
// Single HTTP_ANY /* handler + error handlers for robustness.
// ============================================================================

esp_err_t start_webserver(void)
{
    CTX_CHECK_RET(ESP_FAIL);

    xSemaphoreTake(ctx->state_mtx, portMAX_DELAY);
    if (ctx->web_server != NULL)
    {
        xSemaphoreGive(ctx->state_mtx);
        return ESP_OK;  // Already running — not an error
    }
    xSemaphoreGive(ctx->state_mtx);

    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();

    // Wildcard URI matching — single handler replaces per-file registration
    config.uri_match_fn = httpd_uri_match_wildcard;

    // Only 1 URI handler (HTTP_ANY /*) + error handlers
    config.max_uri_handlers = 4;

    config.stack_size = CONFIG_SMART_AP_HTTPD_TASK_STACK;
    config.task_priority = CONFIG_SMART_AP_HTTPD_TASK_PRIORITY;
    config.max_open_sockets = CONFIG_SMART_AP_HTTPD_MAX_OPEN_SOCKETS;

    // TCP keep-alive: detect dead connections (TCP-level probes, not HTTP keep-alive)
    config.keep_alive_enable = true;
    config.keep_alive_idle = 5;
    config.keep_alive_interval = 5;
    config.keep_alive_count = 3;

    // SO_LINGER: DISABLED.
    config.enable_so_linger = false;



// ESP_LOGI(TAG, "HTTPD before start: heap=%u stack=%u sockets=%u",/////--------------------------временно
//          (unsigned)esp_get_free_heap_size(),
//          (unsigned)config.stack_size,
//          (unsigned)config.max_open_sockets);


    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "httpd_start failed: 0x%x", err);
        // Bug #1.6 fix: return the error so the caller (orchestrator) knows
        // the HTTP server is not running and can avoid setting
        // EVT_SERVERS_RUNNING_BIT.
        return err;
    }

    xSemaphoreTake(ctx->state_mtx, portMAX_DELAY);
    if (ctx->web_server != NULL)
    {
        xSemaphoreGive(ctx->state_mtx);
        httpd_stop(server);
        ESP_LOGW(TAG, "start_webserver: race detected, stopping duplicate server");
        return ESP_OK;  // The other instance won the race — servers are up
    }
    ctx->web_server = server;
    xSemaphoreGive(ctx->state_mtx);

    // --- Single HTTP_ANY /* handler — catches ALL methods + ALL paths ---
    httpd_uri_t any_wildcard = {
        .uri = "/*",
        .method = HTTP_ANY,
        .handler = main_handler,
        .user_ctx = NULL,
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &any_wildcard));
    ESP_LOGI(TAG, "Registered HTTP_ANY /* - main_handler");

    // --- Parse error handlers (force socket close) ---
    httpd_register_err_handler(server, HTTPD_400_BAD_REQUEST,            parse_err_handler);
    httpd_register_err_handler(server, HTTPD_408_REQ_TIMEOUT,            parse_err_handler);
    httpd_register_err_handler(server, HTTPD_411_LENGTH_REQUIRED,        parse_err_handler);
    httpd_register_err_handler(server, HTTPD_413_CONTENT_TOO_LARGE,      parse_err_handler);
    httpd_register_err_handler(server, HTTPD_414_URI_TOO_LONG,           parse_err_handler);
    httpd_register_err_handler(server, HTTPD_431_REQ_HDR_FIELDS_TOO_LARGE, parse_err_handler);
    ESP_LOGI(TAG, "Registered parse error handlers (400,408,411,413,414,431)");

    // --- Safety-net 404/405 handlers (should never fire with HTTP_ANY /*) ---
    httpd_register_err_handler(server, HTTPD_404_NOT_FOUND,      custom_404_handler);
    httpd_register_err_handler(server, HTTPD_405_METHOD_NOT_ALLOWED, custom_405_handler);
    ESP_LOGI(TAG, "Registered safety-net 404 + 405 handlers");

    ESP_LOGI(TAG, "Web server started (HTTP_ANY wildcard, all sockets force-close, no linger; SPIFFS=%d, SD=%d)",
             storage_is_spiffs_mounted(), storage_is_sd_mounted());
    // Bug #1.6 fix: return success so the orchestrator knows the HTTP server
    // is actually running.
    return ESP_OK;
}

// ============================================================================
// STOP WEBSERVER
// ============================================================================

void stop_webserver(void)
{
    CTX_CHECK();

    xSemaphoreTake(ctx->state_mtx, portMAX_DELAY);
    httpd_handle_t server = ctx->web_server;
    // Bug #1.5 fix: do NOT null ctx->web_server here. If httpd_stop() fails,
    // the server may still be running, and we'd lose the handle — making it
    // impossible to stop later and causing resource/socket leaks. Instead,
    // snapshot the handle, stop the server, and only null the field on success.
    xSemaphoreGive(ctx->state_mtx);

    if (server == NULL)
        return;

    esp_err_t err = httpd_stop(server);

    if (err == ESP_OK)
    {
        xSemaphoreTake(ctx->state_mtx, portMAX_DELAY);
        // Only clear if no one else started a new server in the meantime.
        if (ctx->web_server == server)
            ctx->web_server = NULL;
        xSemaphoreGive(ctx->state_mtx);
        ESP_LOGI(TAG, "Web server stopped");
    }
    else
    {
        // httpd_stop failed — leave ctx->web_server intact so a future
        // stop_webserver() call can retry. This avoids orphaning a
        // running server without a handle.
        ESP_LOGW(TAG, "httpd_stop failed: 0x%x — handle retained for retry", err);
    }
}
