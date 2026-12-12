// Storage module — SPIFFS and SD card mount/unmount
// Supports: SPIFFS only, SD only, SPIFFS + SD (dual mode)
// SD card uses HSPI hardware: MOSI=GPIO13, MISO=GPIO12, SCLK=GPIO14
// SD CS and optional Card Detect GPIO are configured in Menuconfig.

#include "smart_ap_common.h"

#include <string.h>
#include <stdbool.h>

#include "freertos/semphr.h"

#include "esp_log.h"

#if STORAGE_USES_SPIFFS
#include "esp_spiffs.h"
#endif

#if STORAGE_USES_SD
#include "diskio_sd_spi.h"
#include "esp_vfs_fat.h"
#endif

#if STORAGE_USES_SD && defined(CONFIG_SMART_AP_SD_CD_HARDWARE)
#include "driver/gpio.h"
#include "freertos/task.h"

#ifndef CONFIG_SMART_AP_SD_CD_GPIO
#error "Select a Card Detect GPIO in Menuconfig"
#endif
#define SD_CARD_DETECT_GPIO CONFIG_SMART_AP_SD_CD_GPIO

#if SD_CARD_DETECT_GPIO != 4 && SD_CARD_DETECT_GPIO != 5 && \
    SD_CARD_DETECT_GPIO != 9 && SD_CARD_DETECT_GPIO != 10
#error "Unsupported SD Card Detect GPIO"
#endif
#if (SD_CARD_DETECT_GPIO == 9 || SD_CARD_DETECT_GPIO == 10) && \
    !defined(CONFIG_ESPTOOLPY_FLASHMODE_DIO) && !defined(CONFIG_ESPTOOLPY_FLASHMODE_DOUT)
#error "GPIO9/10 Card Detect requires DIO or DOUT flash mode"
#endif
#if CONFIG_SMART_AP_SD_CS_GPIO == SD_CARD_DETECT_GPIO
#error "SD card detect GPIO conflicts with SD CS"
#endif
#if defined(CONFIG_SMART_AP_BUZZER_ENABLED) && CONFIG_SMART_AP_BUZZER_GPIO == SD_CARD_DETECT_GPIO
#error "SD card detect GPIO conflicts with the buzzer"
#endif
#endif

// ============================================================================
// RUNTIME STATE
// ============================================================================

static bool spiffs_mounted = false;
static bool sd_mounted = false;
static SemaphoreHandle_t s_storage_mutex = NULL;

#if STORAGE_USES_SD && defined(CONFIG_SMART_AP_SD_CD_HARDWARE)
/* Active-low mechanical contact. Boot-time check only: no ISR or hot swap. */
static esp_err_t sd_check_card_detect_at_boot(void)
{
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << SD_CARD_DETECT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SD Card Detect GPIO%d setup failed: %s",
                 SD_CARD_DETECT_GPIO, esp_err_to_name(err));
        return err;
    }

    /* Wait after enabling the pull-up, then require 3 matching samples.
     * The extra tick covers rounding and the current tick's partial period. */
    const TickType_t sample_delay = pdMS_TO_TICKS(10) + 1;
    int last_level = -1;
    unsigned stable_samples = 0;
    for (unsigned i = 0; i < 7; ++i) {
        vTaskDelay(sample_delay);
        int level = gpio_get_level((gpio_num_t)SD_CARD_DETECT_GPIO);
        if (level == last_level) {
            ++stable_samples;
        } else {
            last_level = level;
            stable_samples = 1;
        }
        if (stable_samples == 3) {
            ESP_LOGI(TAG, "SD Card Detect GPIO%d=%d: %s", SD_CARD_DETECT_GPIO,
                     level, level == 0 ? "card present" : "no card; skipping SD mount");
            return level == 0 ? ESP_OK : ESP_ERR_NOT_FOUND;
        }
    }

    ESP_LOGW(TAG, "SD Card Detect GPIO%d unstable; skipping SD mount", SD_CARD_DETECT_GPIO);
    return ESP_ERR_TIMEOUT;
}
#endif

// ============================================================================
// INIT — mount configured storage backends
// ============================================================================

esp_err_t storage_init(void)
{
    esp_err_t ret;

    // Создаём мьютекс при первой инициализации.
    // Защищает spiffs_mounted / sd_mounted от гонок между
    // main task (init/deinit) и httpd task (query functions).
    if (s_storage_mutex == NULL)
    {
        s_storage_mutex = xSemaphoreCreateMutex();
        if (s_storage_mutex == NULL)
        {
            ESP_LOGE(TAG, "Failed to create storage mutex");
            return ESP_ERR_NO_MEM;
        }
    }

#if STORAGE_USES_SPIFFS
    ESP_LOGI(TAG, "Mounting SPIFFS...");

    esp_vfs_spiffs_conf_t spiffs_conf = {
        .base_path = CONFIG_SMART_AP_SPIFFS_BASE_PATH,
        .partition_label = CONFIG_SMART_AP_SPIFFS_PARTITION_LABEL,
        .max_files = CONFIG_SMART_AP_SPIFFS_MAX_OPEN_FILES,
        .format_if_mount_failed = false,
    };

    ret = esp_vfs_spiffs_register(&spiffs_conf);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "SPIFFS mount failed: %s", esp_err_to_name(ret));
#if !STORAGE_USES_SD
        // SPIFFS is the only storage — fatal
        return ret;
#endif
    }
    else
    {
        xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
        spiffs_mounted = true;
        xSemaphoreGive(s_storage_mutex);
        ESP_LOGI(TAG, "SPIFFS mounted at %s", CONFIG_SMART_AP_SPIFFS_BASE_PATH);
    }
#endif // STORAGE_USES_SPIFFS

#if STORAGE_USES_SD
#ifdef CONFIG_SMART_AP_SD_CD_HARDWARE
    ret = sd_check_card_detect_at_boot();
    if (ret != ESP_OK)
    {
#if !STORAGE_USES_SPIFFS
        return ret;
#else
        goto sd_mount_done;
#endif
    }
#endif // CONFIG_SMART_AP_SD_CD_HARDWARE
    ESP_LOGI(TAG, "Mounting SD card (CS=GPIO%d)...", CONFIG_SMART_AP_SD_CS_GPIO);

    {
        const char *pwd = CONFIG_SMART_AP_SD_PASSWORD;
        uint8_t pwd_len = (uint8_t)strlen(pwd);

        // Fix: validate password length against SD specification limit.
        // SD_PWD_MAX_LEN is 16 bytes (defined in diskio_sd_spi.h).
        // Without this check, sd_spi_unlock() returns ESP_ERR_INVALID_ARG
        // and logs a misleading "wrong password?" message when the password
        // is actually just too long. We skip the unlock attempt instead.
        if (pwd_len > SD_PWD_MAX_LEN)
        {
            ESP_LOGE(TAG, "SD card password too long (%u bytes, max %d) — ignoring password",
                     (unsigned)pwd_len, SD_PWD_MAX_LEN);
            pwd_len = 0;
        }

        sd_spi_config_t sd_config = {
            .cs_io_num = CONFIG_SMART_AP_SD_CS_GPIO,
            .password = (pwd_len > 0) ? pwd : NULL,
            .pwd_len = pwd_len,
        };

        ret = esp_vfs_fat_sd_spi_mount(CONFIG_SMART_AP_SD_BASE_PATH, 0, &sd_config, CONFIG_SMART_AP_SD_MAX_OPEN_FILES);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "SD card mount failed: %s", esp_err_to_name(ret));
#if !STORAGE_USES_SPIFFS
            return ret;
#endif
            goto sd_mount_done;
        }

        xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
        sd_mounted = true;
        xSemaphoreGive(s_storage_mutex);
        ESP_LOGI(TAG, "SD card mounted at %s", CONFIG_SMART_AP_SD_BASE_PATH);
    }

sd_mount_done:
#endif // STORAGE_USES_SD

    xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
    bool any_mounted = spiffs_mounted || sd_mounted;
    bool spiffs = spiffs_mounted;
    bool sd = sd_mounted;
    xSemaphoreGive(s_storage_mutex);

    if (!any_mounted)
    {
        ESP_LOGE(TAG, "FATAL: No storage mounted!");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Storage ready (SPIFFS=%d, SD=%d)", spiffs, sd);
    return ESP_OK;
}

// ============================================================================
// DEINIT — unmount all storage (for shutdown / deep sleep)
// ============================================================================

void storage_deinit(void)
{
#if STORAGE_USES_SD
    xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
    bool sd = sd_mounted;
    xSemaphoreGive(s_storage_mutex);

    if (sd)
    {
        esp_vfs_fat_sd_spi_unmount(CONFIG_SMART_AP_SD_BASE_PATH, 0);
        xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
        sd_mounted = false;
        xSemaphoreGive(s_storage_mutex);
        ESP_LOGI(TAG, "SD card unmounted");
    }
#endif

#if STORAGE_USES_SPIFFS
    xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
    bool spiffs = spiffs_mounted;
    xSemaphoreGive(s_storage_mutex);

    if (spiffs)
    {
        esp_vfs_spiffs_unregister(CONFIG_SMART_AP_SPIFFS_PARTITION_LABEL);
        xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
        spiffs_mounted = false;
        xSemaphoreGive(s_storage_mutex);
        ESP_LOGI(TAG, "SPIFFS unmounted");
    }
#endif
}

// ============================================================================
// QUERY FUNCTIONS — used by web_server.c to decide where to serve from
// ============================================================================

bool storage_is_spiffs_mounted(void)
{
    if (s_storage_mutex == NULL)
        return false;
    xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
    bool mounted = spiffs_mounted;
    xSemaphoreGive(s_storage_mutex);
    return mounted;
}

bool storage_is_sd_mounted(void)
{
    if (s_storage_mutex == NULL)
        return false;
    xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
    bool mounted = sd_mounted;
    xSemaphoreGive(s_storage_mutex);
    return mounted;
}

const char *storage_get_captive_path(void)
{
    // Captive portal HTML: prefer SPIFFS (always available, small, fast)
    // Fall back to SD if no SPIFFS
    if (s_storage_mutex == NULL)
        return "";
    xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
    bool spiffs = spiffs_mounted;
    bool sd = sd_mounted;
    xSemaphoreGive(s_storage_mutex);

    if (spiffs)
        return SPIFFS_BASE_PATH;
    if (sd)
        return SD_BASE_PATH;
    return "";
}

const char *storage_get_primary_path(void)
{
    // Primary file serving: prefer SD (larger storage for media)
    // Fall back to SPIFFS if no SD
    if (s_storage_mutex == NULL)
        return "";
    xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
    bool sd = sd_mounted;
    bool spiffs = spiffs_mounted;
    xSemaphoreGive(s_storage_mutex);

    if (sd)
        return SD_BASE_PATH;
    if (spiffs)
        return SPIFFS_BASE_PATH;
    return "";
}

const char *storage_get_secondary_path(void)
{
    // Secondary / fallback path in dual mode
#if STORAGE_USES_SPIFFS && STORAGE_USES_SD
    if (s_storage_mutex == NULL)
        return NULL;
    xSemaphoreTake(s_storage_mutex, portMAX_DELAY);
    bool dual = sd_mounted && spiffs_mounted;
    xSemaphoreGive(s_storage_mutex);

    if (dual)
        return SPIFFS_BASE_PATH; // SD is primary, SPIFFS is secondary
#endif
    return NULL; // no secondary in single-storage mode
}
