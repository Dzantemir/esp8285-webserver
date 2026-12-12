#include <string.h>
#include <stdbool.h>
#include "diskio_sd_spi.h"
#include "diskio_impl.h"
#include "driver/spi.h"
#include "esp8266/spi_struct.h"
#include "driver/gpio.h"
#include "rom/ets_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "esp_vfs.h"

/* Таймаут < 1 тика → 1 тик (избегаем 0). default HZ=100 → 10 ms. */
#define MS_TO_TICKS_SAFE(ms) \
    ((ms) < (1000 / configTICK_RATE_HZ) ? 1 : pdMS_TO_TICKS(ms))

#define SD_MUTEX_TIMEOUT_MS       CONFIG_SD_SPI_MUTEX_TIMEOUT_MS
#define SD_CMD0_RETRIES           CONFIG_SD_SPI_CMD0_RETRIES
#define SD_INIT_TIMEOUT_MS        CONFIG_SD_SPI_INIT_TIMEOUT_MS
#define SD_WAIT_READY_MS          CONFIG_SD_SPI_WAIT_READY_MS
#define SD_READ_TOKEN_TIMEOUT_MS  CONFIG_SD_SPI_READ_TOKEN_TIMEOUT_MS
#define SD_TRIM_TIMEOUT_MS        CONFIG_SD_SPI_TRIM_TIMEOUT_MS
#define SD_CMD42_TIMEOUT_MS       CONFIG_SD_SPI_CMD42_TIMEOUT_MS

#ifdef CONFIG_SD_SPI_CRC16_VERIFY
#define SD_DATA_CRC16_CALC_ON
#endif

static const char *TAG = "sd_spi";

/* SD Card Commands */
#define CMD0   (0)
#define CMD1   (1)
#define ACMD41 (0x80 + 41)
#define CMD8   (8)
#define CMD9   (9)
#define CMD10  (10)
#define CMD12  (12)
#define CMD13  (13)
#define CMD16  (16)
#define CMD17  (17)
#define CMD18  (18)
#define CMD23  (23)
#define ACMD23 (0x80 + 23)
#define CMD24  (24)
#define CMD25  (25)
#define CMD32  (32)
#define CMD33  (33)
#define CMD38  (38)
#define CMD42  (42)
#define CMD55  (55)
#define CMD58  (58)
#define CMD59  (59)
#define ACMD13 (0x80 + 13)

/* Card type flags */
#define CT_MMC   0x01
#define CT_SD1   0x02
#define CT_SD2   0x04
#define CT_SDC   (CT_SD1 | CT_SD2)
#define CT_BLOCK 0x08

/* CMD42 control bits */
#define SD_LOCK_SET_PWD (1 << 0)
#define SD_LOCK_CLR_PWD (1 << 1)
#define SD_LOCK_LOCK    (1 << 2)
#define SD_LOCK_ERASE   (1 << 3)

/* Bug #2 fix: SPI-mode R2 second-byte bit definitions (SD spec 7.3.2.3).
 * The previous code only checked bit1 (LOCK_UNLOCK_FAILED) and ignored
 * other error bits and the expected post-operation locked state. */
#define SD_R2_CARD_IS_LOCKED      0x01  /* bit0: card is locked */
#define SD_R2_LOCK_UNLOCK_FAILED  0x02  /* bit1: WP erase skip / lock-unlock failed */
#define SD_R2_ERROR_MASK          0xFC  /* bits2-7: error / CC / ECC / WP / erase param / out of range */

/* Bug #2 fix: expected post-CMD42 locked state. Lets the status check
 * verify that unlock actually unlocked, lock actually locked, etc. */
typedef enum {
    SD_LOCK_EXPECT_UNLOCKED,   /* unlock / clear_password / force_erase */
    SD_LOCK_EXPECT_LOCKED,     /* lock */
    SD_LOCK_EXPECT_DONT_CARE   /* set_password: depends on prior state */
} sd_lock_expect_t;

/*
 * Уровень 0: s_spi_mutex + s_hw_initialized
 * Уровень 1: cs_pin + Stat + CardType (только pdrv == 0)
 *
 * Мьютекс берётся на публичной границе API; static-функции протокола
 * ожидают, что мьютекс уже удерживается.
 *
 * ff_sd_spi_status() мьютекс не берёт (атомарное чтение volatile BYTE).
 *
 * s_spi_mutex — единая синхронизация SPI; FF_FS_REENTRANT не защищает шину.
 */

static SemaphoreHandle_t s_spi_mutex = NULL;
static bool s_hw_initialized = false;

static volatile DSTATUS Stat = STA_NOINIT;
static BYTE CardType;
static gpio_num_t cs_pin = GPIO_NUM_MAX;

static bool s_disk_registered = false;

/* Serialize lifecycle calls in the application's storage owner. File users
 * must be stopped and files closed before unmount. Track cleanup progress
 * separately from disk registration so a failed teardown can be retried. */
typedef enum {
    SD_MOUNT_NONE,
    SD_MOUNT_BUS,
    SD_MOUNT_DISK,
    SD_MOUNT_VFS,
    SD_MOUNT_FAT,
} sd_mount_stage_t;
static sd_mount_stage_t s_mount_stage;
static bool s_mount_owns_bus;
static char s_mount_path[ESP_VFS_PATH_MAX];

/* Static CMD42 payload — без heap fragment на ESP8266 */
static uint8_t s_cmd42_block[512];

/* --- CRC --- */

static uint8_t crc7(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (uint8_t)((crc << 1) ^ 0x12);
            } else {
                crc <<= 1;
            }
        }
    }
    return (uint8_t)(crc | 0x01);
}

static uint16_t crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/* --- SPI low level --- */

/* HSPI: bits.mosi=8 → младшие 8 бит mosi_data, БЕЗ сдвига << 24 */
/* Direct HSPI1 polling backend. The disk mutex owns the bus whenever
 * this is called. Match the ESP8266 Arduino full-duplex W0 path. */
static bool hspi_wait_idle(void)
{
    for (unsigned i = 0; i < 1000; ++i) {
        if (!SPI1.cmd.usr) {
            return true;
        }
        ets_delay_us(1);
    }
    return false;
}

enum {
    HSPI_FIFO_WORDS = 16,
    HSPI_FIFO_BYTES = 64,
    SD_READ_SECTOR_BYTES = 512,
};

/* Protected by the existing SD bus ownership. Remains true on a FIFO
 * timeout so the next byte transfer can restore lengths once HSPI is idle. */
static bool s_hspi_fifo_length;

static void hspi_set_data_bitlen(uint16_t bits_minus_one)
{
    SPI1.user1.usr_mosi_bitlen = bits_minus_one;
    SPI1.user1.usr_miso_bitlen = bits_minus_one;
}

static bool spi_rw_byte(uint8_t out, uint8_t *in)
{
    if (hspi_wait_idle()) {
        if (s_hspi_fifo_length) {
            hspi_set_data_bitlen(7);
            s_hspi_fifo_length = false;
        }
        SPI1.data_buf[0] = out;
        SPI1.cmd.usr = 1;
        if (hspi_wait_idle()) {
            if (in) {
                *in = (uint8_t)(SPI1.data_buf[0] & 0xFFU);
            }
            return true;
        }
    }
    if (in) {
        *in = 0xFF;
    }
    static bool reported = false;
    if (!reported) {
        reported = true;
        ESP_LOGE(TAG, "HSPI direct timeout waiting for SPI1.USR");
    }
    return false;
}

/* Read only the 512-byte payload, after the start token. Keep the
 * Arduino-style full-duplex USER flags (no separate USR_MISO phase).
 * The caller holds software CS low for the token, data and CRC. */
static bool hspi_read_sector_fifo64(uint8_t *dst)
{
    if (!hspi_wait_idle()) {
        ESP_LOGE(TAG, "HSPI FIFO64: bus busy before sector payload");
        return false;
    }
    hspi_set_data_bitlen(HSPI_FIFO_BYTES * 8 - 1);
    s_hspi_fifo_length = true;

    for (unsigned chunk = 0; chunk < SD_READ_SECTOR_BYTES / HSPI_FIFO_BYTES; ++chunk) {
        for (unsigned i = 0; i < HSPI_FIFO_WORDS; ++i) {
            SPI1.data_buf[i] = UINT32_MAX;  /* Clock out 0xFF on MOSI. */
        }
        SPI1.cmd.usr = 1;
        if (!hspi_wait_idle()) {
            ESP_LOGE(TAG, "HSPI FIFO64: timeout on sector chunk %u", chunk + 1);
            return false;  /* Do not touch a still-active controller. */
        }
        for (unsigned i = 0; i < HSPI_FIFO_WORDS; ++i) {
            uint32_t word = SPI1.data_buf[i];
            /* ESP8266 stores the first byte in the least significant bits.
             * memcpy also supports an unaligned FatFs destination. */
            memcpy(dst, &word, sizeof(word));
            dst += sizeof(word);
        }
    }

    hspi_set_data_bitlen(7);
    s_hspi_fifo_length = false;
    return true;
}

/* Convenience wrappers for the common cases. */

/* Bug #9: spi_send clocks out a byte and ignores the response (write-only). */
static void spi_send(uint8_t out)
{
    (void)spi_rw_byte(out, NULL);
}

/* Bug #9: spi_recv reads a byte from the card. Returns 0xFF on SPI failure
 * (kept for backward compatibility in non-critical paths where the caller
 * cannot recover from an SPI error anyway - e.g. deselect() clocking the
 * bus to release it). Critical paths that need to distinguish SPI failure
 * from idle 0xFF must call spi_rw_byte() directly and check the return. */
static uint8_t spi_recv(void)
{
    uint8_t b = 0xFF;
    (void)spi_rw_byte(0xFF, &b);
    return b;
}

static void cs_high(void)
{
    if (cs_pin != GPIO_NUM_MAX) {
        gpio_set_level(cs_pin, 1);
    }
}

static void cs_low(void)
{
    if (cs_pin != GPIO_NUM_MAX) {
        gpio_set_level(cs_pin, 0);
    }
}

static void spi_set_speed(bool high_speed)
{
    if (high_speed) {
#if CONFIG_SD_SPI_SPEED_20MHZ
        spi_clk_div_t div = SPI_20MHz_DIV;
#elif CONFIG_SD_SPI_SPEED_10MHZ
        spi_clk_div_t div = SPI_10MHz_DIV;
#elif CONFIG_SD_SPI_SPEED_5MHZ
        spi_clk_div_t div = SPI_5MHz_DIV;
#else
        spi_clk_div_t div = SPI_2MHz_DIV;
#endif
        spi_set_clk_div(HSPI_HOST, &div);
    } else {
        /* TLSR comparison: 80 MHz / ((9+1)*(31+1)) = 250 kHz. */
        CLEAR_PERI_REG_MASK(PERIPHS_IO_MUX_CONF_U, SPI1_CLK_EQU_SYS_CLK);
        SPI1.clock.clk_equ_sysclk = 0;
        SPI1.clock.clkdiv_pre = 9;
        SPI1.clock.clkcnt_n = 31;
        SPI1.clock.clkcnt_h = 15;
        SPI1.clock.clkcnt_l = 31;
    }
}

/* --- SD protocol --- */

static int wait_ready(UINT wt)
{
    uint8_t d;
    TickType_t t0 = xTaskGetTickCount();
    TickType_t timeout = MS_TO_TICKS_SAFE(wt);
    do {
        /* Bug #9 fix: use spi_rw_byte directly and check the return value.
         * spi_recv() returns 0xFF on SPI failure too, which would be
         * indistinguishable from the card-idle pattern — wait_ready would
         * then return 1 (ready) and the caller would proceed to read
         * garbage. Now an SPI failure breaks out as not-ready. */
        if (!spi_rw_byte(0xFF, &d)) {
            return 0;
        }
        if (d == 0xFF) {
            return 1;
        }
        if ((xTaskGetTickCount() - t0) >= 1) {
            vTaskDelay(1);
        }
    } while ((xTaskGetTickCount() - t0) < timeout);
    return 0;
}

static void deselect(void)
{
    cs_high();
    spi_recv();
}

static int select_card(void)
{
    cs_low();
    spi_recv();
    if (wait_ready(SD_WAIT_READY_MS)) {
        return 1;
    }
    deselect();
    return 0;
}

static int rcvr_datablock(BYTE *buff, UINT btr)
{
    uint8_t token;
    TickType_t t0 = xTaskGetTickCount();
    TickType_t timeout = MS_TO_TICKS_SAFE(SD_READ_TOKEN_TIMEOUT_MS);

    do {
        if (!spi_rw_byte(0xFF, &token)) {
            return 0;
        }
        if (token == 0xFF && (xTaskGetTickCount() - t0) >= 1) {
            vTaskDelay(1);
        }
    } while (token == 0xFF && (xTaskGetTickCount() - t0) < timeout);

    if (token != 0xFE) {
        /* Bug #7 fix: distinguish a Data Error Token from a generic read
         * failure. Per SD spec section 7.3.3.3, when a read cannot return
         * data the card sends a Data Error Token instead of a data block.
         * The token format is 0000 ERRC (low nibble = error bits mirroring
         * R2). Logging it gives much better diagnostics than a bare
         * "token != 0xFE" timeout. */
        if ((token & 0xF0) == 0x00) {
            ESP_LOGE(TAG, "Data error token received: 0x%02X", token);
        } else if (token != 0xFF) {
            ESP_LOGE(TAG, "Unexpected read token: 0x%02X", token);
        }
        return 0;
    }

    if (btr == SD_READ_SECTOR_BYTES) {
        if (!hspi_read_sector_fifo64(buff)) {
            return 0;
        }
    } else {
        for (UINT i = 0; i < btr; i++) {
            if (!spi_rw_byte(0xFF, &buff[i])) {
                return 0;
            }
        }
    }

    uint8_t crc_hi, crc_lo;
    if (!spi_rw_byte(0xFF, &crc_hi) || !spi_rw_byte(0xFF, &crc_lo)) {
        return 0;
    }
#ifdef SD_DATA_CRC16_CALC_ON
    uint16_t crc_rcvd = (uint16_t)(((uint16_t)crc_hi << 8) | crc_lo);
    uint16_t crc_calc = crc16(buff, btr);
    if (crc_rcvd != crc_calc) {
        ESP_LOGE(TAG, "Read CRC16 mismatch! Calc: %04X, Rcvd: %04X", crc_calc, crc_rcvd);
        return 0;
    }
#endif

    return 1;
}

static int xmit_datablock(const BYTE *buff, BYTE token)
{
    if (!wait_ready(SD_WAIT_READY_MS)) {
        return 0;
    }

    spi_send(token);

    if (token != 0xFD) {
        if (buff == NULL) {
            return 0;
        }
        for (int i = 0; i < 512; i++) {
            spi_send(buff[i]);
        }

        uint16_t crc = crc16(buff, 512);
        spi_send((uint8_t)(crc >> 8));
        spi_send((uint8_t)crc);

        uint8_t resp = spi_recv();
        if ((resp & 0x1F) != 0x05) {
            ESP_LOGE(TAG, "Write rejected by card, resp=0x%02X", resp);
            return 0;
        }
    } else {
        if (!wait_ready(SD_WAIT_READY_MS)) {
            ESP_LOGE(TAG, "Card busy after STOP token");
            return 0;
        }
    }
    return 1;
}

static void send_cmd_frame(BYTE cmd, DWORD arg)
{
    uint8_t frame[5];
    frame[0] = (uint8_t)(0x40 | cmd);
    frame[1] = (BYTE)(arg >> 24);
    frame[2] = (BYTE)(arg >> 16);
    frame[3] = (BYTE)(arg >> 8);
    frame[4] = (BYTE)arg;

    uint8_t crc = crc7(frame, 5);

    for (int i = 0; i < 5; i++) {
        spi_send(frame[i]);
    }
    spi_send(crc);
}

static BYTE send_cmd(BYTE cmd, DWORD arg)
{
    BYTE n, res;

    if (cmd & 0x80) {
        cmd &= 0x7F;
        res = send_cmd(CMD55, 0);
        if (res > 1) {
            return res;
        }
    }

    if (cmd != CMD0 && cmd != CMD12) {
        deselect();
        if (!select_card()) {
            return 0xFF;
        }
    }

    send_cmd_frame(cmd, arg);

    if (cmd == CMD12) {
        spi_recv();
    }

    n = 10;
    do {
        res = spi_recv();
    } while ((res & 0x80) && --n);

    return res;
}

/* --- FatFs DiskIO --- */

/* Initialization only: like TLSR, assert CS and send the frame immediately.
 * Read R7/R3 with CS still low, then release CS and output one 0xFF byte.
 * Keep the regular select_card/wait_ready path for data I/O. */
static BYTE init_send_cmd(BYTE cmd, DWORD arg, BYTE *tail, BYTE tail_r1)
{
    cs_low();
    send_cmd_frame(cmd, arg);

    BYTE r1 = 0xFF;
    for (unsigned i = 0; i < 10; ++i) {
        r1 = spi_recv();
        if ((r1 & 0x80) == 0) {
            break;
        }
    }
    if (tail && r1 == tail_r1) {
        for (unsigned i = 0; i < 4; ++i) {
            tail[i] = spi_recv();
        }
    }
    deselect();
    return r1;
}

static BYTE init_poll_cmd(BYTE cmd, DWORD arg, BYTE *prefix, bool *cmd_sent)
{
    *prefix = 0xFF;
    *cmd_sent = true;
    if (cmd == ACMD41) {
        *prefix = init_send_cmd(CMD55, 0, NULL, 0);
        if (*prefix > 1) {
            *cmd_sent = false;
            return *prefix;
        }
        cmd &= 0x7F;
    }
    return init_send_cmd(cmd, arg, NULL, 0);
}

static bool init_wait_ready(BYTE cmd, DWORD arg, TickType_t t0)
{
    const char *name = cmd == ACMD41 ? "ACMD41" : "CMD1";
    BYTE reply, prefix;
    bool cmd_sent;
    unsigned tries = 0;
    do {
        reply = init_poll_cmd(cmd, arg, &prefix, &cmd_sent);
        ++tries;
        if (reply == 0) {
            return true;
        }
        TickType_t elapsed = xTaskGetTickCount() - t0;
        if (elapsed >= MS_TO_TICKS_SAFE(SD_INIT_TIMEOUT_MS)) {
            if (!cmd_sent) {
                ESP_LOGE(TAG, "INIT %s timeout after %u attempts: CMD55 R1=0x%02X, command not sent",
                         name, tries, (unsigned)prefix);
            } else {
                ESP_LOGE(TAG, "INIT %s timeout after %u attempts: R1=0x%02X",
                         name, tries, (unsigned)reply);
            }
            return false;
        }
        if (elapsed >= 1) {
            vTaskDelay(1);
        }
    } while (true);
}

static DSTATUS ff_sd_spi_initialize(BYTE pdrv)
{
    BYTE n, ty, cmd, ocr[4];
    TickType_t t0;

    if (pdrv != 0) {
        return STA_NOINIT;
    }
    if (s_spi_mutex == NULL || cs_pin == GPIO_NUM_MAX) {
        return STA_NOINIT;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return STA_NOINIT;
    }

    /* Early-out под мьютексом — нет TOCTOU с unregister */
    if (!(Stat & STA_NOINIT)) {
        xSemaphoreGive(s_spi_mutex);
        return Stat;
    }

    spi_set_speed(false);
    cs_high();
    /* Give the card time to power up, then send 80 clocks with CS high. */
    vTaskDelay(MS_TO_TICKS_SAFE(20));
    for (n = 10; n; n--) {
        spi_send(0xFF);
    }

    ty = 0;
    {
        BYTE cmd0_retry, reply = 0xFF;
        for (cmd0_retry = SD_CMD0_RETRIES; cmd0_retry; cmd0_retry--) {
            /* TLSR sends the command immediately after asserting CS. */
            cs_low();
            reply = send_cmd(CMD0, 0);
            if (reply == 0x01) {
                break;
            }
            deselect();
            vTaskDelay(1);
        }
        if (cmd0_retry == 0) {
            ESP_LOGE(TAG, "CMD0 failed after %d attempts: last R1=0x%02X",
                     SD_CMD0_RETRIES, (unsigned)reply);
            goto init_fail;
        }
    }
    deselect();

    BYTE cmd8_r1 = 0xFF;
    for (unsigned attempt = 1; attempt <= 3; ++attempt) {
        cmd8_r1 = init_send_cmd(CMD8, 0x1AA, ocr, 0x01);
        if ((cmd8_r1 & 0x80) == 0) {
            break;
        }
        if (attempt < 3) {
            vTaskDelay(1);
        }
    }
    t0 = xTaskGetTickCount();

    if (cmd8_r1 == 1) {
        if (ocr[2] == 0x01 && ocr[3] == 0xAA) {
#ifdef SD_DATA_CRC16_CALC_ON
            BYTE crc_reply = init_send_cmd(CMD59, 1, NULL, 0);
            if (crc_reply > 1) {
                ESP_LOGW(TAG, "INIT CMD59 R1=0x%02X", (unsigned)crc_reply);
            }
#endif
            if (init_wait_ready(ACMD41, 1UL << 30, t0)) {
                BYTE cmd58_r1 = init_send_cmd(CMD58, 0, ocr, 0);
                if (cmd58_r1 == 0) {
                    ty = (ocr[0] & 0x40) ? (CT_SD2 | CT_BLOCK) : CT_SD2;
                } else {
                    ESP_LOGE(TAG, "INIT CMD58 failed: R1=0x%02X", (unsigned)cmd58_r1);
                }
            }
        } else {
            ESP_LOGE(TAG, "INIT CMD8: expected R7 suffix 01 AA, got %02X %02X",
                     (unsigned)ocr[2], (unsigned)ocr[3]);
        }
    } else if (cmd8_r1 == 0x05) {
#ifdef SD_DATA_CRC16_CALC_ON
        BYTE crc_reply = init_send_cmd(CMD59, 1, NULL, 0);
        if (crc_reply > 1) {
            ESP_LOGW(TAG, "INIT CMD59 R1=0x%02X", (unsigned)crc_reply);
        }
#endif
        BYTE prefix;
        bool sent;
        BYTE probe = init_poll_cmd(ACMD41, 0, &prefix, &sent);
        if (probe <= 1) {
            ty = CT_SD1;
            cmd = ACMD41;
        } else if (probe == 0x05) {
            ty = CT_MMC;
            cmd = CMD1;
        } else if (sent) {
            ESP_LOGE(TAG, "INIT legacy ACMD41 failed: R1=0x%02X", (unsigned)probe);
        } else {
            ESP_LOGE(TAG, "INIT legacy CMD55 failed: R1=0x%02X", (unsigned)prefix);
        }
        if (ty && !init_wait_ready(cmd, 0, t0)) {
            ty = 0;
        }
    } else {
        ESP_LOGE(TAG, "INIT CMD8 failed: R1=0x%02X, no legacy fallback", (unsigned)cmd8_r1);
    }

    if (ty && !(ty & CT_BLOCK)) {
        BYTE cmd16_r1 = init_send_cmd(CMD16, 512, NULL, 0);
        if (cmd16_r1 != 0) {
            ESP_LOGE(TAG, "INIT CMD16 failed: R1=0x%02X", (unsigned)cmd16_r1);
            ty = 0;
        }
    }

    CardType = ty;
    deselect();

    if (ty) {
        /* Сбрасываем NOINIT и PROTECT, PROTECT выставим по CMD13 */
        Stat = (DSTATUS)(Stat & (DSTATUS)~(STA_NOINIT | STA_PROTECT));
        spi_set_speed(true);

        BYTE r1_lock = send_cmd(CMD13, 0);
        BYTE r2_lock = spi_recv();
        deselect();
        if (r1_lock <= 1 && (r2_lock & 0x01)) {
            Stat |= STA_PROTECT;
            ESP_LOGW(TAG, "SD card is password-locked! Unlock before mount/IO.");
        }
    } else {
init_fail:
        Stat = STA_NOINIT;
        CardType = 0;
        ESP_LOGE(TAG, "SD card initialization failed");
    }

    xSemaphoreGive(s_spi_mutex);
    return Stat;
}

static DSTATUS ff_sd_spi_status(BYTE pdrv)
{
    if (pdrv != 0) {
        return STA_NOINIT;
    }
    return Stat;
}

static DRESULT ff_sd_spi_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count)
{
    if (pdrv != 0 || !count) {
        return RES_PARERR;
    }
    if (s_spi_mutex == NULL) {
        return RES_NOTRDY;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return RES_ERROR;
    }

    /* Bug #5 fix: check Stat UNDER the mutex. Previously the checks were
     * done before xSemaphoreTake, creating a TOCTOU window where another
     * task could call sd_spi_diskio_unregister() (Stat = STA_NOINIT) or
     * sd_spi_unlock() (Stat &= ~STA_PROTECT) between the check and the
     * mutex acquisition. Now the checks are atomic with respect to other
     * API entries. */
    if (Stat & STA_NOINIT) {
        xSemaphoreGive(s_spi_mutex);
        return RES_NOTRDY;
    }
    /* SD: data read is forbidden when CARD_IS_LOCKED */
    if (Stat & STA_PROTECT) {
        xSemaphoreGive(s_spi_mutex);
        return RES_WRPRT;
    }

    if (!(CardType & CT_BLOCK)) {
        sector *= 512;
    }

    if (count == 1) {
        /* Bug #17 fix: retry single-block read up to 3 times on transient
         * failures (CRC mismatch, read token timeout, SPI glitch). Cheap
         * cards and long wires occasionally produce single-bit errors that
         * a retry resolves. Multi-block reads are not retried here because
         * resuming mid-stream is complex; the caller can retry the whole
         * operation at a higher level. */
        int retries = 3;
        while (retries-- > 0) {
            if ((send_cmd(CMD17, sector) == 0) && rcvr_datablock(buff, 512)) {
                count = 0;
                break;
            }
            if (retries > 0) {
                ESP_LOGW(TAG, "CMD17 read retry left: %d", retries);
                deselect();
                vTaskDelay(1);
                if (!select_card()) {
                    break;
                }
            }
        }
        /* Bug #16 fix: if all 3 retries failed, the card is most likely
         * gone (physically removed, SPI bus dead, or persistent media
         * fault). Mark it as not-initialized so the next operation forces
         * a fresh disk_initialize() instead of hammering a dead card.
         * Done only after retries are exhausted to avoid flapping on
         * transient single-bit errors. */
        if (count) {
            ESP_LOGE(TAG, "Fatal: CMD17 read failed after retries, marking card not initialized");
            Stat |= STA_NOINIT;
        }
    } else {
        if (send_cmd(CMD18, sector) == 0) {
            /* Bug #6 fix: yield CPU every 16 blocks so the FreeRTOS task
             * watchdog doesn't trip on long multi-block reads. Without this,
             * reading a large file (e.g. 1 MB = 2048 blocks) would hog the
             * CPU for hundreds of milliseconds on a 160 MHz ESP8266. */
            UINT blocks_done = 0;
            do {
                if (!rcvr_datablock(buff, 512)) {
                    count = 1;
                    break;
                }
                buff += 512;
                if ((++blocks_done % 16) == 0) {
                    vTaskDelay(1);
                }
            } while (--count);
            BYTE stop_r1 = send_cmd(CMD12, 0);
            /* Attempt to let the card leave busy even if its R1 was bad. */
            bool ready = wait_ready(SD_WAIT_READY_MS);
            if (stop_r1 != 0 || !ready) {
                ESP_LOGE(TAG, "CMD12 stop failed: R1=0x%02X ready=%u",
                         (unsigned)stop_r1, (unsigned)ready);
                count = 1;
            }
        }
    }
    deselect();

    xSemaphoreGive(s_spi_mutex);
    return count ? RES_ERROR : RES_OK;
}

static DRESULT ff_sd_spi_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count)
{
    if (pdrv != 0 || !count) {
        return RES_PARERR;
    }
    if (s_spi_mutex == NULL) {
        return RES_NOTRDY;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return RES_ERROR;
    }

    /* Bug #5 fix: check Stat UNDER the mutex (TOCTOU). See ff_sd_spi_read. */
    if (Stat & STA_NOINIT) {
        xSemaphoreGive(s_spi_mutex);
        return RES_NOTRDY;
    }
    if (Stat & STA_PROTECT) {
        xSemaphoreGive(s_spi_mutex);
        return RES_WRPRT;
    }

    if (!(CardType & CT_BLOCK)) {
        sector *= 512;
    }

    if (count == 1) {
        if ((send_cmd(CMD24, sector) == 0) && xmit_datablock(buff, 0xFE)) {
            count = 0;
        } else {
            /* Bug #16 fix: single-block write failed — card is likely gone.
             * Mark not-initialized so the next operation re-initializes. */
            ESP_LOGE(TAG, "Fatal: CMD24 write failed, marking card not initialized");
            Stat |= STA_NOINIT;
        }
    } else {
        if (CardType & CT_SDC) {
            /* Bug #14 fix: log ACMD23 (pre-erase) failures. ACMD23 is an
             * optimization, not mandatory — a failure here should not abort
             * the write, but logging it helps diagnose slow writes on cards
             * that don't support pre-erase. */
            BYTE acmd23_res = send_cmd(ACMD23, count);
            if (acmd23_res > 1) {
                ESP_LOGW(TAG, "ACMD23 pre-erase failed: 0x%02X (continuing)", acmd23_res);
            }
        }
        if (send_cmd(CMD25, sector) == 0) {
            /* Bug #6 fix: yield CPU every 16 blocks during multi-block write.
             * See ff_sd_spi_read for rationale. */
            UINT blocks_done = 0;
            do {
                if (!xmit_datablock(buff, 0xFC)) {
                    count = 1;
                    break;
                }
                buff += 512;
                if ((++blocks_done % 16) == 0) {
                    vTaskDelay(1);
                }
            } while (--count);
            if (!xmit_datablock(NULL, 0xFD)) {
                count = 1;
            }
        }
    }
    deselect();

    xSemaphoreGive(s_spi_mutex);
    return count ? RES_ERROR : RES_OK;
}

static DRESULT ff_sd_spi_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    DRESULT res = RES_ERROR;
    BYTE n, csd[16];
    DWORD *dp, st, ed, csize;

    if (pdrv != 0) {
        return RES_PARERR;
    }
    if (s_spi_mutex == NULL) {
        return RES_NOTRDY;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return RES_ERROR;
    }

    /* Bug #5 fix: check Stat UNDER the mutex (TOCTOU). See ff_sd_spi_read. */
    if (Stat & STA_NOINIT) {
        xSemaphoreGive(s_spi_mutex);
        return RES_NOTRDY;
    }

    switch (cmd) {
    case CTRL_SYNC:
        if (select_card()) {
            res = RES_OK;
        }
        break;

    case GET_SECTOR_COUNT:
        if (buff == NULL) {
            res = RES_PARERR;
            break;
        }
        if ((send_cmd(CMD9, 0) == 0) && rcvr_datablock(csd, 16)) {
            if ((csd[0] >> 6) == 1) {
                csize = csd[9] + ((WORD)csd[8] << 8) +
                        ((DWORD)(csd[7] & 63) << 16) + 1;
                *(DWORD *)buff = csize << 10;
            } else {
                n = (BYTE)((csd[5] & 15) + ((csd[10] & 128) >> 7) +
                           ((csd[9] & 3) << 1) + 2);
                csize = (csd[8] >> 6) + ((WORD)csd[7] << 2) +
                        ((WORD)(csd[6] & 3) << 10) + 1;
                if (n < 9) {
                    ESP_LOGE(TAG, "Invalid CSD: block_len=%d (min=9)", n);
                    break;
                }
                *(DWORD *)buff = csize << (n - 9);
            }
            res = RES_OK;
        }
        break;

    case GET_SECTOR_SIZE:
        if (buff == NULL) {
            res = RES_PARERR;
            break;
        }
        *(WORD *)buff = 512;
        res = RES_OK;
        break;

    case GET_BLOCK_SIZE:
        if (buff == NULL) {
            res = RES_PARERR;
            break;
        }
        if (CardType & CT_SD2) {
            BYTE sdst[64];
            if (send_cmd(ACMD13, 0) == 0) {
                spi_recv();
                if (rcvr_datablock(sdst, 64)) {
                    *(DWORD *)buff = 16UL << (sdst[10] >> 4);
                    res = RES_OK;
                }
            }
        } else {
            if ((send_cmd(CMD9, 0) == 0) && rcvr_datablock(csd, 16)) {
                if (CardType & CT_SD1) {
                    unsigned shift = (unsigned)(csd[13] >> 6);
                    if (shift == 0) {
                        ESP_LOGE(TAG, "Invalid CSD SECTOR_SIZE field (shift=0)");
                        break;
                    }
                    *(DWORD *)buff = (((csd[10] & 63) << 1) +
                                      ((WORD)(csd[11] & 128) >> 7) + 1)
                                     << (shift - 1);
                } else {
                    *(DWORD *)buff = ((WORD)((csd[10] & 124) >> 2) + 1) *
                                     (((csd[11] & 3) << 3) +
                                      ((csd[11] & 224) >> 5) + 1);
                }
                res = RES_OK;
            }
        }
        break;

    case CTRL_TRIM:
        if (buff == NULL) {
            res = RES_PARERR;
            break;
        }
        if (Stat & STA_PROTECT) {
            res = RES_WRPRT;
            break;
        }
        if (!(CardType & CT_SDC)) {
            res = RES_PARERR;
            break;
        }
        dp = (DWORD *)buff;
        st = dp[0];
        ed = dp[1];
        if (!(CardType & CT_BLOCK)) {
            st *= 512;
            ed *= 512;
        }
        if (send_cmd(CMD32, st) == 0 &&
            send_cmd(CMD33, ed) == 0 &&
            send_cmd(CMD38, 0) == 0) {
            if (wait_ready(SD_TRIM_TIMEOUT_MS)) {
                res = RES_OK;
            } else {
                ESP_LOGE(TAG, "CTRL_TRIM timeout");
            }
        }
        break;

    default:
        res = RES_PARERR;
        break;
    }

    deselect();
    xSemaphoreGive(s_spi_mutex);
    return res;
}

static const ff_diskio_impl_t sd_spi_impl = {
    .init = &ff_sd_spi_initialize,
    .status = &ff_sd_spi_status,
    .read = &ff_sd_spi_read,
    .write = &ff_sd_spi_write,
    .ioctl = &ff_sd_spi_ioctl
};

/* ─── CMD42 (caller holds s_spi_mutex) ─── */

static esp_err_t sd_do_lock_unlock_locked(uint8_t control,
                                          const uint8_t *pwd1, uint8_t len1,
                                          const uint8_t *pwd2, uint8_t len2,
                                          sd_lock_expect_t expect)
{
    esp_err_t ret = ESP_FAIL;

    if (Stat & STA_NOINIT) {
        ESP_LOGE(TAG, "CMD42: card not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    if (len1 > SD_PWD_MAX_LEN || len2 > SD_PWD_MAX_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((len1 > 0 && pwd1 == NULL) || (len2 > 0 && pwd2 == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(s_cmd42_block, 0, sizeof(s_cmd42_block));
    s_cmd42_block[0] = control;
    s_cmd42_block[1] = (uint8_t)(len1 + len2);

    uint8_t *p = s_cmd42_block + 2;
    if (len1 && pwd1) {
        memcpy(p, pwd1, len1);
        p += len1;
    }
    if (len2 && pwd2) {
        memcpy(p, pwd2, len2);
    }

    BYTE res = send_cmd(CMD42, 0);
    if (res != 0x00) {
        ESP_LOGE(TAG, "CMD42 rejected, R1=0x%02X", res);
        deselect();
        goto cmd42_exit;
    }

    if (!xmit_datablock(s_cmd42_block, 0xFE)) {
        ESP_LOGE(TAG, "CMD42 data block send failed");
        deselect();
        goto cmd42_exit;
    }

    if (!wait_ready(SD_CMD42_TIMEOUT_MS)) {
        ESP_LOGW(TAG, "CMD42: card busy timeout");
        deselect();
        ret = ESP_ERR_TIMEOUT;
        goto cmd42_exit;
    }

    deselect();

    BYTE r1 = send_cmd(CMD13, 0);
    BYTE r2 = spi_recv();
    deselect();

    /* Bug #2 fix: comprehensive R2 status check.
     * Order matters: R1 error first, then R2 error mask, then
     * LOCK_UNLOCK_FAILED (password/sequence error), then verify the
     * expected post-operation locked state. */
    if (r1 > 1) {
        ESP_LOGE(TAG, "CMD42 status bad R1=0x%02X R2=0x%02X", r1, r2);
        ret = ESP_FAIL;
    } else if (r2 & SD_R2_ERROR_MASK) {
        ESP_LOGE(TAG, "CMD42 status error bits set, R2=0x%02X", r2);
        ret = ESP_FAIL;
    } else if (r2 & SD_R2_LOCK_UNLOCK_FAILED) {
        ESP_LOGE(TAG, "CMD42 lock/unlock failed (password/sequence error), R2=0x%02X", r2);
        ret = ESP_ERR_INVALID_ARG;
    } else if (expect == SD_LOCK_EXPECT_UNLOCKED && (r2 & SD_R2_CARD_IS_LOCKED)) {
        ESP_LOGE(TAG, "Card still locked after CMD42, R2=0x%02X", r2);
        ret = ESP_ERR_INVALID_ARG;
    } else if (expect == SD_LOCK_EXPECT_LOCKED && !(r2 & SD_R2_CARD_IS_LOCKED)) {
        ESP_LOGE(TAG, "Card not locked after LOCK command, R2=0x%02X", r2);
        ret = ESP_FAIL;
    } else {
        ret = ESP_OK;
    }

cmd42_exit:
    /* Bug #3 fix: wipe the CMD42 payload (which contains the password) from
     * the static buffer as soon as the operation finishes — success or
     * failure. Reduces the window during which the password lives in RAM. */
    memset(s_cmd42_block, 0, sizeof(s_cmd42_block));
    return ret;
}

/* ─── Password API ─── */

bool sd_spi_is_locked(BYTE pdrv)
{
    if (pdrv != 0 || (Stat & STA_NOINIT) || s_spi_mutex == NULL) {
        return false;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        ESP_LOGW(TAG, "sd_spi_is_locked: mutex timeout");
        return false;
    }

    BYTE r1 = send_cmd(CMD13, 0);
    BYTE r2 = spi_recv();
    deselect();

    xSemaphoreGive(s_spi_mutex);
    return (r1 <= 1) && ((r2 & 0x01) != 0);
}

esp_err_t sd_spi_unlock(BYTE pdrv, const uint8_t *password, uint8_t pwd_len)
{
    if (pdrv != 0 || !password || pwd_len == 0 || pwd_len > SD_PWD_MAX_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_spi_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    ESP_LOGI(TAG, "Unlocking SD card...");
    esp_err_t ret = sd_do_lock_unlock_locked(0x00, password, pwd_len, NULL, 0,
                                             SD_LOCK_EXPECT_UNLOCKED);
    if (ret == ESP_OK) {
        Stat &= (DSTATUS)~STA_PROTECT;
        ESP_LOGI(TAG, "SD card unlocked successfully");
    } else {
        ESP_LOGE(TAG, "SD card unlock failed (wrong password?)");
    }

    xSemaphoreGive(s_spi_mutex);
    return ret;
}

esp_err_t sd_spi_lock(BYTE pdrv, const uint8_t *password, uint8_t pwd_len)
{
    if (pdrv != 0 || !password || pwd_len == 0 || pwd_len > SD_PWD_MAX_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_spi_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    ESP_LOGI(TAG, "Locking SD card...");
    esp_err_t ret = sd_do_lock_unlock_locked(SD_LOCK_LOCK, password, pwd_len, NULL, 0,
                                             SD_LOCK_EXPECT_LOCKED);
    if (ret == ESP_OK) {
        Stat |= STA_PROTECT;
        ESP_LOGI(TAG, "SD card locked successfully");
    }

    xSemaphoreGive(s_spi_mutex);
    return ret;
}

esp_err_t sd_spi_set_password(BYTE pdrv,
                              const uint8_t *old_pwd, uint8_t old_len,
                              const uint8_t *new_pwd, uint8_t new_len)
{
    if (pdrv != 0 || !new_pwd || new_len == 0 || new_len > SD_PWD_MAX_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    if (old_len > SD_PWD_MAX_LEN || (old_len > 0 && old_pwd == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_spi_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    ESP_LOGI(TAG, "Setting SD card password...");
    esp_err_t ret = sd_do_lock_unlock_locked(SD_LOCK_SET_PWD, old_pwd, old_len, new_pwd, new_len,
                                             SD_LOCK_EXPECT_DONT_CARE);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "SD card password set successfully");
    }

    xSemaphoreGive(s_spi_mutex);
    return ret;
}

esp_err_t sd_spi_clear_password(BYTE pdrv, const uint8_t *password, uint8_t pwd_len)
{
    if (pdrv != 0 || !password || pwd_len == 0 || pwd_len > SD_PWD_MAX_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_spi_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    ESP_LOGI(TAG, "Clearing SD card password...");
    esp_err_t ret = sd_do_lock_unlock_locked(SD_LOCK_CLR_PWD, password, pwd_len, NULL, 0,
                                             SD_LOCK_EXPECT_UNLOCKED);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "SD card password cleared successfully");
    }

    xSemaphoreGive(s_spi_mutex);
    return ret;
}

esp_err_t sd_spi_force_erase(BYTE pdrv)
{
    if (pdrv != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_spi_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    ESP_LOGW(TAG, "*** FORCE ERASE: ALL DATA ON SD CARD WILL BE LOST! ***");
    esp_err_t ret = sd_do_lock_unlock_locked(SD_LOCK_ERASE, NULL, 0, NULL, 0,
                                             SD_LOCK_EXPECT_UNLOCKED);
    if (ret == ESP_OK) {
        Stat &= (DSTATUS)~STA_PROTECT;
        ESP_LOGI(TAG, "SD card force erase complete. Card is now unlocked.");
    } else if (ret == ESP_ERR_INVALID_ARG) {
        /* Bug #12 fix: per SD spec 4.3.7.3, force erase on an unlocked card
         * fails with LOCK_UNLOCK_FAILED. The R2 check now maps this to
         * ESP_ERR_INVALID_ARG — give the caller a clear diagnostic instead
         * of a generic "failed". */
        ESP_LOGE(TAG, "Force erase rejected (card not locked, or LOCK_UNLOCK_FAILED). "
                      "Per spec, force erase only works on a locked card.");
    }

    xSemaphoreGive(s_spi_mutex);
    return ret;
}

/* ─── Уровень 0: SPI шина ─── */

esp_err_t sd_spi_bus_init(void)
{
    /* Bug #15 fix (variant A): the mutex is created once and never deleted.
     * Previously bus_deinit deleted the mutex while another task might be
     * blocked in xSemaphoreTake — a use-after-free. Variant A keeps the
     * mutex alive for the whole program lifetime (one SD disk on ESP8266,
     * so the single mutex is fine) and only cycles the SPI hardware. */
    if (s_spi_mutex == NULL) {
        /* КОНТРАКТ: однопоточный стартап (app_main) до рабочих задач */
        s_spi_mutex = xSemaphoreCreateMutex();
        if (s_spi_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    /* Hardware already initialized — nothing to do. */
    if (s_hw_initialized) {
        return ESP_OK;
    }

    spi_config_t spi_cfg;
    memset(&spi_cfg, 0, sizeof(spi_cfg));
    spi_cfg.interface.val = SPI_DEFAULT_INTERFACE;
    spi_cfg.interface.cs_en = 0;
    spi_cfg.mode = SPI_MASTER_MODE;
    spi_cfg.clk_div = SPI_2MHz_DIV;

    esp_err_t err = spi_init(HSPI_HOST, &spi_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_init(HSPI) failed: %s", esp_err_to_name(err));
        /* Bug #15: do NOT delete the mutex on failure — keep it for a retry. */
        return err;
    }

    /* SDK configures the HSPI pins. Poll W0 in full duplex, without
     * separate CMD/ADDR/DUMMY/MISO phases. In particular, keep USR_MISO
     * clear: enabling it reproduced the CMD8 failure on ESP8285. */
    SPI1.ctrl.val = 0;
    SPI1.ctrl1.val = 0;
    SPI1.ctrl2.val = 0;
    SPI1.user.val = 0;
    SPI1.user.duplex = 1;
    SPI1.user.ck_i_edge = 1;
    SPI1.user.usr_mosi = 1;
    SPI1.user1.val = 0;
    hspi_set_data_bitlen(7);
    s_hspi_fifo_length = false;
    SPI1.pin.ck_idle_edge = 0;
    SPI1.pin.cs0_dis = 1;
    SPI1.pin.cs1_dis = 1;
    SPI1.pin.cs2_dis = 1;
    s_hw_initialized = true;
    return ESP_OK;
}

esp_err_t sd_spi_bus_deinit(void)
{
    if (s_spi_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        ESP_LOGE(TAG, "Cannot deinit bus — SPI operations in progress");
        return ESP_ERR_TIMEOUT;
    }

    if (s_disk_registered) {
        xSemaphoreGive(s_spi_mutex);
        ESP_LOGE(TAG, "Cannot deinit HSPI while the SD disk is registered");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ESP_OK;
    if (s_hw_initialized) {
        /* SDK spi_deinit() waits on USR without its own timeout. */
        if (!hspi_wait_idle()) {
            err = ESP_ERR_TIMEOUT;
        } else {
            err = spi_deinit(HSPI_HOST);
            if (err == ESP_OK) {
                s_hw_initialized = false;
            }
        }
    }

    /* Bug #15 fix (variant A): do NOT delete the mutex. It stays alive for
     * the whole program lifetime so a future bus_init() can reinitialize the
     * SPI hardware without races. Previously this code gave the mutex and
     * then vSemaphoreDelete'd it — a use-after-free if another task was
     * blocked in xSemaphoreTake at the same time. */
    xSemaphoreGive(s_spi_mutex);

    return err;
}

/* ─── Уровень 1: Диск ─── */

esp_err_t sd_spi_diskio_register(BYTE pdrv, const sd_spi_config_t *config)
{
    if (pdrv != 0 || config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (config->cs_io_num < 0 || config->cs_io_num >= GPIO_NUM_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_spi_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    if (!s_hw_initialized || s_disk_registered) {
        xSemaphoreGive(s_spi_mutex);
        return ESP_ERR_INVALID_STATE;
    }

    cs_pin = config->cs_io_num;

    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << cs_pin),
        .pull_down_en = 0,
        .pull_up_en = 1
    };
    /* Bug #4 fix: check gpio_config() result. Previously a failure (invalid
     * pin, pin already in use by another peripheral, GPIO16 quirks) was
     * silently ignored and the driver proceeded to toggle an unconfigured
     * pin, leading to mysterious SPI timeouts during card init. */
    esp_err_t gpio_err = gpio_config(&io_conf);
    if (gpio_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure CS GPIO%d: %s",
                 cs_pin, esp_err_to_name(gpio_err));
        cs_pin = GPIO_NUM_MAX;
        xSemaphoreGive(s_spi_mutex);
        return gpio_err;
    }
    gpio_err = gpio_set_level(cs_pin, 1);
    if (gpio_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set CS GPIO%d high: %s",
                 cs_pin, esp_err_to_name(gpio_err));
        cs_pin = GPIO_NUM_MAX;
        xSemaphoreGive(s_spi_mutex);
        return gpio_err;
    }

    ff_diskio_register(pdrv, &sd_spi_impl);
    s_disk_registered = true;
    xSemaphoreGive(s_spi_mutex);
    return ESP_OK;
}

static esp_err_t sd_diskio_unregister_checked(BYTE pdrv)
{
    if (pdrv != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_spi_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(SD_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    if (s_disk_registered && cs_pin != GPIO_NUM_MAX && !(Stat & STA_NOINIT)) {
        if (select_card()) {
            deselect();
        } else {
            ESP_LOGW(TAG, "SD card not ready before unregister");
        }
    }

    if (s_disk_registered) {
        ff_diskio_unregister(pdrv);
        s_disk_registered = false;
    }

    /* CS deasserted: input + pull-up (не floating low) */
    if (cs_pin != GPIO_NUM_MAX) {
        gpio_set_level(cs_pin, 1);
        gpio_config_t io_conf = {
            .intr_type = GPIO_INTR_DISABLE,
            .mode = GPIO_MODE_INPUT,
            .pin_bit_mask = (1ULL << cs_pin),
            .pull_down_en = 0,
            .pull_up_en = 1
        };
        gpio_config(&io_conf);
    }
    cs_pin = GPIO_NUM_MAX;

    Stat = STA_NOINIT;
    CardType = 0;

    xSemaphoreGive(s_spi_mutex);
    return ESP_OK;
}

void sd_spi_diskio_unregister(BYTE pdrv)
{
    /* Compatibility API for manually registered disks. A VFS-owned disk
     * must go through esp_vfs_fat_sd_spi_unmount(). */
    esp_err_t err = s_mount_stage != SD_MOUNT_NONE
                        ? ESP_ERR_INVALID_STATE : sd_diskio_unregister_checked(pdrv);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SD disk unregister failed: %s", esp_err_to_name(err));
    }
}

/* ─── Уровень 2: VFS ─── */

static esp_err_t sd_mount_cleanup(BYTE pdrv)
{
    char drv[3] = {(char)('0' + pdrv), ':', 0};
    if (s_mount_stage == SD_MOUNT_FAT) {
        FRESULT res = f_mount(NULL, drv, 0);
        if (res != FR_OK) {
            ESP_LOGE(TAG, "Failed to detach FATFS (%d)", res);
            return ESP_FAIL;
        }
        s_mount_stage = SD_MOUNT_VFS;
    }
    if (s_mount_stage == SD_MOUNT_VFS) {
        esp_err_t err = esp_vfs_fat_unregister_path(s_mount_path);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "VFS unregister failed: %s", esp_err_to_name(err));
            return err;
        }
        s_mount_stage = SD_MOUNT_DISK;
    }
    if (s_mount_stage == SD_MOUNT_DISK) {
        esp_err_t err = sd_diskio_unregister_checked(pdrv);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "SD disk unregister failed: %s", esp_err_to_name(err));
            return err;
        }
        s_mount_stage = SD_MOUNT_BUS;
    }
    if (s_mount_stage == SD_MOUNT_BUS) {
        if (s_mount_owns_bus) {
            esp_err_t err = sd_spi_bus_deinit();
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "HSPI deinit failed: %s", esp_err_to_name(err));
                return err;
            }
        }
        s_mount_stage = SD_MOUNT_NONE;
        s_mount_owns_bus = false;
        s_mount_path[0] = '\0';
    }
    return ESP_OK;
}

esp_err_t esp_vfs_fat_sd_spi_mount(const char *base_path, BYTE pdrv,
                                   const sd_spi_config_t *config,
                                   size_t max_files)
{
    if (base_path == NULL || config == NULL || max_files == 0 || pdrv != 0 ||
        strlen(base_path) >= sizeof(s_mount_path)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_mount_stage != SD_MOUNT_NONE) {
        ESP_LOGE(TAG, "SD mount already active or awaiting cleanup — unmount first");
        return ESP_ERR_INVALID_STATE;
    }

    bool owns_bus = !s_hw_initialized;
    esp_err_t err = sd_spi_bus_init();
    if (err != ESP_OK) {
        return err;
    }
    strcpy(s_mount_path, base_path); /* length checked above */
    s_mount_stage = SD_MOUNT_BUS;
    s_mount_owns_bus = owns_bus;

    err = sd_spi_diskio_register(pdrv, config);
    if (err != ESP_OK) {
        goto rollback;
    }
    s_mount_stage = SD_MOUNT_DISK;

    /*
     * FatFs R0.13c: f_mount НЕ возвращает FR_WRITE_PROTECTED из‑за STA_PROTECT.
     * Инициализация + unlock — ДО esp_vfs_fat_register / f_mount.
     */
    DSTATUS st = disk_initialize(pdrv);
    if (st & STA_NOINIT) {
        ESP_LOGE(TAG, "disk_initialize failed");
        err = ESP_FAIL;
        goto rollback;
    }

    if (st & STA_PROTECT) {
        ESP_LOGW(TAG, "SD card is password-locked");
        /* Bug #11 fix: distinguish "no password provided" (INVALID_STATE —
         * caller forgot to set config->password) from "password too long"
         * (INVALID_ARG — caller misconfigured pwd_len). Previously both
         * returned INVALID_STATE, masking configuration bugs. */
        if (config->pwd_len > SD_PWD_MAX_LEN) {
            ESP_LOGE(TAG, "SD password too long: %u bytes, max %d",
                     (unsigned)config->pwd_len, SD_PWD_MAX_LEN);
            err = ESP_ERR_INVALID_ARG;
            goto rollback;
        }
        if (config->password && config->pwd_len > 0) {
            ESP_LOGI(TAG, "Attempting unlock (len=%u)...", (unsigned)config->pwd_len);
            err = sd_spi_unlock(pdrv, (const uint8_t *)config->password, config->pwd_len);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Unlock failed: %s", esp_err_to_name(err));
                goto rollback;
            }
            ESP_LOGI(TAG, "SD card unlocked");
        } else {
            ESP_LOGW(TAG, "No password in sd_spi_config_t — cannot unlock");
            err = ESP_ERR_INVALID_STATE;
            goto rollback;
        }
    }

    FATFS *fs = NULL;
    char drv[3] = {(char)('0' + pdrv), ':', 0};

    err = esp_vfs_fat_register(base_path, drv, max_files, &fs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register FATFS (%d)", err);
        goto rollback;
    }

    /* f_mount() can register the pointer before the initial mount fails. */
    s_mount_stage = SD_MOUNT_FAT;
    FRESULT res = f_mount(fs, drv, 1);
    if (res != FR_OK) {
        ESP_LOGE(TAG, "Failed to mount FATFS (%d)", res);
        err = ESP_FAIL;
        goto rollback;
    }

    ESP_LOGI(TAG, "SD Card mounted successfully at %s (HSPI FIFO64: 8 x 64 B per sector, no DMA)", base_path);
    return ESP_OK;

rollback:
    {
        esp_err_t cleanup_err = sd_mount_cleanup(pdrv);
        return cleanup_err == ESP_OK ? err : cleanup_err;
    }
}

esp_err_t esp_vfs_fat_sd_spi_unmount(const char *base_path, BYTE pdrv)
{
    if (base_path == NULL || pdrv != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_mount_stage == SD_MOUNT_NONE || strcmp(s_mount_path, base_path) != 0) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = sd_mount_cleanup(pdrv);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "SD card safely unmounted");
    }
    return err;
}
