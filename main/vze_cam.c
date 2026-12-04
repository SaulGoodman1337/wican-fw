/*
 * VZE-Kamera-Emulator fuer den WiCAN Pro - siehe vze_cam.h.
 *
 * BAP ueber 29-Bit-CAN, 500 kbit/s:
 *   Kombi (ASG) -> 0x17332101, Kamera (FSG) -> 0x17332110
 *   Header 16 Bit: 0 | Opcode(3) | LSG(6) | Fkt(6); Opcode 1/2 Get, 3 HeartbeatStatus, 4 Status
 *   <= 6 Nutzbytes: ein Frame [Header, Daten]
 *   sonst: Start 0x80|len>>8, len&0xFF, Header(2), 4 Daten; Folgeframes 0xC0|seq(4 Bit), 7 Daten
 * Antworten (Kamera-FW 5Q0 980 653 G SW 0060, FD_1DATA 0x9AC8; am Auto bestaetigt mit
 * AppConnect+ 1.0.21..1.0.23 am 04.12.2026):
 *   02 BAP_Config   03 00 21 00 03 04
 *   03 FunctionList 78 07 F0 00 00 00 00 00   (Fkt 01-04, 0D-13)
 *   04 HeartBeat    0A (= 1 s)
 *   01 GetAll       je Eigenschaft 0D..13: <Fkt> <Laenge> <Daten>   (141 Byte, 21 Frames)
 *   10 RoadSigns    120 Byte = 3 x 40 [Typ 01 = Tempolimit, km/h, Zusatz 00, 37 x 00] (18 Frames)
 *
 * Sitzungslogik ("online"):
 *   - online ab der ersten Get-Anfrage des Kombis.
 *   - online bleibt, solange der Motor laeuft (Bordspannung >= Schlafschwelle, vehicle.c) oder
 *     die letzte Kombi-Anfrage juenger als IDLE ist (Standard 10 min).
 *   - sofort offline, wenn niemand mehr quittiert (TWAI error passive / bus off): dann schlaeft
 *     das Fahrzeug und jeder weitere Frame wuerde es nur wecken.
 *   - offline wird nichts gesendet; die naechste Kombi-Anfrage startet die Sitzung neu.
 * Solange online, haelt vze_cam_hold_awake() den Schlafmodus des WiCAN an.
 *
 * Wecken: Im Schlaf liegt der Transceiver TJA1044GT/3 im Standby (STB = GPIO 38 high). Er
 * meldet Bus-Aktivitaet (Wake-up-Muster) mit RXD = low. vze_cam_sleep_prepare() schaltet dafuer
 * GPIO-Wakeup auf RX (GPIO 1, Low-Pegel) scharf; sleep_mode.c startet dann wie beim Spannungs-
 * Wecken neu. Die erste Kombi-Anfrage geht dabei verloren, die naechste (ca. 5 s) wird beantwortet.
 *
 * This file is part of a modified WiCAN firmware, GPL-3.0 (see LICENSE).
 */
#include "vze_cam.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <time.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "nvs.h"
#include "can.h"
#include "hw_config.h"
#include "vehicle.h"
#include "sdcard.h"
#include "esp_idf_version.h"

/* IDF 6 ersetzt esp_sleep_get_wakeup_cause() durch eine Bitmaske */
static bool woke_by(esp_sleep_wakeup_cause_t c)
{
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    return (esp_sleep_get_wakeup_causes() & (1UL << c)) != 0;
#else
    return esp_sleep_get_wakeup_cause() == c;
#endif
}

#define TAG "vze_cam"
#define ID_KOMBI  0x17332101u
#define ID_CAM    0x17332110u
#define LSG       0x21
#define FRAME_GAP_MS     2       /* Abstand der Mehrteiler-Frames */
#define SIGN_REPEAT_MS   6000    /* Schild zyklisch wiederholen (wie App 1.0.21+) */
#define HEARTBEAT_MS     1000    /* HeartBeat 0A = 1 s */
#define BUS_CHECK_MS     500

#define LOG_PATH      SD_CARD_MOUNT_POINT "/vze.log"
#define LOG_OLD_PATH  SD_CARD_MOUNT_POINT "/vze_old.log"
#define LOG_MAX_BYTES (1024 * 1024)
#define LOG_BUF_BYTES 4096
#define LOG_FLUSH_MS  10000

static QueueHandle_t q_req;
static volatile uint8_t speed_kmh = 0;
static volatile uint8_t speed_dirty = 1;
static volatile int64_t speed_set_us = 0;
static volatile int64_t last_rx_us = 0;
static volatile bool online = false;
static volatile uint32_t n_req = 0, n_tx = 0, n_tx_fail = 0;

static uint8_t cfg_enabled = 1;
static uint16_t cfg_idle_min = 10;
static uint16_t cfg_ttl_min = 10;

static bool rx_wake_armed = false;

static const uint8_t CFG[6]   = {0x03, 0x00, 0x21, 0x00, 0x03, 0x04};
static const uint8_t FLIST[8] = {0x78, 0x07, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00};

/* ------------------------------------------------------------------ SD-Log */

static SemaphoreHandle_t log_mtx;
static char log_buf[LOG_BUF_BYTES];
static size_t log_len = 0;

static void log_stamp(char *out, size_t n)
{
    time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    long long ms = esp_timer_get_time() / 1000;
    if (tm.tm_year + 1900 >= 2024)
        snprintf(out, n, "%04d-%02d-%02d %02d:%02d:%02d +%lld", tm.tm_year + 1900, tm.tm_mon + 1,
                 tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec, ms);
    else
        snprintf(out, n, "+%lld", ms);
}

void vze_log(const char *fmt, ...)
{
    char line[200];
    char ts[40];
    log_stamp(ts, sizeof(ts));
    int p = snprintf(line, sizeof(line), "%s ", ts);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line + p, sizeof(line) - p, fmt, ap);
    va_end(ap);
    ESP_LOGI(TAG, "%s", line + p);
    if (!log_mtx) return;
    if (xSemaphoreTake(log_mtx, pdMS_TO_TICKS(20)) != pdTRUE) return;
    size_t l = strlen(line);
    if (log_len + l + 1 < sizeof(log_buf)) {
        memcpy(&log_buf[log_len], line, l);
        log_len += l;
        log_buf[log_len++] = '\n';
    }
    xSemaphoreGive(log_mtx);
}

static void log_flush(void)
{
    static char tmp[LOG_BUF_BYTES];
    size_t n;
    if (xSemaphoreTake(log_mtx, pdMS_TO_TICKS(100)) != pdTRUE) return;
    n = log_len;
    memcpy(tmp, log_buf, n);
    log_len = 0;
    xSemaphoreGive(log_mtx);
    if (n == 0 || !sdcard_is_mounted()) return;   /* ohne Karte: nur Konsole */

    struct stat st;
    if (stat(LOG_PATH, &st) == 0 && st.st_size > LOG_MAX_BYTES) {
        remove(LOG_OLD_PATH);
        rename(LOG_PATH, LOG_OLD_PATH);
    }
    FILE *f = fopen(LOG_PATH, "a");
    if (!f) return;
    fwrite(tmp, 1, n, f);
    fclose(f);
}

static void log_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(LOG_FLUSH_MS));
        log_flush();
    }
}

/* ------------------------------------------------------------- Einstellungen */

static void cfg_load(void)
{
    nvs_handle_t h;
    if (nvs_open("vze", NVS_READONLY, &h) != ESP_OK) return;
    nvs_get_u8(h, "en", &cfg_enabled);
    nvs_get_u16(h, "idle", &cfg_idle_min);
    nvs_get_u16(h, "ttl", &cfg_ttl_min);
    nvs_close(h);
}

static void cfg_save(void)
{
    nvs_handle_t h;
    if (nvs_open("vze", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "en", cfg_enabled);
    nvs_set_u16(h, "idle", cfg_idle_min);
    nvs_set_u16(h, "ttl", cfg_ttl_min);
    nvs_commit(h);
    nvs_close(h);
}

/* --------------------------------------------------------------------- BAP */

static void tx_frame(const uint8_t *d, uint8_t n)
{
    twai_message_t m = {0};
    m.extd = 1;
    m.identifier = ID_CAM;
    m.data_length_code = n;
    memcpy(m.data, d, n);
    if (can_send(&m, pdMS_TO_TICKS(50)) == ESP_OK) n_tx++;
    else n_tx_fail++;
}

static void bap_send(uint8_t op, uint8_t fct, const uint8_t *data, uint16_t len)
{
    uint16_t h = ((op & 7) << 12) | ((LSG & 0x3F) << 6) | (fct & 0x3F);
    uint8_t f[8];
    if (len <= 6) {
        f[0] = h >> 8; f[1] = h & 0xFF;
        memcpy(&f[2], data, len);
        tx_frame(f, 2 + len);
        return;
    }
    f[0] = 0x80 | ((len >> 8) & 0x0F); f[1] = len & 0xFF;
    f[2] = h >> 8; f[3] = h & 0xFF;
    memcpy(&f[4], data, 4);
    tx_frame(f, 8);
    uint16_t i = 4; uint8_t seq = 0;
    while (i < len) {
        uint16_t n = (len - i) > 7 ? 7 : (len - i);
        vTaskDelay(pdMS_TO_TICKS(FRAME_GAP_MS));
        f[0] = 0xC0 | (seq++ & 0x0F);
        memcpy(&f[1], &data[i], n);
        tx_frame(f, 1 + n);
        i += n;
    }
}

static void road_signs(uint8_t out[120])
{
    memset(out, 0, 120);
    if (speed_kmh) { out[0] = 0x01; out[1] = speed_kmh; out[2] = 0x00; }
}

/* Eigenschaften 0D..13: Laenge und Wert (Werte wie App 1.0.23) */
static uint16_t prop(uint8_t fct, uint8_t *out)
{
    switch (fct) {
    case 0x0D: out[0] = 0x01; return 1;          /* VZA ein */
    case 0x0E: out[0] = 0x00; return 1;          /* FSG_Setup */
    case 0x0F: out[0] = 0x00; return 1;          /* FSG_OperationState normal */
    case 0x10: road_signs(out); return 120;      /* RoadSigns */
    case 0x11: out[0] = 0; out[1] = 0; return 2;
    case 0x12: out[0] = 0x00; return 1;
    case 0x13: out[0] = 0x00; return 1;
    default: return 0;
    }
}

static void answer(uint8_t fct)
{
    static uint8_t buf[160];
    switch (fct) {
    case 0x02: bap_send(4, 0x02, CFG, 6); break;
    case 0x03: bap_send(4, 0x03, FLIST, 8); break;
    case 0x04: { uint8_t hb = 0x0A; bap_send(4, 0x04, &hb, 1); break; }
    case 0x01: {
        uint16_t n = 0;
        for (uint8_t f = 0x0D; f <= 0x13; f++) {
            uint16_t l = prop(f, &buf[n + 2]);
            buf[n] = f; buf[n + 1] = (uint8_t)l;
            n += 2 + l;
        }
        bap_send(4, 0x01, buf, n);
        speed_dirty = 0;
        break;
    }
    default: {
        uint16_t l = prop(fct, buf);
        if (l) bap_send(4, fct, buf, l);
        else vze_log("Get Fkt %02X unbekannt", fct);
        if (fct == 0x10) speed_dirty = 0;
    }
    }
}

/* -------------------------------------------------------------- Sitzung */

static bool engine_running(void)
{
    return vehicle_ignition_state() == VEHICLE_STATE_IGNITION_ON;
}

/* true, wenn niemand mehr quittiert (Fahrzeug schlaeft) */
static bool bus_dead(void)
{
    twai_status_info_t s;
    if (twai_get_status_info(&s) != ESP_OK) return false;   /* Treiber aus: nichts zu tun */
    if (s.state == TWAI_STATE_BUS_OFF) return true;
    return s.tx_error_counter >= 128;
}

static void go_offline(const char *why)
{
    if (!online) return;
    online = false;
    twai_clear_transmit_queue();
    vze_log("offline (%s), Anfragen %lu, TX %lu, TX-Fehler %lu", why,
            (unsigned long)n_req, (unsigned long)n_tx, (unsigned long)n_tx_fail);
    twai_status_info_t s;
    if (twai_get_status_info(&s) == ESP_OK && s.state == TWAI_STATE_BUS_OFF) {
        can_disable();     /* Treiber neu aufsetzen, Fehlerzaehler auf 0 */
        can_enable();
    }
}

static void vze_task(void *arg)
{
    int64_t last_hb = 0, last_sign = 0, last_bus = 0;
    uint8_t buf[120];
    for (;;) {
        uint8_t fct;
        if (xQueueReceive(q_req, &fct, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (!cfg_enabled) continue;
            if (!online) {
                online = true;
                vze_log("online (erste Anfrage Fkt %02X, Motor %s, Schild %u)", fct,
                        engine_running() ? "an" : "aus", speed_kmh);
            }
            answer(fct);
            continue;
        }
        int64_t now = esp_timer_get_time();

        if (cfg_ttl_min && speed_kmh && (now - speed_set_us) > (int64_t)cfg_ttl_min * 60000000LL) {
            vze_log("Schild %u verfallen (kein Tempo seit %u min)", speed_kmh, cfg_ttl_min);
            speed_kmh = 0;
            speed_dirty = 1;
        }

        if (!online) continue;
        if (!cfg_enabled) { go_offline("ausgeschaltet"); continue; }

        if (now - last_bus > BUS_CHECK_MS * 1000LL) {
            last_bus = now;
            if (bus_dead()) { go_offline("keine Quittung, Fahrzeug schlaeft"); continue; }
        }
        if (!engine_running() && (now - last_rx_us) > (int64_t)cfg_idle_min * 60000000LL) {
            go_offline("Kombi still, Motor aus");
            continue;
        }
        if (now - last_hb > HEARTBEAT_MS * 1000LL) {
            uint8_t hb = 0x0A;
            bap_send(3, 0x04, &hb, 1);      /* HeartbeatStatus */
            last_hb = now;
        }
        if (speed_dirty || now - last_sign > (int64_t)SIGN_REPEAT_MS * 1000) {
            road_signs(buf);
            bap_send(4, 0x10, buf, 120);    /* Status RoadSigns */
            speed_dirty = 0;
            last_sign = now;
        }
    }
}

void vze_cam_on_rx(const twai_message_t *m)
{
    if (!q_req || !m->extd || m->identifier != ID_KOMBI || m->data_length_code < 2) return;
    last_rx_us = esp_timer_get_time();
    if (m->data[0] & 0x80) {                /* Mehrteiler vom Kombi: nicht erwartet */
        vze_log("Kombi-Mehrteiler %02X %02X %02X %02X", m->data[0], m->data[1], m->data[2], m->data[3]);
        return;
    }
    uint16_t h = (m->data[0] << 8) | m->data[1];
    uint8_t op = (h >> 12) & 7, lsg = (h >> 6) & 0x3F, fct = h & 0x3F;
    if (lsg != LSG) return;
    n_req++;
    vze_log("Kombi op %u Fkt %02X (%u Byte)", op, fct, m->data_length_code);
    if (op == 1 || op == 2) xQueueSend(q_req, &fct, 0);
}

/* ---------------------------------------------------------- Schlaf/Wecken */

bool vze_cam_hold_awake(void)
{
    return cfg_enabled && online;
}

void vze_cam_sleep_prepare(void)
{
    rx_wake_armed = false;
    if (!cfg_enabled) return;
    gpio_set_direction(RX_GPIO_NUM, GPIO_MODE_INPUT);
    if (gpio_get_level(RX_GPIO_NUM) == 0) {
        /* RX schon low: Transceiver ohne Versorgung oder Bus dominant. Nicht scharf schalten,
         * sonst weckt jeder Zyklus. Es bleibt das Wecken ueber die Spannung. */
        static bool told = false;
        if (!told) { vze_log("RX low im Schlaf, CAN-Wecken aus"); told = true; }
        return;
    }
    if (gpio_wakeup_enable(RX_GPIO_NUM, GPIO_INTR_LOW_LEVEL) == ESP_OK &&
        esp_sleep_enable_gpio_wakeup() == ESP_OK)
        rx_wake_armed = true;
}

bool vze_cam_woke_by_can(void)
{
    if (!rx_wake_armed) return false;
    rx_wake_armed = false;
    gpio_wakeup_disable(RX_GPIO_NUM);
    if (!woke_by(ESP_SLEEP_WAKEUP_GPIO)) return false;
    vze_log("CAN-Aktivitaet im Schlaf -> wecken");
    log_flush();
    return true;
}

/* ------------------------------------------------------------ Schnittstelle */

void vze_cam_set_speed(uint8_t kmh)
{
    if (kmh != 0 && (kmh < 5 || kmh > 250)) return;
    speed_set_us = esp_timer_get_time();
    if (kmh != speed_kmh) {
        speed_kmh = kmh;
        speed_dirty = 1;
        vze_log("Schild %u km/h", kmh);
    }
}

uint8_t vze_cam_get_speed(void) { return speed_kmh; }
bool vze_cam_enabled(void) { return cfg_enabled; }

bool vze_cam_command(const uint8_t *line, int len, char *reply, size_t reply_len)
{
    if (len < 3 || (line[0] | 0x20) != 'v' || (line[1] | 0x20) != 'z' || (line[2] | 0x20) != 'e')
        return false;
    char a[32] = {0};
    int n = len - 3;
    if (n > (int)sizeof(a) - 1) n = sizeof(a) - 1;
    memcpy(a, line + 3, n);
    for (int i = 0; a[i]; i++) {
        if (a[i] == '\r' || a[i] == '\n') { a[i] = 0; break; }
        a[i] = toupper((unsigned char)a[i]);
    }
    char *p = a;
    while (*p == ' ') p++;

    if (*p == 0 || *p == '?') {
        /* Status */
    } else if (!strncmp(p, "ON", 2)) {
        cfg_enabled = 1; cfg_save(); vze_log("ein");
    } else if (!strncmp(p, "OFF", 3)) {
        cfg_enabled = 0; cfg_save(); vze_log("aus");
    } else if (!strncmp(p, "IDLE", 4)) {
        int v = atoi(p + 4);
        if (v >= 1 && v <= 240) { cfg_idle_min = v; cfg_save(); vze_log("Nachlauf %d min", v); }
    } else if (!strncmp(p, "TTL", 3)) {
        int v = atoi(p + 3);
        if (v >= 0 && v <= 240) { cfg_ttl_min = v; cfg_save(); vze_log("Schild-TTL %d min", v); }
    } else if (isdigit((unsigned char)*p)) {
        vze_cam_set_speed((uint8_t)atoi(p));
    } else {
        snprintf(reply, reply_len, "VZE ERR\r\n");
        return true;
    }
    snprintf(reply, reply_len, "VZE %s online=%d kmh=%u idle=%u ttl=%u req=%lu tx=%lu txerr=%lu\r\n",
             cfg_enabled ? "ON" : "OFF", online ? 1 : 0, speed_kmh, cfg_idle_min, cfg_ttl_min,
             (unsigned long)n_req, (unsigned long)n_tx, (unsigned long)n_tx_fail);
    return true;
}

void vze_cam_init(void)
{
    log_mtx = xSemaphoreCreateMutex();
    cfg_load();
    q_req = xQueueCreate(16, sizeof(uint8_t));
    xTaskCreate(vze_task, "vze_cam", 4096, NULL, 6, NULL);
    xTaskCreate(log_task, "vze_log", 4096, NULL, 2, NULL);
    vze_log("Start: VZE-Kamera %s (LSG 0x21, 0x17332110), Nachlauf %u min, TTL %u min, Weckgrund GPIO=%d",
            cfg_enabled ? "ein" : "aus", cfg_idle_min, cfg_ttl_min, woke_by(ESP_SLEEP_WAKEUP_GPIO) ? 1 : 0);
}
