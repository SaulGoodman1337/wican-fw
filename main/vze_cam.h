/*
 * VZE-Kamera-Emulator fuer den WiCAN Pro (Golf 7 / MQB, Kombi 5G1 920 757 A).
 *
 * Der WiCAN steckt in der OBD-Buchse und spielt dem Kombi die Frontkamera vor
 * (BAP LSG 0x21). Das Gateway J533 leitet per nachladbarer Routing-Regel
 *   Regel 0: Diagnose-CAN -> Kombi-CAN fuer 0x17332110 (Kamera -> Kombi)
 *   Regel 1: Kombi-CAN -> Diagnose-CAN fuer 0x17332101 (Kombi -> Kamera)
 * Doku: Repo SaulGoodman1337/Mib2DelphiAppconnect60fpsmod,
 *   docs/analysis/gateway-nachladbares-routing.md
 *   docs/analysis/wican-pro-vze-ohne-firmware-mod.md
 *   docs/analysis/wican-pro-vze-firmware.md
 *
 * This file is part of a modified WiCAN firmware, GPL-3.0 (see LICENSE).
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/twai.h"

/* Start: Einstellungen aus NVS laden, Task und SD-Log starten. */
void vze_cam_init(void);

/* Aus der CAN-Empfangsschleife fuer jeden Frame aufrufen (billig, blockiert nicht). */
void vze_cam_on_rx(const twai_message_t *msg);

/* km/h (5..250), 0 = kein Schild */
void vze_cam_set_speed(uint8_t kmh);
uint8_t vze_cam_get_speed(void);

/* Emulator eingeschaltet (NVS "vze/en", Standard 1)? */
bool vze_cam_enabled(void);

/* true, solange der WiCAN nicht schlafen darf (Kombi-Sitzung aktiv). */
bool vze_cam_hold_awake(void);

/* Vor esp_light_sleep_start(): Wecken ueber CAN-RX (Low-Pegel) scharf schalten. */
void vze_cam_sleep_prepare(void);

/* Nach esp_light_sleep_start(): true, wenn CAN-Aktivitaet geweckt hat. */
bool vze_cam_woke_by_can(void);

/*
 * Textbefehl von BLE/WLAN. Gibt true zurueck, wenn die Zeile ein VZE-Befehl war;
 * die Antwort steht dann in reply (mit "\r\n" abgeschlossen).
 *   VZE <km/h>     Schild setzen (0 = kein Schild)
 *   VZE ON|OFF     Emulator ein/aus (bleibt gespeichert)
 *   VZE IDLE <min> Nachlauf ohne Kombi-Anfrage bei Motor aus (Standard 10)
 *   VZE TTL <min>  Schild verfaellt ohne neues Tempo (0 = nie, Standard 10)
 *   VZE ?          Status
 */
bool vze_cam_command(const uint8_t *line, int len, char *reply, size_t reply_len);

/* Ereignis ins SD-Log schreiben (gepuffert). */
void vze_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
