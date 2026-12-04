# WiCAN Pro + VZE-Kamera (Golf 7)

Fork von [meatpiHQ/wican-fw](https://github.com/meatpiHQ/wican-fw), Zweig `wican-pro`, mit einem Zusatzmodul, das
dem Kombi (5G1 920 757 A) eine Frontkamera mit Verkehrszeichenerkennung vorspielt (BAP LSG 0x21). Voraussetzung sind
die nachladbaren Gateway-Regeln 0/1 im J533 (siehe Projekt-Repo `Mib2DelphiAppconnect60fpsmod`,
`docs/analysis/gateway-nachladbares-routing.md`) und VZE codiert im Kombi (STG 17, Byte 5 Bit 2).

## Zweige
- `vze-pro` (Standard): Upstream `wican-pro` + VZE-Modul. Jeder Push baut ein Release.
- `upstream-wican-pro`: unveränderter Spiegel von Upstream (wird automatisch aktualisiert).
- `auto/upstream-merge`: Hilfszweig des automatischen Merges.

## Was geändert ist
- `main/vze_cam.c`, `main/vze_cam.h`: BAP-Kamera (Antwort auf Get BAP_Config/FunctionList/HeartBeat/GetAll/RoadSigns,
  HeartBeat 1 s, Schild alle 6 s und bei Änderung), Sitzungslogik, Wecken über CAN-RX, SD-Log `vze.log`.
- `main/main.c`: Empfang an `vze_cam_on_rx`, Textbefehle `VZE …`, TWAI immer im Normalmodus, wenn VZE an ist.
- `main/sleep_mode.c`: nicht einschlafen, solange eine Kombi-Sitzung läuft; im Schlaf Wecken bei CAN-Aktivität.
- `main/CMakeLists.txt`: `vze_cam.c` eingetragen.
- `.github/workflows/vze-build.yml`, `.github/workflows/upstream-sync.yml`: Releases und automatischer Upstream-Merge.

## Befehle (BLE oder WLAN-TCP, Zeile mit `\r`)
| Befehl | Wirkung |
|---|---|
| `VZE 50` | Schild 50 km/h (5–250, `VZE 0` = kein Schild) |
| `VZE ?` | Status: online, km/h, Zähler |
| `VZE ON` / `VZE OFF` | Emulator ein/aus (gespeichert) |
| `VZE IDLE 10` | Nachlauf in Minuten ohne Kombi-Anfrage bei Motor aus |
| `VZE TTL 10` | Schild verfällt nach so vielen Minuten ohne neues Tempo (0 = nie) |

## Einstellungen im WiCAN
Protokoll **RealDash 66** oder **ELM327** (nicht slcan: dort schaltet der Client den CAN-Controller mit `C` ab),
CAN 500 kbit/s. Der Schlafmodus darf an bleiben.

## Automatik
- **Release**: Push auf `vze-pro` → ESP-IDF 6.0.2 Build → Release `vze-<Datum>-<sha>` mit `*-ota.bin` (Web-Update)
  und `*-komplett-usb.bin` (esptool ab 0x0).
- **Upstream**: täglich 03:17 UTC (und per Hand) wird `wican-pro` geholt, auf `auto/upstream-merge` gemerged und
  testgebaut. Nur bei grünem Build wird `vze-pro` vorgespult und ein Release gebaut. Bei Konflikt oder rotem Build
  öffnet die Pipeline ein Issue und `vze-pro` bleibt unverändert.
