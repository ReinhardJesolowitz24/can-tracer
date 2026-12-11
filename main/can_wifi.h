#pragma once
#include <stdbool.h>

// WLAN des CAN-Tracers (Funk ueber den ESP32-C6-Koprozessor).
// Station-Modus: der Tracer meldet sich in einem vorhandenen WLAN an und holt seine
// IP per DHCP. SSID + Passwort stehen in TRACER.CFG auf der SD-Karte (can_cfg.h).
// NUR LESEND: ueber WLAN wird nichts auf den CAN-Bus gesendet und nichts umgeschaltet.
#define CAN_WIFI_HOSTNAME  "can-tracer"

// OFF = aus, STARTING = verbindet / wartet auf IP, ON = IP vorhanden, ERROR = Init fehlgeschlagen
typedef enum { CAN_WIFI_OFF = 0, CAN_WIFI_STARTING, CAN_WIFI_ON, CAN_WIFI_ERROR } can_wifi_state_t;

void             can_wifi_set_enabled(bool on);   // asynchron (eigener Task)
can_wifi_state_t can_wifi_get_state(void);
const char      *can_wifi_ssid(void);            // konfigurierte SSID
const char      *can_wifi_ip(void);              // "a.b.c.d", gueltig bei CAN_WIFI_ON
