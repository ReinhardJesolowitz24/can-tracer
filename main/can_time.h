// Uhrzeit fuer den Tracer (09.12.2026)
// Die Spalte time_s in den CSV-Dateien bleibt die Laufzeit ab Einschalten (esp_timer, monoton).
// Zusaetzlich wird die Uhrzeit per NTP vom Router (Gateway aus DHCP) geholt, sobald WLAN eine IP hat.
// Sie erscheint nur in Kommentarzeilen und im FAT-Dateidatum -> Auswertungen bleiben unveraendert.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Zeitzone setzen (MEZ/MESZ). Einmal frueh in app_main, vor allen Tasks.
void can_time_init(void);

// 11.12.2026: Zeitzone aus TRACER.CFG uebernehmen (nach can_cfg_load, vor den Tasks).
void can_time_apply_cfg(void);

// NTP mit dem Gateway (oder ntp_server aus TRACER.CFG) als Server starten bzw. nachfuehren. Aus dem wifi_task.
// gw_nbo = IPv4-Adresse in Netzwerk-Byte-Reihenfolge (esp_ip4_addr_t.addr).
void can_time_start_sntp(uint32_t gw_nbo);

// 11.12.2026 RTC-Diagnose (Knopfzelle ML1220, 32-kHz-Quarz)
typedef struct {
    bool     boot_valid;      // Uhrzeit war beim Start plausibel (RTC hat ueber Reset/Stromausfall gehalten)
    int      reset_reason;    // esp_reset_reason_t (1 = Einschalten, 3 = Software, 4 = Panic ...)
    bool     xtal32k;         // RTC laeuft auf dem 32-kHz-Quarz (sonst interner RC, ungenau)
    uint32_t slow_hz;         // gemessene RTC-Taktfrequenz (Quarz: ~32768)
    int64_t  first_diff_ms;   // NTP minus RTC beim ersten Abgleich nach dem Start (INT64_MIN = keiner)
    int64_t  last_corr_ms;    // Korrektur beim letzten NTP-Abgleich im Lauf (Gang des 40-MHz-Quarzes)
    int      vbat_state;      // 0 normal, 1 laedt, 2 Batterie schwach, -1 Ueberwachung aus
} can_time_rtc_diag_t;
void can_time_get_rtc_diag(can_time_rtc_diag_t *d);
const char *can_time_rtc_clk_desc(void);

// Anzahl erfolgreicher NTP-Abgleiche seit Start (0 = Uhrzeit noch nicht per NTP bestaetigt).
uint32_t can_time_syncs(void);

// Uhrzeit zu einem esp_timer-Zeitpunkt (us) als Text "2026-12-09 18:45:12.345 MEZ".
// Rueckgabe: Quelle "NTP", "RTC" (plausibel, aber nicht per NTP bestaetigt) oder NULL (unbekannt;
// buf enthaelt dann "unbekannt").
const char *can_time_format(int64_t esp_us, char *buf, size_t n);
