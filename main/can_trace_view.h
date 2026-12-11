#pragma once
#include <stdint.h>
#include <stdbool.h>

void can_trace_view_create(void);

// Letzter Stand einer CAN-ID (Kopie aus dem Anzeige-Modell, z.B. fuer die WLAN-Schnittstelle)
typedef struct {
    uint32_t id;
    bool     ext, fd;
    uint8_t  len;
    uint8_t  data[64];
    uint64_t count;        // 10.12.2026: 64 Bit (Zaehler seit Start)
    int64_t  last_ts_us;   // esp_timer-Zeit des letzten Frames
    int64_t  dt_us;        // geglaettete Zykluszeit
} can_id_info_t;

// Kopiert bis zu max IDs (nach ID sortiert) unter kurzer Sperre. Rueckgabe: Anzahl.
int can_trace_view_snapshot(can_id_info_t *out, int max);

// SD-Aufzeichnung (fuer den WLAN-Download)
#include <stddef.h>
bool can_log_sd_mount(void);                       // Karte einbinden (gesperrt, mehrfach aufrufbar)
bool can_log_active_name(char *buf, size_t n);     // Name der laufenden Aufnahmedatei, sonst false

// Aufnahme-Diagnose fuer WLAN (08.12.2026)
typedef struct {
    uint64_t lines;            // laufende Aufnahme: Frame-Zeilen seit REC-Start (64 Bit, ohne #-Zeilen)
    uint32_t drops;            // verlorene Zeilen (Stream-Buffer voll)
    uint32_t wr_err;           // Schreibfehler seit Start
    uint32_t max_wr_ms;        // laengste fwrite(+fsync)-Dauer seit Start
    uint32_t max_wr_at_s;      // ... bei Uptime [s]
    uint32_t parts;            // Dateiwechsel (1 GiB) in der laufenden Aufnahme
    uint32_t file_bytes;       // Bytes in der aktuellen Datei
    uint32_t sb_size;          // Groesse Stream-Buffer vor der SD (10.12.2026: 8 MB)
    uint32_t sb_max;           // hoechster Fuellstand in der laufenden Aufnahme
    uint32_t sb_now;           // aktueller Fuellstand
} can_log_stats_t;
void can_log_get_stats(can_log_stats_t *s);
bool can_log_dl_begin(void);                       // Download anmelden; false = Karte wird gerade geloescht
void can_log_dl_end(void);                         // nach erfolgreichem can_log_dl_begin()
