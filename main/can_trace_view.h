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

// Kopiert bis zu max IDs (nach ID sortiert) des Kanals ch (0/1) unter kurzer Sperre. Rueckgabe: Anzahl.
// 17.12.2026 Stufe 7: je Kanal ein Modell (im DUAL beide gefuellt, einkanalig nur der gewaehlte Kanal).
int can_trace_view_snapshot(int ch, can_id_info_t *out, int max);
int can_trace_view_channel(void);                  // auf dem Display angezeigter Kanal (DUAL: waehlbar)

// SD-Aufzeichnung (fuer den WLAN-Download)
#include <stddef.h>
bool can_log_sd_mount(void);                       // Karte einbinden (gesperrt, mehrfach aufrufbar)
bool can_log_active_name(char *buf, size_t n);     // Name der laufenden Aufnahmedatei (gewaehlter Kanal), sonst false
bool can_log_is_active(const char *name);          // Datei gehoert zu einer laufenden Aufnahme (beide Kanaele)
// Vom Tracer erzeugte Datei? 1 = Aufnahme, 2 = Event-Trace, 3 = Event-Trace in Arbeit (.TMP), 0 = fremd.
// Namen seit Stufe 6: Cn_dddd.CSV / En_dddd.CSV (n = Kanal), bis v0.1.3 CAN_dddd.CSV / EVT_dddd.CSV.
int  can_log_file_kind(const char *name);

// Aufnahme-Diagnose fuer WLAN (08.12.2026); 17.12.2026 Stufe 6: je Aufnahmeweg (Slot 0 = gewaehlter Kanal,
// Slot 1 = mitlesender Kanal im Zweikanal-Betrieb)
typedef struct {
    int      ch;               // Kanal der (letzten) Aufnahme dieses Slots, -1 = noch keine
    bool     on;               // Slot nimmt an der laufenden Aufnahme teil
    char     name[16];         // laufende Datei (leer ohne Aufnahme)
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
bool can_log_get_stats(int slot, can_log_stats_t *s);   // false = Slot nicht vorhanden
bool can_log_dl_begin(void);                       // Download anmelden; false = Karte wird gerade geloescht
void can_log_dl_end(void);                         // nach erfolgreichem can_log_dl_begin()
