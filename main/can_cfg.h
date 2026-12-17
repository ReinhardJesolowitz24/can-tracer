#pragma once
// 11.12.2026: Konfiguration von der SD-Karte (Format: KONFIGURATION.md, Beispiele: sdcard_example/).
// Gelesen genau einmal beim Start (can_cfg_load aus app_main, vor allen Tasks). Danach unveraenderlich ->
// alle Tasks lesen ohne Sperre. Projektdaten stehen nur auf der Karte, nie im Code.
#include <stdint.h>
#include <stdbool.h>
#include "can_dbc.h"

#define CFG_N_PROFILES  2          // 17.12.2026: ein Profil je Kanal (C0.CFG -> CAN_0, C1.CFG -> CAN_1)
#define CFG_MSG_MAX     8          // gesammelte Hinweise/Fehler (Display + /api/ids)

typedef struct {
    // [profile]
    char     name[16];             // Anzeigename ("C0", "Projekt A", bei Fehler mit "!")
    char     file[13];             // "C0.CFG"
    bool     file_found;
    bool     bus_ok;               // false -> Rueckfall Classic 500k / SP 75 % (listen-only, harmlos)
    // [bus]
    bool     fd, iso_fd;
    uint32_t bitrate, data_bitrate;
    uint32_t nbtcfg, dbtcfg;       // MCP2518FD-Register (40 MHz SYSCLK)
    char     desc[160];            // fuer Dateikoepfe: "Profile X (C0.CFG), classic 500 kbit/s SP 75.0 %, DBC ..."
    // DBC
    char     dbc_file[13];
    dbc_table_t dbc;               // dbc.msgs == NULL -> nur Hex-Anzeige
    // [event]
    bool     evt_ok;
    const dbc_msg_t *evt_msg;
    const dbc_sig_t *evt_sig;
    double   evt_above, evt_below; // physikalische Einheit
    int      evt_pre_s, evt_post_s, evt_max_files;
    // [active]
    bool     act_ok;
    uint32_t act_id; bool act_ext;
    uint32_t act_cycle_ms;
    uint8_t  act_len, act_data[8];
} can_cfg_profile_t;

typedef struct {
    int      start_channel;        // 0/1, 2 = DUAL (17.12.2026: start_profile entfallen, Profil = Kanal)
    bool     wifi_ok;              // SSID vorhanden
    char     ssid[33], password[65];
    char     ntp_server[64];       // leer = Gateway
    char     timezone[64];         // POSIX-TZ
    bool     sd_ok;                // Karte beim Start lesbar
    int      n_msgs;               // Hinweise/Fehler
    char     msgs[CFG_MSG_MAX][96];
} can_cfg_general_t;

void can_cfg_load(void);                               // app_main, vor can_tracer_start/WLAN
const can_cfg_general_t *can_cfg_general(void);
const can_cfg_profile_t *can_cfg_profile(int p);       // p = Kanal 0/1 (ungueltig -> 0)
const char *can_cfg_dbct_result(void);                 // nur Build build_dbct: Ergebnis DBC-Vergleich, sonst NULL
