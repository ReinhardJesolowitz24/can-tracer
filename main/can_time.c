// Uhrzeit per NTP (siehe can_time.h)
#include "can_time.h"
#include "esp_sntp.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "lwip/ip_addr.h"
#include "esp_system.h"            // esp_reset_reason
#include "soc/rtc.h"               // rtc_clk_slow_src_get
#include "esp_private/esp_clk.h"   // esp_clk_slowclk_cal_get
#include "sdkconfig.h"
#include "can_cfg.h"               // 11.12.2026: Zeitzone + NTP-Server aus TRACER.CFG
#include <string.h>
#if CONFIG_ESP_VBAT_INIT_AUTO
#include "esp_vbat.h"
#endif
#include <sys/time.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>

static const char *TAG = "can_time";

static volatile uint32_t s_syncs;      // erfolgreiche NTP-Abgleiche
static bool              s_started;    // nur im wifi_task benutzt
static uint32_t          s_server;     // aktueller Server (Netzwerk-Byte-Reihenfolge)

// Ab hier gilt eine Uhrzeit als plausibel (ohne NTP z.B. aus der Knopfzellen-RTC). 2025-01-01 UTC.
#define PLAUSIBLE_EPOCH 1735689600LL

// 11.12.2026 RTC-Diagnose (Knopfzelle ML1220 an VBAT, 32-kHz-Quarz Y3 an GPIO0/1):
// Uhrzeit beim Start merken; beim ERSTEN NTP-Abgleich die Abweichung bestimmen. Hochgerechnet wird
// mit esp_timer (40-MHz-Quarz), d.h. die Abweichung ist der Fehler, den die RTC beim Start hatte
// (Gangfehler waehrend der stromlosen Zeit + evtl. Verlust). Kein Einfluss auf Trace oder Zeitstempel.
static bool    s_boot_valid;           // Uhrzeit beim Start plausibel (= von der RTC uebernommen)
static int64_t s_boot_epoch_us;        // Uhrzeit beim Start (us seit 1970, UTC)
static int64_t s_boot_esp_us;          // esp_timer zum selben Zeitpunkt
static volatile int64_t s_first_diff_ms = INT64_MIN;   // NTP minus RTC beim ersten Abgleich
static volatile int64_t s_last_corr_ms;               // Korrektur beim letzten Abgleich (Gangfehler im Lauf)

static int64_t now_epoch_us(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (int64_t)tv.tv_sec * 1000000 + tv.tv_usec;
}

void can_time_init(void)
{
    // CET = UTC+1, CEST = UTC+2 (letzter Sonntag Maerz 2:00 bis letzter Sonntag Oktober 3:00) = MEZ/MESZ
    setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
    tzset();
    s_boot_esp_us   = esp_timer_get_time();
    s_boot_epoch_us = now_epoch_us();
    s_boot_valid    = s_boot_epoch_us / 1000000 >= PLAUSIBLE_EPOCH;
    char b[40];
    can_time_format(s_boot_esp_us, b, sizeof(b));
    ESP_LOGI(TAG, "Start: Uhrzeit %s, Reset-Grund %d, RTC-Takt %s", b, (int)esp_reset_reason(),
             can_time_rtc_clk_desc());
}

const char *can_time_rtc_clk_desc(void)
{
    return rtc_clk_slow_src_get() == SOC_RTC_SLOW_CLK_SRC_XTAL32K ? "Quarz 32k" : "intern RC";
}

void can_time_get_rtc_diag(can_time_rtc_diag_t *d)
{
    d->boot_valid  = s_boot_valid;
    d->reset_reason = (int)esp_reset_reason();
    d->xtal32k     = rtc_clk_slow_src_get() == SOC_RTC_SLOW_CLK_SRC_XTAL32K;
    uint32_t cal   = esp_clk_slowclk_cal_get();             // Periode in us, Q13.19
    d->slow_hz     = cal ? (uint32_t)(((uint64_t)1000000 << 19) / cal) : 0;
    d->first_diff_ms = s_first_diff_ms;
    d->last_corr_ms  = s_last_corr_ms;
#if CONFIG_ESP_VBAT_INIT_AUTO
    d->vbat_state  = (int)esp_vbat_get_battery_state();    // 0 normal, 1 laedt, 2 Batterie schwach
#else
    d->vbat_state  = -1;
#endif
}

// laeuft im lwIP-Task: nur zaehlen und melden. Die Zeit ist hier schon neu gesetzt; verglichen wird mit
// der Hochrechnung (Startzeit bzw. letzte NTP-Zeit + esp_timer).
static int64_t s_pred_epoch_us, s_pred_esp_us;   // Bezug fuer die Hochrechnung (nur in on_sync)
static void on_sync(struct timeval *tv)
{
    int64_t esp = esp_timer_get_time();
    int64_t now = now_epoch_us();
    if (s_syncs == 0) {
        if (s_boot_valid) s_first_diff_ms = (now - (s_boot_epoch_us + (esp - s_boot_esp_us))) / 1000;
    } else {
        s_last_corr_ms = (now - (s_pred_epoch_us + (esp - s_pred_esp_us))) / 1000;
    }
    s_pred_epoch_us = now; s_pred_esp_us = esp;
    s_syncs++;
    char b[40];
    can_time_format(esp, b, sizeof(b));
    ESP_LOGI(TAG, "Uhrzeit per NTP gestellt: %s (Abgleich %u)", b, (unsigned)s_syncs);
}

void can_time_apply_cfg(void)
{
    const char *tz = can_cfg_general()->timezone;
    if (tz[0]) { setenv("TZ", tz, 1); tzset(); }
}

void can_time_start_sntp(uint32_t gw_nbo)
{
    // 11.12.2026: fester NTP-Server aus TRACER.CFG (IPv4 oder Name) hat Vorrang vor dem Gateway
    const char *srv = can_cfg_general()->ntp_server;
    if (srv[0]) {
        if (s_started) return;
        ip_addr_t a;
        esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
        if (ipaddr_aton(srv, &a)) esp_sntp_setserver(0, &a);
        else                      esp_sntp_setservername(0, srv);
        sntp_set_time_sync_notification_cb(on_sync);
        esp_sntp_init();
        s_started = true;
        ESP_LOGI(TAG, "NTP-Server %s (aus TRACER.CFG)", srv);
        return;
    }
    if (gw_nbo == 0) return;
    if (s_started && gw_nbo == s_server) return;          // nichts zu tun
    ip_addr_t a = IPADDR4_INIT(gw_nbo);
    s_server = gw_nbo;
    if (!s_started) {
        esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
        esp_sntp_setserver(0, &a);
        sntp_set_time_sync_notification_cb(on_sync);
        esp_sntp_init();                                  // Abgleich danach stuendlich (LWIP_SNTP_UPDATE_DELAY)
        s_started = true;
    } else {
        esp_sntp_setserver(0, &a);                        // anderes Netz/Gateway
    }
    ESP_LOGI(TAG, "NTP-Server %s", ipaddr_ntoa(&a));
}

uint32_t can_time_syncs(void) { return s_syncs; }

const char *can_time_format(int64_t esp_us, char *buf, size_t n)
{
    struct timeval now;
    gettimeofday(&now, NULL);
    int64_t now_us  = (int64_t)now.tv_sec * 1000000 + now.tv_usec;
    int64_t when_us = now_us - (esp_timer_get_time() - esp_us);   // Uhrzeit zum gewuenschten Zeitpunkt
    if (when_us / 1000000 < PLAUSIBLE_EPOCH) {
        snprintf(buf, n, "unknown");
        return NULL;
    }
    time_t t = (time_t)(when_us / 1000000);
    struct tm tmv;
    localtime_r(&t, &tmv);
    char d[32];
    strftime(d, sizeof(d), "%Y-%m-%d %H:%M:%S", &tmv);
    // 14.12.2026: Kuerzel aus der eingestellten Zeitzone (TZ-String, z. B. CET/CEST) statt fest MEZ/MESZ
    char z[12];
    if (strftime(z, sizeof(z), "%Z", &tmv) == 0) strlcpy(z, "?", sizeof(z));
    snprintf(buf, n, "%s.%03d %s", d, (int)((when_us / 1000) % 1000), z);
    return s_syncs ? "NTP" : "RTC";
}
