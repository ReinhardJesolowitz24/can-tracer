#include "can_tracer.h"
#if !USE_MCP2518FD   // nur bauen, wenn P4-TWAI-Backend gewaehlt
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "hal/gpio_types.h"
#include "freertos/task.h"
#include <string.h>
#include <assert.h>
#include <inttypes.h>

// --- An DEIN Setup anpassen --------------------------------------------------
#define CAN_TX_GPIO    22          // Waveshare ESP32-P4 7B CAN-Header
#define CAN_RX_GPIO    21
#define ARB_BITRATE    500000      // Nominal/Arbitration
#define DATA_BITRATE   2000000     // FD-Datenphase. Bei CLASSIC-ECU: .data_timing-Zeile unten loeschen
#define RX_QUEUE_LEN   256         // bei vielen Drops erhoehen
// -----------------------------------------------------------------------------

static const char *TAG = "can_tracer";

QueueHandle_t     g_can_rx_q  = NULL;
QueueHandle_t     g_can_rx_q2 = NULL;      // 16.12.2026: zweiter Kanal - TWAI hat nur einen
volatile uint32_t g_can_drops = 0;
volatile uint32_t g_can_hw_ovf = 0;      // beim TWAI-Backend nicht genutzt
static volatile uint32_t s_tot_drops = 0;   // 17.12.2026: fuer die Abschlusszeile (Clear nullt es nicht)
static twai_node_handle_t s_node = NULL;
static volatile uint32_t s_bus_errs     = 0;   // Bus-Fehler (on_error-Callback)
static volatile uint32_t s_last_err_val = 0;   // letzte Fehler-Flags

// Laeuft im ISR-Kontext (RX-done). Nur ISR-sichere Aufrufe!
static IRAM_ATTR bool on_rx_done(twai_node_handle_t node,
                                 const twai_rx_done_event_data_t *edata,
                                 void *ctx)
{
    uint8_t buf[64];
    twai_frame_t f = { .buffer = buf, .buffer_len = sizeof(buf) };
    if (twai_node_receive_from_isr(node, &f) == ESP_OK) {
        can_trace_t e;
        e.id    = f.header.id;
        e.ext   = f.header.ide;
        e.fd    = f.header.fdf;
        e.len   = twaifd_dlc2len(f.header.dlc);
        if (e.len > 64) e.len = 64;
        e.ts_us = esp_timer_get_time();
        memcpy(e.data, buf, e.len);
        e.lost_hw = false;      // TWAI-Backend: keine Verlust-Markierung (nur MCP2518FD)
        e.lost_q  = 0;
        e.mode_ev = CT_MODE_EV_NONE;
        e.mode_multi = false;
        e.ch = 0;               // 16.12.2026: TWAI = genau ein Kanal

        BaseType_t hp = pdFALSE;
        if (xQueueSendFromISR(g_can_rx_q, &e, &hp) != pdTRUE) {
            g_can_drops++;          // Queue voll -> sichtbar verlieren, nicht still
            s_tot_drops++;          // 17.12.2026: fortlaufend (Clear nullt nur g_can_drops)
        }
        return hp == pdTRUE;
    }
    return false;
}

// Bus-Fehler zaehlen (ISR). Classic-Controller an FD-Bus -> laeuft hoch.
static IRAM_ATTR bool on_bus_error(twai_node_handle_t node,
                                   const twai_error_event_data_t *edata, void *ctx)
{
    s_bus_errs++;
    s_last_err_val = edata->err_flags.val;
    return false;
}

// Diagnose: 1x/s Zustand + Fehlerzaehler ins Log
static void diag_task(void *arg)
{
    static const char *st_name[] = { "ACTIVE", "WARNING", "PASSIVE", "BUS_OFF" };
    twai_node_status_t st;
    twai_node_record_t rec;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (!s_node) continue;
        if (twai_node_get_info(s_node, &st, &rec) == ESP_OK) {
            ESP_LOGI(TAG, "state=%s rx_err=%u tx_err=%u bus_err=%" PRIu32
                          " on_err=%" PRIu32 " last_flags=0x%" PRIx32 " drops=%" PRIu32,
                     st_name[st.state], st.rx_error_count, st.tx_error_count,
                     rec.bus_err_num, s_bus_errs, s_last_err_val, g_can_drops);
        }
    }
}

void can_tracer_start(void)
{
    g_can_rx_q = xQueueCreate(RX_QUEUE_LEN, sizeof(can_trace_t));
    assert(g_can_rx_q);

    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx               = CAN_TX_GPIO,
            .rx               = CAN_RX_GPIO,
            .quanta_clk_out   = GPIO_NUM_NC,   // nicht benutzt -> -1 (sonst belegt GPIO0!)
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing     = { .bitrate = ARB_BITRATE, .sp_permill = 750 },  // SP 75 %
        // ACHTUNG: ESP32-P4-TWAI kann KEIN CAN FD (SOC_TWAI_SUPPORT_FD nicht gesetzt).
        // .data_timing wuerde mit ESP_ERR_INVALID_ARG abstuerzen -> deaktiviert (Classic CAN).
        // .data_timing = { .bitrate = DATA_BITRATE },
        // MUSS >=1 sein: bei 0 legt der Treiber keine TX-Queue an (NULL), und
        // twai_node_get_info() (im diag_task) crasht dann in uxQueueSpacesAvailable().
        // Listen-Only sendet trotzdem nichts.
        .tx_queue_depth = 1,
        .flags = { .enable_listen_only = true },        // null Bus-Einfluss
    };
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg, &s_node));

    twai_event_callbacks_t cbs = {
        .on_rx_done = on_rx_done,
        .on_error   = on_bus_error,     // Bus-Fehler mitzaehlen (Diagnose)
    };
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(s_node, &cbs, NULL));
    ESP_ERROR_CHECK(twai_node_enable(s_node));

    // Diagnose-Task: loggt 1x/s Zustand + Fehlerzaehler
    xTaskCreatePinnedToCore(diag_task, "can_diag", 3072, NULL, 3, NULL, 0);

    ESP_LOGI(TAG, "TWAI CLASSIC listen-only: %d kbit, TX=%d RX=%d (P4 kann kein FD!)",
             ARB_BITRATE / 1000, CAN_TX_GPIO, CAN_RX_GPIO);
}

// Profile: der P4-TWAI kann nur Classic CAN -> fest Classic 500k, kein FD-Profil
can_profile_t can_tracer_get_profile(void) { return CAN_PROFILE_C0; }
const char *can_tracer_profile_name(can_profile_t p) { (void)p; return "TWAI 500k"; }

// Aktiv-Modus nur im MCP2518FD-Backend implementiert
void can_tracer_set_active(bool on)
{
    if (on) ESP_LOGW(TAG, "Aktiv-Modus im TWAI-Backend nicht implementiert");
}
bool can_tracer_get_active(void) { return false; }
void can_tracer_get_nm_tx_stats(uint32_t *ok, uint32_t *fail) { *ok = 0; *fail = 0; }
void can_tracer_get_diag(can_diag_t *d) { memset(d, 0, sizeof(*d)); d->ch_ok = true; }
const char *can_tracer_ts_desc(void) { return "software (TWAI, when read)"; }

// Kanalumschaltung nur im MCP2518FD-Backend (TWAI hat genau einen Kanal)
void can_tracer_set_channel(int ch) { (void)ch; }
int  can_tracer_get_channel(void)   { return 0; }
bool can_tracer_channel_ok(void)    { return true; }
const char *can_tracer_channel_desc(void) { return "on-board (TWAI)"; }
// 17.12.2026 Stufe 6: TWAI hat nur einen Kanal
int  can_tracer_dual_channel(void) { return -1; }
bool can_tracer_ch_ok(int ch) { (void)ch; return true; }
bool can_tracer_active_avail(void) { return false; }
const char *can_tracer_channel_name(int ch) { (void)ch; return "on-board (TWAI)"; }
void can_tracer_loss_counts(int ch, uint32_t *hw_ovf, uint32_t *q_drops) { (void)ch; *hw_ovf = 0; *q_drops = s_tot_drops; }
void can_tracer_dual_seen(const can_trace_t *e) { (void)e; }

#endif // !USE_MCP2518FD
