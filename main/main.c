/*
 * CAN-FD Tracer auf Waveshare ESP32-P4-WIFI6-Touch-LCD-7B
 * Display/LVGL-Init uebernommen aus dem Waveshare 10_lvgl_demo_v9.
 */
#include "esp_log.h"
#include "lvgl.h"
#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "bsp_board_extra.h"
#include "driver/ledc.h"
#include "esp_heap_caps.h"

#include "can_tracer.h"
#include "can_trace_view.h"
#include "can_time.h"
#include "can_cfg.h"
#include "can_errlog.h"

// --- Testsignal: sauberes Rechteck auf freiem Pin (Firmware-/Analyzer-Check) ---
#define TEST_PIN      36        // IO51 ist jetzt SCLK -> Testsignal auf IO36
#define TEST_FREQ_HZ  1000      // 1 kHz, leicht messbar

static void testsignal_start(void)
{
    ledc_timer_config_t tcfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num       = LEDC_TIMER_1,        // TIMER_0 nutzt evtl. das Backlight-BSP
        .freq_hz         = TEST_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tcfg);
    ledc_channel_config_t ccfg = {
        .gpio_num   = TEST_PIN,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_2,
        .timer_sel  = LEDC_TIMER_1,
        .duty       = 512,                       // 50 % bei 10 Bit (1024)
        .hpoint     = 0,
    };
    ledc_channel_config(&ccfg);
    ESP_LOGI("testsig", "Rechteck %d Hz auf GPIO%d aktiv", TEST_FREQ_HZ, TEST_PIN);
}

// --- Anzeige-Diagnose: zaehlt gerenderte Bilder (nur Zaehler, kein Eingriff in LVGL) ---
static volatile uint32_t s_gui_frames, s_gui_refr;

static void gui_evt_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_RENDER_START) s_gui_frames++;
    else                                               s_gui_refr++;
}

void can_gui_get_stats(uint32_t *frames, uint32_t *refr)
{
    *frames = s_gui_frames;
    *refr   = s_gui_refr;
}

void app_main(void)
{
    can_time_init();     // Zeitzone MEZ/MESZ, vor allen Tasks (Uhrzeit selbst kommt spaeter per NTP)
    ct_err_init();       // 17.12.2026: Fehlerspeicher (ueberlebt Software-Reset) + Start/Reset-Grund eintragen

    // --- Testsignal zuerst: laeuft die Firmware ueberhaupt? ---
    testsignal_start();

    // --- 11.12.2026: Konfiguration + DBC von der SD-Karte (vor allen Tasks; danach unveraenderlich) ---
    can_cfg_load();
    can_time_apply_cfg();

    // --- Display + LVGL hochfahren (wie Waveshare 10_lvgl_demo_v9) ---
    // Zeichen- und Rotationspuffer (je 1024 x Zeilen x 2 Byte) muessen zusammen in den groessten
    // internen DMA-Block passen. Der WLAN-Treiber (esp_hosted/SDIO zum C6) braucht beim Start
    // ebenfalls internen DMA-RAM: mit 2 x 80 KB Displaypuffer blieben nur 11 KB -> SDIO-Init
    // scheiterte. Daher 96 KB Reserve; Pixelarbeit bleibt gleich, nur in mehr Streifen.
    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    int lines = BSP_LCD_DRAW_BUFF_SIZE / BSP_LCD_H_RES;            // 50
    while (lines > 16 && largest < 2u * BSP_LCD_H_RES * lines * 2 + 96 * 1024) lines -= 2;
    ESP_LOGI("main", "interner DMA-RAM: groesster Block %u B, frei %u B -> Display-Puffer %d Zeilen",
             (unsigned)largest, (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL), lines);

    bsp_display_cfg_t cfg = {
        .lvgl_port_cfg = ESP_LVGL_PORT_INIT_CONFIG(),
        .buffer_size   = BSP_LCD_H_RES * lines,
        .double_buffer = BSP_LCD_DRAW_BUFF_DOUBLE,
        .flags = {
            .buff_dma    = true,
            .buff_spiram = false,
            .sw_rotate   = true,
        }
    };
    lv_display_t *disp = bsp_display_start_with_config(&cfg);
    bsp_display_backlight_on();
    if (disp != NULL) {
        bsp_display_rotate(disp, LV_DISPLAY_ROTATION_180); // ggf. an Einbaulage anpassen
        bsp_display_lock(0);
        lv_display_add_event_cb(disp, gui_evt_cb, LV_EVENT_RENDER_START, NULL);
        lv_display_add_event_cb(disp, gui_evt_cb, LV_EVENT_REFR_START, NULL);
        bsp_display_unlock();
    }

    // --- CAN-Tracer starten (Listen-Only, Startprofil/-kanal aus TRACER.CFG) ---
    can_tracer_start();

    // --- Trace-Ansicht aufbauen ---
    can_trace_view_create();
}
