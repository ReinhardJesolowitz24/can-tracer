// Gemeinsamer SD-Schreibweg + Zeilenformat (Beschreibung in can_sdw.h)
#include "can_sdw.h"
#include "sdkconfig.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_app_desc.h"
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

bool sdw_init(sdw_t *w)
{
    if (w->buf) return true;
    // NICHT per malloc (weicht bei knappem Haupt-RAM auf LP-RAM/TCM ohne Cache aus -> SD-DMA scheitert).
    // PSRAM laeuft ueber den L2-Cache: Zeile CONFIG_CACHE_L2_CACHE_LINE_SIZE (hier 128 B) = Ausrichtung,
    // die der SDMMC-Treiber fuer Direkt-DMA aus PSRAM verlangt (sdmmc_host_check_buffer_alignment)
    const size_t al = CONFIG_CACHE_L2_CACHE_LINE_SIZE > 128 ? CONFIG_CACHE_L2_CACHE_LINE_SIZE : 128;
    w->buf  = heap_caps_aligned_alloc(al, SDW_BUF_SIZE, MALLOC_CAP_SPIRAM);
    w->fill = 0;
    w->fd   = -1;
    w->bytes = 0;
    ESP_LOGI("sdw", "Sammelpuffer %u B @%p, Ausrichtung %u", (unsigned)SDW_BUF_SIZE, w->buf, (unsigned)al);
    return w->buf != NULL;
}

bool sdw_write(sdw_t *w, size_t n)
{
    if (n == 0) return true;
    const char *p = w->buf;
    size_t left = n;
    while (left > 0) {
        ssize_t r = write(w->fd, p, left);
        if (r <= 0) { w->last_err = r < 0 ? errno : -1; return false; }
        p += r; left -= (size_t)r;
    }
    w->bytes += n;
    w->fill -= n;
    if (w->fill) memmove(w->buf, w->buf + n, w->fill);
    return true;
}

// Erst Dateiposition auf Sektorgrenze bringen (nach einem Teil-Schreiben beim fsync/Kopf), dann ganze
// SDW_CHUNK-Bloecke. Rest (< SDW_CHUNK) bleibt im Puffer.
bool sdw_write_aligned(sdw_t *w)
{
    size_t mis = w->bytes % SDW_ALIGN;
    if (mis) {
        size_t k = SDW_ALIGN - mis;
        if (w->fill < k) return true;           // noch zu wenig fuer die Restsektor-Fuellung
        if (!sdw_write(w, k)) return false;
    }
    while (w->fill >= SDW_CHUNK) if (!sdw_write(w, SDW_CHUNK)) return false;
    return true;
}

bool sdw_put(sdw_t *w, const char *p, size_t n)
{
    if (w->fill + n > SDW_BUF_SIZE) {           // (nicht erreichbar: fill < SDW_CHUNK + Zeile) - trotzdem sicher
        if (!sdw_flush(w)) return false;
        if (n > SDW_BUF_SIZE) return false;
    }
    memcpy(w->buf + w->fill, p, n);
    w->fill += n;
    if (w->fill >= SDW_CHUNK) return sdw_write_aligned(w);
    return true;
}

bool sdw_flush(sdw_t *w)
{
    if (!sdw_write_aligned(w)) return false;
    return sdw_write(w, w->fill);
}

bool sdw_write_direct(sdw_t *w, const char *p, size_t n)
{
    while (n > 0) {
        ssize_t r = write(w->fd, p, n);
        if (r <= 0) { w->last_err = r < 0 ? errno : -1; return false; }
        p += r; n -= (size_t)r; w->bytes += (uint32_t)r;
    }
    return true;
}

// Zeit ganzzahlig statt "%.6f" (gleiche Ausgabe, ts_us >= 0, ohne Gleitkomma-printf), Datenbytes per
// Hex-Tabelle statt bis zu 64x snprintf (dichter FD-Bus: ~2 800 Frames/s).
int can_fmt_line(char *line, size_t size, const can_trace_t *e)
{
    static const char hx[] = "0123456789ABCDEF";
    int L = snprintf(line, size, "%lld.%06lld;%s%0*" PRIX32 ";%s;%u;",
                     (long long)(e->ts_us / 1000000), (long long)(e->ts_us % 1000000),
                     e->ext ? "x" : "", e->ext ? 8 : 3, e->id,
                     e->fd ? "FD" : "STD", e->len);
    if (L < 0 || L > (int)size - 2) L = (int)size - 2;      // (nicht erreichbar, Kopf < 60 Zeichen)
    int n = e->len;
    if (L + 3 * n > (int)size - 1) n = ((int)size - 1 - L) / 3;
    for (int b = 0; b < n; b++) {
        line[L++] = hx[e->data[b] >> 4];
        line[L++] = hx[e->data[b] & 0x0F];
        line[L++] = ' ';
    }
    line[L++] = '\n';
    return L;
}

int can_fmt_lost(char *buf, size_t size, uint32_t lost_q, bool lost_hw)
{
    int M = 0;
    if (lost_q && M < (int)size)
        M += snprintf(buf + M, size - M, "# LOSS: %" PRIu32 " frames dropped directly before this line "
                      "(receive queue full)\n", lost_q);
    if (lost_hw && M < (int)size)
        M += snprintf(buf + M, size - M, "# LOSS: CAN chip FIFO overflow (>=1 frame), "
                      "gap within the next 28 lines (FIFO depth)\n");
    if (M > (int)size - 1) M = (int)size - 1;              // (nicht erreichbar, max. ~170 Zeichen)
    return M;
}

// 16.12.2026: Firmware-Angabe fuer die Dateikoepfe: Version (git describe beim Bauen, z.B. "v0.1.3" oder
// "v0.1.3-2-gb581dc0", "-dirty" = mit nicht eingecheckten Aenderungen) + Anfang der ELF-SHA-256 (eindeutig,
// gleich /api/ids fw.elf). Einmal gebildet, danach unveraenderlich.
const char *can_fw_desc(void)
{
    static char s[80];
    if (!s[0]) {
        char elf[10];
        esp_app_get_elf_sha256(elf, sizeof(elf));           // 9 Hex-Zeichen + Nullbyte
        snprintf(s, sizeof(s), "firmware %s (ELF %s)", esp_app_get_description()->version, elf);
    }
    return s;
}

int can_fmt_mode(char *buf, size_t size, uint8_t mode_ev, bool multi)
{
    if (mode_ev == CT_MODE_EV_NONE || size == 0) return 0;
    bool on = (mode_ev == CT_MODE_EV_ON);
    int M;
    if (mode_ev == CT_MODE_EV_OFF_DIRECT)   // direkt Normal -> Listen Only, FIFO erhalten, kein Empfangsausfall
        M = snprintf(buf, size, "# MODE: active mode off from this line (listen only); CAN controller switched "
                     "directly after the previous line, reception not interrupted%s\n",
                     multi ? ", switched several times" : "");
    else
        M = snprintf(buf, size, "# MODE: active mode %s from this line (%s); CAN controller switched after the "
                     "previous line, no reception for a few ms%s\n",
                     on ? "on" : "off", on ? "ACK + keep-alive" : "listen only",
                     multi ? ", switched several times" : "");
    if (M < 0) M = 0;
    if (M > (int)size - 1) M = (int)size - 1;              // (nicht erreichbar, max. ~150 Zeichen)
    return M;
}
