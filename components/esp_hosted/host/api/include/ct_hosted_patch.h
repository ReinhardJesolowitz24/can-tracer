/*
 * CAN-Tracer-Patch (08.12.2026) - NICHT Teil von esp_hosted 1.4.7.
 *
 * Hintergrund: esp_hosted startet das ganze Geraet per assert() neu, wenn der interne
 * DMA-RAM erschoepft ist (beobachtet: sdio_drv.c:701 waehrend WLAN-Download, laufende
 * CAN-Aufnahme verloren). Gepatcht: an diesen Stellen wird das Paket verworfen
 * (TCP wiederholt es) und gezaehlt. Diese Zaehler machen das von aussen sichtbar.
 */
#pragma once
#include <stdint.h>

typedef struct {
    uint32_t rx_drop;      /* Empfangspakete verworfen (kein Puffer) */
    uint32_t tx_drop;      /* Sendepakete verworfen (kein Puffer) */
    uint32_t pool_blocks;  /* jemals frisch angelegte Mempool-Bloecke (alle Pools) */
    uint32_t pool_fail;    /* fehlgeschlagene Mempool-Neuanlagen */
    uint32_t budget_hit;   /* Stufe 2: Neuanlage wegen Budget abgelehnt (-> Paket verworfen) */
    uint32_t pool_rx;      /* Bloecke im Empfangs-Pool (SDIO) */
    uint32_t pool_tx;      /* Bloecke im Sende-Pool (STA) */
    /* Analyse 08.12. abends: SDIO-Streaming-Empfang (zwei Puffer, wachsen mit dem groessten
     * Schub, werden nie verkleinert - vom Budget NICHT erfasst) */
    uint32_t sbuf0, sbuf1;     /* aktuelle Groesse der beiden Stream-Puffer [B] */
    uint32_t stream_max;       /* groesster Schub (Bytes je SDIO-Lesevorgang) seit Start */
    uint32_t stream_grow;      /* Anzahl Vergroesserungen der Stream-Puffer */
    uint32_t stream_grow_at_s; /* Uptime der letzten Vergroesserung [s] */
    uint32_t stream_pkts_max;  /* meiste Pakete in einem Schub */
    uint32_t rx_pkts;          /* empfangene WLAN-Datenpakete (STA) */
    uint32_t rx_mcast;         /* ... davon Broadcast/Multicast (Ziel-MAC Bit 0) */
    uint32_t stream_drop;      /* Stufe 3: Schuebe > fester Stream-Puffer, verworfen */
} ct_hosted_stats_t;

/* Stufe 3 (09.12.2026): Stream-Puffer fest beim Start, nie vergroessert (Nachtlauf 2: Wachstum
 * 1024 -> 1536 -> 2048 B durch zufaellige Multicast-Schuebe zerstueckelte den DMA-RAM).
 * Groesster beobachteter Schub in 17 h: 1592 B. Groessere Schuebe werden verworfen. */
#define CT_STREAM_BUF_SIZE   2048

/* Stufe 3: Budget-Pools bis zum Budget vorab anlegen (idempotent, fuellt nur auf) */
void ct_hosted_prealloc(void);

/* Stufe 2 (08.12.2026): festes DMA-RAM-Budget fuer den WLAN-Datenpfad, je Pool.
 * Block = 1664 B intern+DMA. Gilt nur fuer STA/AP-Daten; Steuerpfad (RPC/Events) ist
 * ausgenommen, damit Verbinden/Reconnect nie am Budget scheitert.
 * Dauertest 08.12. ohne Budget: Pool 3 -> 16 Bloecke, DMA-Tiefststand 6,9 KB. */
#define CT_BUDGET_RX_BLOCKS  6
#define CT_BUDGET_TX_BLOCKS  6

void ct_hosted_get_stats(ct_hosted_stats_t *out);

/* intern (Treiber) */
extern volatile uint32_t ct_hosted_rx_drop;
extern volatile uint32_t ct_hosted_tx_drop;
extern volatile uint32_t ct_hosted_pool_blocks;
extern volatile uint32_t ct_hosted_pool_fail;
extern volatile uint32_t ct_hosted_budget_hit;
/* Stream-Telemetrie: in sdio_drv.c gepflegt, dort per ct_hosted_fill_stream() eingetragen */
void ct_hosted_fill_stream(ct_hosted_stats_t *out);
