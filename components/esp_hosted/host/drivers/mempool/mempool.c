// Copyright 2015-2022 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at

//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//

#include "mempool.h"
#include "esp_hosted_config.h"
#include "stats.h"
#include "esp_log.h"
#define MEMPOOL_DEBUG 1


static char * MEM_TAG = "mpool";

/* CAN-Tracer-Patch: Zaehler fuer Telemetrie (siehe ct_hosted_patch.h) */
#include "ct_hosted_patch.h"
volatile uint32_t ct_hosted_rx_drop;
volatile uint32_t ct_hosted_tx_drop;
volatile uint32_t ct_hosted_pool_blocks;
volatile uint32_t ct_hosted_pool_fail;
volatile uint32_t ct_hosted_budget_hit;
static struct mempool * ct_budget_pool[2];

void ct_hosted_get_stats(ct_hosted_stats_t *out)
{
	if (!out)
		return;
	out->rx_drop     = ct_hosted_rx_drop;
	out->tx_drop     = ct_hosted_tx_drop;
	out->pool_blocks = ct_hosted_pool_blocks;
	out->pool_fail   = ct_hosted_pool_fail;
	out->budget_hit  = ct_hosted_budget_hit;
	out->pool_rx     = ct_budget_pool[0] ? ct_budget_pool[0]->num_blocks : 0;
	out->pool_tx     = ct_budget_pool[1] ? ct_budget_pool[1]->num_blocks : 0;
	ct_hosted_fill_stream(out);   /* sdio_drv.c */
}
#if H_MEM_STATS
#include "esp_log.h"


#endif

struct mempool * mempool_create(uint32_t block_size)
{
#ifdef H_USE_MEMPOOL
	struct mempool * new = (struct mempool *)g_h.funcs->_h_malloc(MEMPOOL_ALIGNED(sizeof(struct mempool)));

	if (!new) {
		ESP_LOGE(MEM_TAG, "Prob to create mempool size(%u)", MEMPOOL_ALIGNED(sizeof(struct mempool)));
		return NULL;
	}

	if (!IS_MEMPOOL_ALIGNED((long)new)) {

		ESP_LOGV(MEM_TAG, "Nonaligned");
		g_h.funcs->_h_free(new);
		new = (struct mempool *)g_h.funcs->_h_malloc(MEMPOOL_ALIGNED(sizeof(struct mempool)));
	}

	if (!new) {
		ESP_LOGE(MEM_TAG, "failed to create mempool size(%u)", MEMPOOL_ALIGNED(sizeof(struct mempool)));
		return NULL;
	}

	new->spinlock = g_h.funcs->_h_create_lock_mempool();

	new->block_size = MEMPOOL_ALIGNED(block_size);
	new->num_blocks = 0;   /* CAN-Tracer-Patch */
	new->max_blocks = 0;   /* CAN-Tracer-Patch: 0 = unbegrenzt */
	SLIST_INIT(&(new->head));


	ESP_LOGV(MEM_TAG, "Create mempool %p with block_size:%lu", new, (unsigned long int)block_size);
	return new;
#else
	return NULL;
#endif
}

void mempool_destroy(struct mempool* mp)
{
#ifdef H_USE_MEMPOOL
	void * node1 = NULL;

	if (!mp)
		return;


	ESP_LOGV(MEM_TAG, "Destroy mempool %p", mp);

	while ((node1 = SLIST_FIRST(&(mp->head))) != NULL) {
		SLIST_REMOVE_HEAD(&(mp->head), entries);
		g_h.funcs->_h_free(node1);
	}
	SLIST_INIT(&(mp->head));

	g_h.funcs->_h_free(mp);
#endif
}

/* CAN-Tracer-Patch: Budget-Verwaltung (Stufe 2), ct_budget_pool siehe oben */
void mempool_set_budget(struct mempool* mp, uint32_t max_blocks, int ct_slot)
{
#ifdef H_USE_MEMPOOL
	if (!mp)
		return;
	mp->max_blocks = max_blocks;
	if (ct_slot >= 0 && ct_slot < 2)
		ct_budget_pool[ct_slot] = mp;
	ESP_LOGI(MEM_TAG, "CAN-Tracer: Pool %d Budget %lu Bloecke (%lu B je Block)", ct_slot,
			(unsigned long)max_blocks, (unsigned long)MEMPOOL_ALIGNED(mp->block_size));
#endif
}

static void * mempool_alloc_int(struct mempool* mp, int nbytes, int need_memset, int use_budget)
{
	void *buf = NULL;

#ifdef H_USE_MEMPOOL
	if (!mp || mp->block_size < nbytes)
		return NULL;


	g_h.funcs->_h_lock_mempool(mp->spinlock);


	if (!SLIST_EMPTY(&(mp->head))) {
		buf = SLIST_FIRST(&(mp->head));
		SLIST_REMOVE_HEAD(&(mp->head), entries);


	g_h.funcs->_h_unlock_mempool(mp->spinlock);



#if H_MEM_STATS
	h_stats_g.mp_stats.num_reuse++;
	ESP_LOGV(MEM_TAG, "%p: num_reuse: %lu", mp, (unsigned long int)(h_stats_g.mp_stats.num_reuse));
#endif
	} else {

		/* CAN-Tracer-Patch: Budget pruefen und Block reservieren (unter Lock) */
		if (use_budget && mp->max_blocks && mp->num_blocks >= mp->max_blocks) {
			g_h.funcs->_h_unlock_mempool(mp->spinlock);
			ct_hosted_budget_hit++;
			return NULL;
		}
		mp->num_blocks++;

		g_h.funcs->_h_unlock_mempool(mp->spinlock);

		buf = MEM_ALLOC(MEMPOOL_ALIGNED(mp->block_size));
		/* CAN-Tracer-Patch: Pool-Wachstum und Fehlschlaege zaehlen */
		if (buf) {
			ct_hosted_pool_blocks++;
		} else {
			ct_hosted_pool_fail++;
			g_h.funcs->_h_lock_mempool(mp->spinlock);
			mp->num_blocks--;   /* Reservierung zuruecknehmen */
			g_h.funcs->_h_unlock_mempool(mp->spinlock);
		}
#if H_MEM_STATS
		h_stats_g.mp_stats.num_fresh_alloc++;
		ESP_LOGV(MEM_TAG, "%p: num_alloc: %lu", mp, (unsigned long int)(h_stats_g.mp_stats.num_fresh_alloc));
#endif
	}
#else
	buf = g_h.funcs->_h_malloc_align(MEMPOOL_ALIGNED(nbytes), MEMPOOL_ALIGNMENT_BYTES);
#endif
	ESP_LOGV(MEM_TAG, "alloc %u bytes at %p", nbytes, buf);

	if (buf && need_memset)
		g_h.funcs->_h_memset(buf, 0, nbytes);

	return buf;

}

/* CAN-Tracer-Patch Stufe 3 (09.12.2026): Budget-Pools beim Start vollstaendig anlegen.
 * Nachtlauf: Bloecke entstanden irgendwann im Betrieb (ausgeloest durch Multicast-Schuebe) und
 * zerstueckelten den DMA-RAM. Vorab angelegt = fester Speicherbedarf ab Start, danach keine
 * Neuanlage mehr im WLAN-Datenpfad. Idempotent: fuellt nur bis zum Budget auf. */
static uint32_t ct_prealloc_pool(struct mempool *mp)
{
	uint32_t n = 0;
#ifdef H_USE_MEMPOOL
	if (!mp || !mp->max_blocks)
		return 0;
	for (;;) {
		g_h.funcs->_h_lock_mempool(mp->spinlock);
		if (mp->num_blocks >= mp->max_blocks) {
			g_h.funcs->_h_unlock_mempool(mp->spinlock);
			break;
		}
		mp->num_blocks++;
		g_h.funcs->_h_unlock_mempool(mp->spinlock);

		void *b = MEM_ALLOC(MEMPOOL_ALIGNED(mp->block_size));
		if (!b) {
			ct_hosted_pool_fail++;
			g_h.funcs->_h_lock_mempool(mp->spinlock);
			mp->num_blocks--;
			g_h.funcs->_h_unlock_mempool(mp->spinlock);
			break;
		}
		ct_hosted_pool_blocks++;
		mempool_free(mp, b);      /* in die Freiliste */
		n++;
	}
#endif
	return n;
}

void ct_hosted_prealloc(void)
{
	uint32_t rx = ct_prealloc_pool(ct_budget_pool[0]);
	uint32_t tx = ct_prealloc_pool(ct_budget_pool[1]);
	if (rx || tx)
		ESP_LOGI(MEM_TAG, "CAN-Tracer: Pools vorab angelegt (+%lu rx, +%lu tx) -> rx %lu/%d tx %lu/%d",
				(unsigned long)rx, (unsigned long)tx,
				(unsigned long)(ct_budget_pool[0] ? ct_budget_pool[0]->num_blocks : 0), CT_BUDGET_RX_BLOCKS,
				(unsigned long)(ct_budget_pool[1] ? ct_budget_pool[1]->num_blocks : 0), CT_BUDGET_TX_BLOCKS);
}

void * mempool_alloc(struct mempool* mp, int nbytes, int need_memset)
{
	return mempool_alloc_int(mp, nbytes, need_memset, 0);
}

/* CAN-Tracer-Patch: WLAN-Datenpfad - haelt das Budget ein */
void * mempool_alloc_budget(struct mempool* mp, int nbytes, int need_memset)
{
	return mempool_alloc_int(mp, nbytes, need_memset, 1);
}

void mempool_free(struct mempool* mp, void *mem)
{
	if (!mem)
		return;
#ifdef H_USE_MEMPOOL
	if (!mp)
		return;

	g_h.funcs->_h_lock_mempool(mp->spinlock);


	SLIST_INSERT_HEAD(&(mp->head), (struct mempool_entry *)mem, entries);

	g_h.funcs->_h_unlock_mempool(mp->spinlock);

#if H_MEM_STATS
	h_stats_g.mp_stats.num_free++;
	ESP_LOGV(MEM_TAG, "%p: num_ret: %lu", mp, (unsigned long int)(h_stats_g.mp_stats.num_free));
#endif

#else
	ESP_LOGV(MEM_TAG, "free at %p", mem);
	g_h.funcs->_h_free_align(mem);
#endif
}
