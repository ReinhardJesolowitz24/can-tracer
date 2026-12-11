/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * CAN-Tracer: unveraenderter Backport aus ESP-IDF v5.5.5
 * (components/esp_rom/patches/esp_rom_cache_writeback_esp32p4.c, Commit-Begruendung
 * "avoid critical issues caused by manual cache writeback and conflicting writes").
 * Die ROM-Routinen loesen den Cache-Sync nur einmal aus; bei gleichzeitigen
 * Schreibzugriffen (zweiter Kern) kann der Sync verloren gehen. Der Patch loest
 * ihn zweimal aus. Damit die Definitionen hier die ROM-Adressen ersetzen, sind die
 * vier Symbole in esp32p4.rom.ld / esp32p4.rom.eco5.ld auf PROVIDE() umgestellt.
 * Einzige Ergaenzung: CACHE_MAP_DCACHE_MASK fehlt in den 5.5.4-Headern.
 */

#include <stdint.h>
#include "soc/cache_reg.h"
#include "rom/cache.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"

#ifndef CACHE_MAP_DCACHE_MASK
#define CACHE_MAP_DCACHE_MASK (CACHE_MAP_L1_DCACHE | CACHE_MAP_L2_CACHE)
#endif

// esp32p4 needs msp parameters in apis.
int Cache_WriteBack_Addr(uint32_t map, uint32_t addr, uint32_t size)
{
    uint32_t plus;
    uint32_t cache_line_size = 0;
    /* writeback readonly cache is invalid */
    if (map & CACHE_MAP_L1_ICACHE_MASK) {
        return ESP_ROM_ERR_INVALID_ARG;
    }

    if ((map & CACHE_MAP_DCACHE_MASK) == 0) {
        return ESP_ROM_ERR_INVALID_ARG;
    }

    /* esp32p4 will check l2 cache */
    if (map & CACHE_MAP_L1_DCACHE) {
        cache_line_size = rom_cache_internal_table_ptr->l1_dcache_line_size();
    }
    if (map & CACHE_MAP_L2_CACHE) {
        cache_line_size = (cache_line_size > rom_cache_internal_table_ptr->l2_cache_line_size()) ?
            cache_line_size : rom_cache_internal_table_ptr->l2_cache_line_size();
    }

    plus = addr & (cache_line_size - 1);
    addr -= plus;
    size += plus;
    size = (size + cache_line_size - 1) & ~(cache_line_size - 1);
    REG_WRITE(CACHE_SYNC_MAP_REG, map);
    REG_WRITE(CACHE_SYNC_ADDR_REG, addr);
    REG_WRITE(CACHE_SYNC_SIZE_REG, size);
    REG_WRITE(CACHE_SYNC_CTRL_REG, CACHE_WRITEBACK_ENA);
    while (!REG_GET_BIT(CACHE_SYNC_CTRL_REG, CACHE_SYNC_DONE));

    REG_WRITE(CACHE_SYNC_CTRL_REG, CACHE_WRITEBACK_ENA);
    while (!REG_GET_BIT(CACHE_SYNC_CTRL_REG, CACHE_SYNC_DONE));

    return 0;
}

#ifndef BOOTLOADER_BUILD
/**
 * ci build no test related case will check backtrace not call functions from .iram.text
 * so for bootloader still use the rom function. The issue will not occur in uboot stage
 */
int Cache_WriteBack_All(uint32_t map)
{
    /* writeback readonly cache is invalid */
    if (map & CACHE_MAP_L1_ICACHE_MASK) {
        return ESP_ROM_ERR_INVALID_ARG;
    }

    if ((map & CACHE_MAP_DCACHE_MASK) == 0) {
        return ESP_ROM_ERR_INVALID_ARG;
    }

    REG_WRITE(CACHE_SYNC_MAP_REG, map);
    REG_WRITE(CACHE_SYNC_ADDR_REG, 0);
    REG_WRITE(CACHE_SYNC_SIZE_REG, 0);
    REG_WRITE(CACHE_SYNC_CTRL_REG, CACHE_WRITEBACK_ENA);
    while (!REG_GET_BIT(CACHE_SYNC_CTRL_REG, CACHE_SYNC_DONE));

    REG_WRITE(CACHE_SYNC_CTRL_REG, CACHE_WRITEBACK_ENA);
    while (!REG_GET_BIT(CACHE_SYNC_CTRL_REG, CACHE_SYNC_DONE));

    return 0;
}
#endif

int Cache_WriteBack_Invalidate_Addr(uint32_t map, uint32_t addr, uint32_t size)
{
    uint32_t plus;
    uint32_t cache_line_size = 0;
    /* writeback readonly cache is invalid */
    if (map & CACHE_MAP_L1_ICACHE_MASK) {
        return ESP_ROM_ERR_INVALID_ARG;
    }

    if ((map & CACHE_MAP_DCACHE_MASK) == 0) {
        return ESP_ROM_ERR_INVALID_ARG;
    }

    /* esp32p4 will check l2 cache */
    if (map & CACHE_MAP_L1_DCACHE) {
        cache_line_size = rom_cache_internal_table_ptr->l1_dcache_line_size();
    }
    if (map & CACHE_MAP_L2_CACHE) {
        cache_line_size = (cache_line_size > rom_cache_internal_table_ptr->l2_cache_line_size()) ?
            cache_line_size : rom_cache_internal_table_ptr->l2_cache_line_size();
    }

    plus = addr & (cache_line_size - 1);
    addr -= plus;
    size += plus;
    size = (size + cache_line_size - 1) & ~(cache_line_size - 1);

    REG_WRITE(CACHE_SYNC_MAP_REG, map);
    REG_WRITE(CACHE_SYNC_ADDR_REG, addr);
    REG_WRITE(CACHE_SYNC_SIZE_REG, size);
    REG_WRITE(CACHE_SYNC_CTRL_REG, CACHE_WRITEBACK_INVALIDATE_ENA);
    while (!REG_GET_BIT(CACHE_SYNC_CTRL_REG, CACHE_SYNC_DONE));

    REG_WRITE(CACHE_SYNC_CTRL_REG, CACHE_WRITEBACK_INVALIDATE_ENA);
    while (!REG_GET_BIT(CACHE_SYNC_CTRL_REG, CACHE_SYNC_DONE));

    return 0;
}

int Cache_WriteBack_Invalidate_All(uint32_t map)
{
    /* writeback readonly cache is invalid */
    if (map & CACHE_MAP_L1_ICACHE_MASK) {
        return ESP_ROM_ERR_INVALID_ARG;
    }

    if ((map & CACHE_MAP_DCACHE_MASK) == 0) {
        return ESP_ROM_ERR_INVALID_ARG;
    }

    REG_WRITE(CACHE_SYNC_MAP_REG, map);
    REG_WRITE(CACHE_SYNC_ADDR_REG, 0);
    REG_WRITE(CACHE_SYNC_SIZE_REG, 0);
    REG_WRITE(CACHE_SYNC_CTRL_REG, CACHE_WRITEBACK_INVALIDATE_ENA);
    while (!REG_GET_BIT(CACHE_SYNC_CTRL_REG, CACHE_SYNC_DONE));

    REG_WRITE(CACHE_SYNC_CTRL_REG, CACHE_WRITEBACK_INVALIDATE_ENA);
    while (!REG_GET_BIT(CACHE_SYNC_CTRL_REG, CACHE_SYNC_DONE));

    return 0;
}
