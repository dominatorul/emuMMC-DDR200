/* SPDX-License-Identifier: GPL-2.0-only */
/* SD 6.0 card write cache.
 *
 * Without the cache, an A2 card programs flash before it finishes each
 * write, about 2.7 ms for every 32 KiB piece Horizon writes. With the cache
 * enabled the card accepts writes into its RAM and programs them in large
 * batches. Cached data survives only while the card has power, so it is
 * flushed:
 *   - right after every write to the emuMMC system partition,
 *   - once writes have been idle for CacheIdleUs (from the watchdog thread),
 *   - before sleep and shutdown (controller close).
 *
 * The registers follow the SD 6.0 extension register layout, as parsed by
 * Linux (drivers/mmc/core/sd.c). Any failure turns the cache off for the
 * rest of the boot and leaves writes uncached.
 */
#include <string.h>
#include "sdmmc.h"
#include "sd.h"
#include "../utils/ddr_trace.h"
#include "../utils/util.h"

enum {
    CacheIdleUs = 100000,
    CacheFlushTimeoutUs = 1000000,
    PerfCacheEnable = 260,
    PerfCacheFlush = 261,
};

static struct {
    bool probed, supported, enabled, failed;
    u8 fno, page;
    u16 offset;
    _Atomic bool dirty;
    _Atomic u64 last_write;
} cache;

static u32 ext_arg(u8 fno, u8 page, u16 offset, u16 len)
{
    /* [30:27] function, [25:18] page, [17:9] offset, [8:0] length - 1 */
    return (u32)fno << 27 | (u32)page << 18 | (u32)offset << 9 | (u32)(len - 1);
}

static void disable(void)
{
    cache.failed = true;
    cache.supported = false;
    ddr_trace_cache(DdrCacheFailed, 0);
}

/* Read the general information page and find the performance enhancement
   extension. Returns true when the card offers a cache. */
static bool probe(sdmmc_storage_t *storage, u8 *dma)
{
    cache.probed = true;
    if (!storage->scr.sda_spec4 || !(storage->scr.cmds & SD_SCR_CMD48_SUPPORT))
        return false;
    if (!sd_storage_ext_reg(storage, false, ext_arg(0, 0, 0, 512), dma))
        return false;
    u16 len = dma[2] | dma[3] << 8;
    unsigned count = dma[4], next = 16;
    if ((dma[0] & 0xf) != 0 || len > 512)
        return false;
    for (unsigned i = 0; i < count && next <= 512 - 48; ++i) {
        unsigned ext = next;
        u16 sfc = dma[ext] | dma[ext + 1] << 8;
        next = dma[ext + 40] | dma[ext + 41] << 8;
        if (sfc != 2 || dma[ext + 42] != 1)
            continue;
        u32 reg = dma[ext + 44] | dma[ext + 45] << 8 | dma[ext + 46] << 16 | (u32)dma[ext + 47] << 24;
        cache.offset = reg & 0x1ff;
        cache.page = (reg >> 9) & 0xff;
        cache.fno = (reg >> 18) & 0xf;
        if (!sd_storage_ext_reg(storage, false, ext_arg(cache.fno, cache.page, cache.offset, 512), dma))
            return false;
        ddr_trace_cache(DdrCacheProbed, dma[4] | dma[6] << 8);
        return (dma[4] & 1) != 0;
    }
    return false;
}

static bool write_bit(sdmmc_storage_t *storage, u8 *dma, u16 field)
{
    memset(dma, 0, 512);
    dma[0] = 1;
    return sd_storage_ext_reg(storage, true,
        ext_arg(cache.fno, cache.page, cache.offset + field, 1), dma);
}

static bool read_bit(sdmmc_storage_t *storage, u8 *dma, u16 field, bool *set)
{
    if (!sd_storage_ext_reg(storage, false,
        ext_arg(cache.fno, cache.page, cache.offset + field, 1), dma))
        return false;
    *set = dma[0] & 1;
    return true;
}

void sd_cache_prepare_write(sdmmc_storage_t *storage)
{
    if (cache.enabled || cache.failed || (cache.probed && !cache.supported) ||
        storage->sdmmc->id != SDMMC_1 || !storage->ddr.ready)
        return;
    u8 backup[512];
    u8 *dma = (u8 *)sdmmc_borrow_dma(1, backup);
    if (!dma)
        return;
    if (!cache.probed)
        cache.supported = probe(storage, dma);
    bool on = false;
    if (cache.supported) {
        if (write_bit(storage, dma, PerfCacheEnable) && read_bit(storage, dma, PerfCacheEnable, &on) && on) {
            cache.enabled = true;
            ddr_trace_cache(DdrCacheEnabled, 0);
        } else {
            disable();
        }
    }
    sdmmc_restore_dma((char *)dma, backup, sizeof(backup));
}

bool sd_cache_flush(sdmmc_storage_t *storage)
{
    if (!cache.dirty)
        return true;
    cache.dirty = false;
    if (!cache.enabled)
        return true;
    u8 backup[512];
    u8 *dma = (u8 *)sdmmc_borrow_dma(1, backup);
    if (!dma) {
        cache.dirty = true;
        return false;
    }
    u64 start = get_tmr_us();
    bool ok = write_bit(storage, dma, PerfCacheFlush), pending = true;
    /* The card clears the flush bit once its cache is on flash. */
    while (ok && pending && get_tmr_us() - start < CacheFlushTimeoutUs)
        ok = read_bit(storage, dma, PerfCacheFlush, &pending);
    sdmmc_restore_dma((char *)dma, backup, sizeof(backup));
    if (ok && !pending) {
        ddr_trace_cache(DdrCacheFlushed, get_tmr_us() - start);
        return true;
    }
    cache.dirty = true;
    cache.enabled = false;
    disable();
    return false;
}

void sd_cache_wrote(sdmmc_storage_t *storage, bool durable)
{
    if (!cache.enabled)
        return;
    cache.last_write = get_tmr_us();
    cache.dirty = true;
    if (durable)
        sd_cache_flush(storage);
}

/* Power off clears the card's cache enable. The next write enables it
   again. */
void sd_cache_power_lost(void)
{
    cache.enabled = false;
    cache.dirty = false;
}

bool sd_cache_idle_due(u64 now)
{
    return cache.dirty && now - cache.last_write >= CacheIdleUs;
}
