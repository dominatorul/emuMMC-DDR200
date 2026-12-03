/* SPDX-License-Identifier: GPL-2.0-only */
/* SD 6.0 card write cache.
 *
 * Without the cache, the card programs flash before it finishes each write,
 * about 2.7 ms for every 32 KiB piece Horizon writes. With the cache on, the
 * card takes writes into its RAM and programs them in larger batches.
 * Cached data lives only while the card has power, so it is flushed:
 *   - after every write to the emuMMC NAND image, before FS sees success,
 *   - once SD writes have been idle for CacheIdleUs (watchdog thread),
 *   - before sleep and shutdown (eMMC controller close).
 *
 * Register layout as in Linux drivers/mmc/core/sd.c: general information at
 * function 0, page 0; the performance enhancement extension (SFC 2) points
 * at a register block with cache support in byte 4 bit 0, Cache Enable at
 * offset 260 and Flush Cache at offset 261.
 *
 * Every call except sd_cache_idle_due needs the SD I/O lock.
 */
#include <stdatomic.h>
#include <string.h>
#include "sdmmc.h"
#include "sd.h"
#include "../utils/ddr_trace.h"
#include "../utils/util.h"

enum {
    CacheIdleUs = 100000,
    CacheBudgetUs = 1000000,
    PerfCacheSupport = 4,
    PerfCacheEnable = 260,
    PerfCacheFlush = 261,
    SfcPerformance = 2,
};

static struct {
    bool probed, supported, enabled;
    u32 detail; /* for the trace, see ddr_trace_cache_status */
    u8 fno, page;
    u16 offset;
    /* 0 when clean, else when the idle flush is due. */
    _Atomic u64 flush_at;
} cache;

static u32 ext_arg(u8 fno, u8 page, u16 offset, u16 len)
{
    /* [30:27] function, [25:18] page, [17:9] offset, [8:0] length - 1 */
    return (u32)fno << 27 | (u32)page << 18 | (u32)offset << 9 | (u32)(len - 1);
}

static u64 begin_budget(sdmmc_t *host)
{
    u64 old = host->deadline_us;
    host->deadline_us = get_tmr_us() + CacheBudgetUs;
    if (old)
        host->deadline_us = MIN(old, host->deadline_us);
    return old;
}

static u16 le16(const u8 *p) { return p[0] | p[1] << 8; }

static void report(const sdmmc_storage_t *storage, enum DdrCacheStatus status, u32 detail)
{
    const sd_scr_t *scr = &storage->scr;
    ddr_trace_cache_status(status, (scr->sda_vsn & 0xf) | (scr->sda_spec3 & 1) << 4 |
        (scr->sda_spec4 & 1) << 5 | (scr->cmds & 0xf) << 8, detail);
}

/* Find the performance extension. True when the card offers a cache. */
static bool probe(sdmmc_storage_t *storage, u8 *buf)
{
    if (!storage->scr.sda_spec4 || !(storage->scr.cmds & SD_SCR_CMD48_SUPPORT)) {
        report(storage, DdrCacheNoCmd48, 0);
        return false;
    }
    /* A known pattern shows whether the card's data reached the buffer. */
    memset(buf, 0xa5, 512);
    if (!sd_storage_ext_reg(storage, false, ext_arg(0, 0, 0, 512), buf)) {
        report(storage, DdrCacheInfoFailed, 0);
        return false;
    }
    unsigned length = le16(buf + 2), count = buf[4], next = 16, untouched = 0;
    for (unsigned i = 0; i < 512; ++i)
        untouched += buf[i] == 0xa5;
    if (le16(buf) != 0 || length > 512 || !count) {
        /* count | length << 8 | untouched bytes << 18 | revision != 0 << 28 */
        report(storage, !count && le16(buf) == 0 && length <= 512 ? DdrCacheNoExtension :
            DdrCacheBadInfo, count | MIN(length, 1023u) << 8 | MIN(untouched, 1023u) << 18 |
            (u32)(le16(buf) != 0) << 28);
        return false;
    }
    cache.detail = count | (u32)le16(buf + 16) << 16;
    for (unsigned i = 0; i < count && next >= 16 && next + 48 <= length; ++i) {
        const u8 *ext = buf + next;
        next = le16(ext + 40);
        if (le16(ext) != SfcPerformance || ext[42] != 1)
            continue;
        u32 reg = ext[44] | ext[45] << 8 | ext[46] << 16 | (u32)ext[47] << 24;
        cache.offset = reg & 0x1ff;
        cache.page = (reg >> 9) & 0xff;
        cache.fno = (reg >> 18) & 0xf;
        if (cache.offset + PerfCacheFlush >= 512 ||
            !sd_storage_ext_reg(storage, false, ext_arg(cache.fno, cache.page, cache.offset, 8), buf)) {
            report(storage, DdrCachePerfFailed, cache.detail);
            return false;
        }
        cache.detail |= (u32)buf[PerfCacheSupport] << 8;
        bool supported = buf[PerfCacheSupport] & 1;
        if (!supported)
            report(storage, DdrCacheUnsupported, cache.detail);
        return supported;
    }
    report(storage, DdrCacheNoExtension, cache.detail);
    return false;
}

static bool write_bit(sdmmc_storage_t *storage, u8 *buf, u16 field)
{
    memset(buf, 0, 512);
    buf[0] = 1;
    return sd_storage_ext_reg(storage, true,
        ext_arg(cache.fno, cache.page, cache.offset + field, 1), buf);
}

static bool read_bit(sdmmc_storage_t *storage, u8 *buf, u16 field, bool *set)
{
    if (!sd_storage_ext_reg(storage, false,
            ext_arg(cache.fno, cache.page, cache.offset + field, 1), buf))
        return false;
    *set = buf[0] & 1;
    return true;
}

/* can_flush: something will flush idle data (the watchdog thread runs). */
void sd_cache_prepare_write(sdmmc_storage_t *storage, bool can_flush)
{
    if (cache.enabled || (cache.probed && !cache.supported) || !storage->ddr.ready)
        return;
    if (!can_flush) {
        report(storage, DdrCacheNoWatchdog, 0);
        return;
    }
    u8 *buf = sdmmc_ext_reg_buffer();
    if (!buf) {
        report(storage, DdrCacheNoBuffer, 0);
        return;
    }
    u64 old = begin_budget(storage->sdmmc);
    if (!cache.probed) {
        cache.supported = probe(storage, buf);
        cache.probed = true;
    }
    if (cache.supported) {
        /* Once the enable command is sent the card may have the cache on,
           so only a readback of 0 counts as off. */
        bool on = true;
        bool sent = write_bit(storage, buf, PerfCacheEnable);
        bool known = read_bit(storage, buf, PerfCacheEnable, &on);
        cache.enabled = on;
        if (sent && known && on) {
            report(storage, DdrCacheEnabled, cache.detail);
        } else {
            /* Don't try again until the next power cycle. */
            cache.supported = false;
            report(storage, !sent ? DdrCacheEnableFailed : !known ? DdrCacheEnableUnconfirmed :
                DdrCacheEnableIgnored, cache.detail);
        }
    }
    storage->sdmmc->deadline_us = old;
}

bool sd_cache_flush(sdmmc_storage_t *storage)
{
    if (!atomic_load(&cache.flush_at))
        return true;
    u8 *buf = sdmmc_ext_reg_buffer();
    u64 start = get_tmr_us();
    sdmmc_t *host = storage->sdmmc;
    u64 old = begin_budget(host);
    /* The write ends when the card releases busy. The card clears the
       bit once its cache is on flash. */
    bool pending = true;
    bool ok = buf && write_bit(storage, buf, PerfCacheFlush);
    while (ok && pending && get_tmr_us() < host->deadline_us)
        ok = read_bit(storage, buf, PerfCacheFlush, &pending);
    host->deadline_us = old;
    if (ok && !pending) {
        atomic_store(&cache.flush_at, 0);
        ddr_trace_cache(DdrCacheFlushed, get_tmr_us() - start);
        return true;
    }
    /* Keep the data marked dirty and try again after another idle period. */
    atomic_store(&cache.flush_at, get_tmr_us() + CacheIdleUs);
    ddr_trace_cache(DdrCacheFlushFailed, 0);
    return false;
}

void sd_cache_wrote(void)
{
    if (cache.enabled)
        atomic_store(&cache.flush_at, get_tmr_us() + CacheIdleUs);
}

/* Power off and card reinitialization (CMD0) clear Cache Enable. */
void sd_cache_power_lost(void)
{
    if (atomic_exchange(&cache.flush_at, 0))
        ddr_trace_cache(DdrCacheLost, 0);
    cache.enabled = false;
    cache.probed = false;
}

bool sd_cache_idle_due(u64 now)
{
    u64 due = atomic_load_explicit(&cache.flush_at, memory_order_relaxed);
    return due && now >= due;
}
