/* SD 6.0 write cache against a model of the card's extension registers. */
#include <assert.h>
#include <stdio.h>
#include "../source/emmc/sd_cache.c"

enum { PerfFno = 2, PerfPage = 1, PerfOffset = 0 };

static u8 general[512], perf[512], buffer[512];
static u64 now = 1000;
static unsigned commands, flush_polls, fail_from = ~0u;
static bool map_ok = true;

u8 *sdmmc_ext_reg_buffer(void) { return map_ok ? buffer : NULL; }
u64 get_tmr_us(void) { return now; }

static unsigned flushes, flush_failures, enables, failures, lost;
static enum DdrCacheStatus status;
void ddr_trace_cache(enum DdrCacheEvent event, u64 detail)
{
    (void)detail;
    flushes += event == DdrCacheFlushed;
    flush_failures += event == DdrCacheFlushFailed;
    lost += event == DdrCacheLost;
}
void ddr_trace_cache_status(enum DdrCacheStatus code, u32 scr, u32 detail)
{
    (void)scr; (void)detail;
    status = code;
    enables += code == DdrCacheEnabled;
    failures += code >= DdrCacheEnableFailed;
}

/* CMD48/CMD49: one 512-byte block, argument as in the SD 6.0 spec. */
int sd_storage_ext_reg(sdmmc_storage_t *storage, bool write, u32 arg, void *buf)
{
    (void)storage;
    assert(buf == buffer);
    if (commands++ >= fail_from)
        return 0;
    unsigned fno = arg >> 27 & 0xf, page = arg >> 18 & 0xff, offset = arg >> 9 & 0x1ff;
    unsigned len = (arg & 0x1ff) + 1;
    u8 *reg = fno == 0 && page == 0 ? general :
        fno == PerfFno && page == PerfPage ? perf : NULL;
    assert(reg && offset + len <= 512);
    if (!write) {
        memset(buf, 0, 512);
        memcpy(buf, reg + offset, len);
        /* The card needs two polls to finish a flush. */
        if (reg == perf && offset == PerfOffset + 261 && reg[261] && ++flush_polls == 2)
            reg[261] = 0;
        return 1;
    }
    assert(reg == perf && len == 1 && (offset == 260 || offset == 261));
    reg[offset] = ((u8 *)buf)[0];
    if (offset == 261)
        flush_polls = 0;
    return 1;
}

static sdmmc_t host;
static sdmmc_storage_t card = {.sdmmc = &host};

static void make_card(bool cache)
{
    memset(general, 0, sizeof(general));
    memset(perf, 0, sizeof(perf));
    general[2] = 64; /* length */
    general[4] = 1;  /* one extension */
    u8 *ext = general + 16;
    ext[0] = 2;      /* performance enhancement */
    ext[42] = 1;     /* one register block */
    u32 reg = PerfFno << 18 | PerfPage << 9 | PerfOffset;
    memcpy(ext + 44, &reg, 4);
    perf[4] = cache;
    perf[6] = 31;
    card.scr.sda_spec4 = 1;
    card.scr.cmds = SD_SCR_CMD48_SUPPORT;
    card.ddr.ready = true;
}

static void reset(void)
{
    sd_cache_power_lost();
    commands = flush_polls = flushes = flush_failures = enables = failures = lost = 0;
    fail_from = ~0u;
}

int main(void)
{
    /* No watchdog: never enable. */
    make_card(true);
    sd_cache_prepare_write(&card, false);
    assert(!commands && !cache.enabled && status == DdrCacheNoWatchdog);

    /* Enable once, stay quiet until the idle deadline, then flush. */
    sd_cache_prepare_write(&card, true);
    assert(cache.enabled && perf[260] == 1 && enables == 1 && commands == 4);
    sd_cache_prepare_write(&card, true);
    assert(commands == 4);
    sd_cache_wrote();
    assert(!sd_cache_idle_due(now) && sd_cache_idle_due(now + CacheIdleUs));
    assert(sd_cache_flush(&card) && flushes == 1 && !perf[261] && flush_polls == 2);
    assert(!sd_cache_idle_due(now + CacheIdleUs) && sd_cache_flush(&card) && flushes == 1);

    /* A failed flush stays dirty and is retried later. */
    sd_cache_wrote();
    fail_from = commands;
    assert(!sd_cache_flush(&card) && flush_failures == 1 && sd_cache_idle_due(now + CacheIdleUs));
    fail_from = ~0u;
    assert(sd_cache_flush(&card) && flushes == 2);

    /* Power loss with dirty data is reported, and the cache is enabled
       again on the next write. */
    sd_cache_wrote();
    sd_cache_power_lost();
    assert(lost == 1 && !cache.enabled && !sd_cache_idle_due(~0ull));
    reset();
    perf[260] = 0;
    sd_cache_prepare_write(&card, true);
    assert(cache.enabled && commands == 4);

    /* A lost enable readback assumes the cache may be on, keeps flushing,
       and does not retry the enable during this power cycle. */
    reset();
    fail_from = 3;
    sd_cache_prepare_write(&card, true);
    assert(cache.enabled && failures == 1 && status == DdrCacheEnableUnconfirmed);
    fail_from = ~0u;
    sd_cache_wrote();
    assert(sd_cache_idle_due(now + CacheIdleUs) && sd_cache_flush(&card));
    unsigned before = commands;
    cache.enabled = false;
    sd_cache_prepare_write(&card, true);
    assert(commands == before);

    /* Cards without a cache, or without CMD48, are left alone. */
    reset();
    make_card(false);
    sd_cache_prepare_write(&card, true);
    assert(!cache.enabled && commands == 2 && status == DdrCacheUnsupported);
    sd_cache_wrote();
    assert(!sd_cache_idle_due(~0ull));
    reset();
    make_card(true);
    card.scr.cmds = 0;
    sd_cache_prepare_write(&card, true);
    assert(!cache.enabled && !commands && status == DdrCacheNoCmd48);

    /* A missing register buffer skips the cache. */
    reset();
    make_card(true);
    map_ok = false;
    sd_cache_prepare_write(&card, true);
    assert(!cache.enabled && !commands && status == DdrCacheNoBuffer);

    puts("SD write cache probes, enables, flushes on idle, retries failed flushes and handles power loss");
}
