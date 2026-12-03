/* SPDX-License-Identifier: GPL-2.0-only */
#if defined(EMUMMC_DDR200_READ_AHEAD) || defined(EMUMMC_DDR200_ADMA_PROBE)
#include <string.h>
#include "sdmmc.h"
#include "../nx/cache.h"
#include "../nx/svc.h"
#include "../utils/ddr_trace.h"
#include "../utils/util.h"

enum {
    DeviceAlignment = 4 * 1024 * 1024,
#ifdef EMUMMC_DDR200_READ_AHEAD
    ReadAheadBytes = 2 * 1024 * 1024,
    ReadAheadBlocks = ReadAheadBytes / 512,
    ReadAheadRunIn = 512 * 1024 / 512,
#ifdef EMUMMC_DDR200_ADMA_PROBE
    ReadAheadRequest = 64 * 1024 / 512,
#else
    ReadAheadRequest = 256 * 1024 / 512,
    ReadAheadMinEye = 9,
#endif
    ReadStreams = 4,
    ReadStreamIdleUs = 1000000,
#endif
};

typedef struct { Handle das; u64 dma; bool failed; } dma_window_t;
#ifdef EMUMMC_DDR200_ADMA_PROBE
static union {
    _Alignas(0x1000) u8 page[0x1000];
    sdmmc_adma2_descriptor_t entries[SdmmcAdmaDescriptors];
} descriptor_table;
_Static_assert(sizeof(descriptor_table) == 0x1000, "ADMA table page");
static dma_window_t descriptor_mapping;
extern volatile Handle *sdmmc_das_handle;
#endif
static const Handle current_process = 0xFFFF8001u;

#ifdef EMUMMC_DDR200_READ_AHEAD
static struct { _Alignas(0x1000) u8 data[ReadAheadBytes]; } read_window;
typedef struct { u64 next, seen; u32 blocks; } read_stream_t;

/* Both FS storage mutexes protect the cache and its device mapping. */
static struct {
    dma_window_t mapping;
    read_stream_t streams[ReadStreams];
    u32 first;
    u32 blocks;
    bool fill_failed;
#ifdef EMUMMC_DDR200_ADMA_PROBE
    bool adma_verified;
    u8 verified_tap[2];
    u8 verified_upgrade;
#endif
} read_ahead;
#endif

static bool map_window(dma_window_t *mapping, Handle das, void *buffer, size_t bytes, u32 permission)
{
    if (mapping->dma)
        return mapping->das == das;
    if (!das || mapping->failed)
        return false;

    /* The aligned mapping call requires equal 4 MiB offsets. The kernel
       checks the device aperture and rejects any occupied range. */
    const u64 bases[] = {0x04000000, 0x10000000, 0x20000000};
    u64 address = (uintptr_t)buffer;
    for (unsigned i = 0; i < sizeof(bases) / sizeof(bases[0]); ++i) {
        u64 dma = bases[i] | (address & (DeviceAlignment - 1));
        Result rc = svcMapDeviceAddressSpaceAligned(das, current_process, address, bytes,
            dma, permission);
#ifdef EMUMMC_DDR200_READ_AHEAD
        ddr_trace_read_ahead_map(rc);
#endif
#ifdef EMUMMC_DDR200_ADMA_PROBE
        if (mapping == &descriptor_mapping) {
            ddr_trace_descriptor_mapping(false, das, rc);
            ddr_trace_wake(WakeMap, das, rc);
        }
#endif
        if (!rc) {
            mapping->das = das;
            mapping->dma = dma;
            return true;
        }
    }
    mapping->failed = true;
    return false;
}

static void unmap_window(dma_window_t *mapping, void *buffer, size_t bytes)
{
    if (!mapping->dma)
        return;
    Result rc = svcUnmapDeviceAddressSpace(mapping->das, current_process, (uintptr_t)buffer,
        bytes, mapping->dma);
#ifdef EMUMMC_DDR200_ADMA_PROBE
    if (mapping == &descriptor_mapping) {
        ddr_trace_descriptor_mapping(true, mapping->das, rc);
        ddr_trace_wake(WakeRetire, 1, rc);
    }
#endif
#if defined(EMUMMC_DDR200_ADMA_PROBE) && defined(EMUMMC_DDR200_READ_AHEAD)
    else
        ddr_trace_wake(WakeRetire, 0, rc);
#endif
    mapping->dma = 0;
    mapping->failed = rc != 0;
    if (!rc)
        mapping->das = 0;
}

#ifdef EMUMMC_DDR200_READ_AHEAD
u64 sdmmc_read_ahead_dma(const void *buf, u32 blocks)
{
    uintptr_t offset = (uintptr_t)buf - (uintptr_t)read_window.data;
    if (!read_ahead.mapping.dma || !blocks || offset >= ReadAheadBytes ||
        (u64)blocks * 512 > ReadAheadBytes - offset)
        return 0;
    return read_ahead.mapping.dma + offset;
}
#endif

#ifdef EMUMMC_DDR200_ADMA_PROBE
bool sdmmc_adma_remap(void)
{
    unmap_window(&descriptor_mapping, &descriptor_table, sizeof(descriptor_table));
    if (!sdmmc_das_handle || !*sdmmc_das_handle)
        return false;
    /* A new live DAS gets its own validated mapping. A failed unmap on
       the same handle leaves the old mapping quarantined. */
    if (descriptor_mapping.das == 0 || descriptor_mapping.das != *sdmmc_das_handle)
        descriptor_mapping.failed = false;
    return map_window(&descriptor_mapping, *sdmmc_das_handle,
        &descriptor_table, sizeof(descriptor_table), Perm_R);
}

u64 sdmmc_adma_table(u64 dma, u32 bytes)
{
    if (!dma || !bytes || (dma & 7) || bytes > SdmmcAdmaBytes || dma + bytes < dma ||
        !sdmmc_das_handle ||
        (descriptor_mapping.failed && descriptor_mapping.das != *sdmmc_das_handle ?
            !sdmmc_adma_remap() : !map_window(&descriptor_mapping, *sdmmc_das_handle,
            &descriptor_table, sizeof(descriptor_table), Perm_R)))
        return 0;

    unsigned count = 0;
    while (bytes) {
        u16 length = MIN(bytes, SdmmcAdmaChunk);
        descriptor_table.entries[count++] = (sdmmc_adma2_descriptor_t){
            .attributes = SdmmcAdmaTransferValid | (bytes == length ? SdmmcAdmaEnd : 0),
            .length = length, .address_low = (u32)dma, .address_high = (u32)(dma >> 32),
        };
        bytes -= length;
        dma += length;
    }
    armDCacheClean(descriptor_table.entries, count * sizeof(descriptor_table.entries[0]));
    return descriptor_mapping.dma;
}
#endif

#ifdef EMUMMC_DDR200_STREAM
static void stream_reset(void);
#endif

void sdmmc_reset_private_dma(void)
{
#ifdef EMUMMC_DDR200_STREAM
    stream_reset();
#endif
#ifdef EMUMMC_DDR200_READ_AHEAD
    read_ahead.blocks = 0;
    memset(read_ahead.streams, 0, sizeof(read_ahead.streams));
#ifdef EMUMMC_DDR200_ADMA_PROBE
    read_ahead.adma_verified = false;
#endif
#endif
#ifdef EMUMMC_DDR200_ADMA_PROBE
    unmap_window(&descriptor_mapping, &descriptor_table, sizeof(descriptor_table));
    if (!descriptor_mapping.das)
        descriptor_mapping.failed = false;
#endif
#ifdef EMUMMC_DDR200_READ_AHEAD
    unmap_window(&read_ahead.mapping, &read_window, sizeof(read_window));
#endif
}

#ifdef EMUMMC_DDR200_READ_AHEAD
#ifdef EMUMMC_DDR200_STREAM
static void stream_invalidate(u32 sector, u32 blocks);
#endif

void sdmmc_read_ahead_invalidate(u32 sector, u32 blocks)
{
#ifdef EMUMMC_DDR200_STREAM
    stream_invalidate(sector, blocks);
#endif
    if (read_ahead.blocks && blocks &&
        (u64)sector + blocks > read_ahead.first &&
        sector < (u64)read_ahead.first + read_ahead.blocks) {
        read_ahead.blocks = 0;
        memset(read_ahead.streams, 0, sizeof(read_ahead.streams));
    }
}

#ifdef EMUMMC_DDR200_ADMA_PROBE
static unsigned active_tap(const sdmmc_t *host)
{
    return (host->regs->venclkctl >> 16) & 0xff;
}

static unsigned adma_guard(ddr_eye_t eye)
{
    return ddr_eye_width(eye) >= 2 * DdrTapMargin + 2 ? DdrTapMargin : DdrNarrowMargin;
}

static bool guarded_tap(ddr_eye_t eye, unsigned tap, unsigned guard)
{
    return tap >= eye.left + guard && tap + guard <= eye.right;
}

static bool transfer(sdmmc_storage_t *storage, u32 sector, u64 *elapsed)
{
    sdmmc_t *host = storage->sdmmc;
    bool previous = host->prefetch;
    u32 done = 0;
    u64 start = get_tmr_us();
    host->prefetch = true;
    bool ok = sdmmc_storage_transfer(storage, &done, sector, ReadAheadBlocks, read_window.data, false);
    host->prefetch = previous;
    *elapsed = get_tmr_us() - start;
    if (ok && done == ReadAheadBlocks) {
        sdmmc_ddr200_count_io(storage, done, *elapsed);
        return true;
    }
    return false;
}

static bool data_command_failed(const sdmmc_t *host)
{
    u16 errors = host->command_irq >> 16;
    return host->command_failure >= DdrCommandResponse &&
        (errors ? (errors & ~SDHCI_ERR_INT_ADMA_ERROR) != 0 : !(host->command_irq & SDHCI_INT_DMA_END));
}

static bool qualify_adma(sdmmc_storage_t *storage, u32 sector, ddr_eye_t eye, unsigned tap, unsigned alternate)
{
    sdmmc_t *host = storage->sdmmc;
    u64 elapsed;
    ddr_trace_dma_begin();
    memset(read_window.data, 0xa5, ReadAheadBytes);
    bool ok = transfer(storage, sector, &elapsed);
    ddr_trace_dma_sample(DdrDmaBaseline, host, eye, elapsed, ReadAheadBlocks, 0,
        ok ? DdrDmaOk : DdrDmaFailed);
    if (!ok) {
        if (data_command_failed(host))
            sdmmc_ddr200_recover(storage, sector, false);
        return false;
    }
    u64 hash = ddr_data_checksum(read_window.data, ReadAheadBytes);
    memset(read_window.data, (u8)~read_window.data[0], ReadAheadBytes);
    sdmmc_set_ddr200_tap(host, alternate);
    if (active_tap(host) != alternate) {
        sdmmc_set_ddr200_tap(host, tap);
        return false;
    }
    ok = transfer(storage, sector, &elapsed);
    enum DdrDmaResult result = !ok ? DdrDmaFailed :
        (ddr_data_checksum(read_window.data, ReadAheadBytes) == hash ? DdrDmaOk : DdrDmaMismatch);
    ddr_trace_dma_sample(DdrDmaAlternate, host, eye, elapsed, ReadAheadBlocks, 0, result);
    if (result != DdrDmaOk) {
        if (result == DdrDmaFailed && data_command_failed(host))
            sdmmc_ddr200_recover(storage, sector, false);
        else
            sdmmc_set_ddr200_tap(host, tap);
        return false;
    }

    sdmmc_set_ddr200_tap(host, tap);
    if (active_tap(host) != tap)
        return false;
    read_ahead.adma_verified = true;
    read_ahead.verified_tap[0] = tap;
    read_ahead.verified_tap[1] = alternate;
    read_ahead.verified_upgrade = storage->ddr.upgrades;
    return true;
}

static bool fill_adma(sdmmc_storage_t *storage, u32 sector)
{
    ddr_eye_t eye = storage->ddr.history[0].eyes[0];
    unsigned tap = active_tap(storage->sdmmc);
    unsigned guard = adma_guard(eye);
    unsigned a = read_ahead.verified_tap[0], b = read_ahead.verified_tap[1];
    if (!read_ahead.adma_verified || read_ahead.verified_upgrade != storage->ddr.upgrades ||
        (tap != a && tap != b) || !guarded_tap(eye, a, guard) || !guarded_tap(eye, b, guard)) {
        unsigned alternate = guarded_tap(eye, tap + 1, guard) ? tap + 1 : tap - 1;
        bool ok = qualify_adma(storage, sector, eye, tap, alternate);
        if (!ok)
            ddr_trace_batch_refused(DdrBatchTapPair);
        return ok;
    }

    u64 elapsed;
    if (transfer(storage, sector, &elapsed))
        return true;
    if (data_command_failed(storage->sdmmc))
        sdmmc_ddr200_recover(storage, sector, false);
    return false;
}
#endif

static bool read_ahead_eye_ready(const sdmmc_storage_t *storage)
{
    const ddr_history_t *history = &storage->ddr.history[0];
    const sdmmc_t *host = storage->sdmmc;
    if (storage->ddr.rate != DdrRateFull || host->divisor != 199680 || !history->count)
        return false;
    ddr_eye_t eye = history->eyes[0];
#ifdef EMUMMC_DDR200_ADMA_PROBE
    unsigned guard = adma_guard(eye);
    return sdmmc_adma2_supported(host) && ddr_eye_width(eye) >= 2 * guard + 2 &&
        guarded_tap(eye, active_tap(host), guard);
#else
    return ddr_eye_width(eye) >= ReadAheadMinEye;
#endif
}

#ifndef EMUMMC_DDR200_ADMA_PROBE
static bool fill_sdma(sdmmc_storage_t *storage, u32 sector)
{
    sdmmc_t *host = storage->sdmmc;
    u32 done = 0;
    u64 start = get_tmr_us();
    u64 previous_deadline = host->deadline_us;
    host->deadline_us = previous_deadline ? MIN(previous_deadline, start + 200000) : start + 200000;
    bool ok = sdmmc_storage_transfer(storage, &done, sector, ReadAheadBlocks, read_window.data, false);
    host->deadline_us = previous_deadline;
    if (!ok) {
        sdmmc_ddr200_recover(storage, sector, false);
        return false;
    }
    if (done != ReadAheadBlocks)
        return false;
    sdmmc_ddr200_count_io(storage, done, get_tmr_us() - start);
    return true;
}
#endif

static bool refuse_batch(enum DdrBatchRefusal reason)
{
#ifdef EMUMMC_DDR200_ADMA_PROBE
    ddr_trace_batch_refused(reason);
#else
    (void)reason;
#endif
    return false;
}

static u32 advance_stream(u32 sector, u32 blocks, u64 now)
{
    read_stream_t *oldest = &read_ahead.streams[0];
    for (unsigned i = 0; i < ReadStreams; ++i) {
        read_stream_t *stream = &read_ahead.streams[i];
        if (stream->blocks && stream->next == sector && now - stream->seen < ReadStreamIdleUs) {
            u32 preceding = stream->blocks;
            *stream = (read_stream_t){(u64)sector + blocks, now, MIN((u64)preceding + blocks, ReadAheadRunIn)};
            return preceding;
        }
        if (stream->seen < oldest->seen)
            oldest = stream;
    }
    if (blocks >= ReadAheadRequest)
        *oldest = (read_stream_t){(u64)sector + blocks, now, MIN(blocks, ReadAheadRunIn)};
    return 0;
}

static bool serve_batch(sdmmc_storage_t *storage, Handle das, u32 sector, u32 blocks, void *out, u32 preceding)
{
    if (storage->ddr.rate != DdrRateFull || storage->sdmmc->divisor != 199680 ||
        !storage->ddr.ready || read_ahead.fill_failed)
        return refuse_batch(DdrBatchUnavailable);
#ifdef EMUMMC_DDR200_ADMA_PROBE
    if (!sdmmc_adma2_supported(storage->sdmmc))
        return refuse_batch(DdrBatchUnavailable);
#endif

    bool covered = read_ahead.blocks && read_ahead.mapping.das == das &&
        sector >= read_ahead.first && (u64)sector + blocks <= (u64)read_ahead.first + read_ahead.blocks;
    if (!covered) {
        if (!preceding)
            return refuse_batch(blocks < ReadAheadRequest ? DdrBatchSmall : DdrBatchNonAdjacent);
        if (preceding < ReadAheadRunIn)
            return refuse_batch(blocks < ReadAheadRequest ? DdrBatchSmall : DdrBatchRunIn);
        if ((u64)sector + ReadAheadBlocks > storage->sec_cnt || blocks > ReadAheadBlocks)
            return refuse_batch(DdrBatchWindow);

#ifdef EMUMMC_DDR200_ADMA_PROBE
        bool stale = ddr_sweep_stale(&storage->ddr, get_tmr_us());
        if (!sdmmc_ddr200_before_io(storage, sector, false) ||
            ddr_sweep_stale(&storage->ddr, get_tmr_us()))
            return refuse_batch(stale ? DdrBatchStale : DdrBatchUnavailable);
#else
        if (!sdmmc_ddr200_before_io(storage, sector, false))
            return refuse_batch(DdrBatchUnavailable);
#endif
        if (!read_ahead_eye_ready(storage))
            return refuse_batch(DdrBatchEye);
        if (!map_window(&read_ahead.mapping, das, &read_window, sizeof(read_window), Perm_W))
            return refuse_batch(DdrBatchWindow);

        read_ahead.blocks = 0;
#ifdef EMUMMC_DDR200_ADMA_PROBE
        bool ok = fill_adma(storage, sector);
#else
        bool ok = fill_sdma(storage, sector);
#endif
        ddr_trace_read_ahead_fill(ok);
        if (!ok) {
            read_ahead.fill_failed = true;
            memset(read_ahead.streams, 0, sizeof(read_ahead.streams));
            return false;
        }

        read_ahead.first = sector;
        read_ahead.blocks = ReadAheadBlocks;
    }

    memcpy(out, read_window.data + (sector - read_ahead.first) * 512u, blocks * 512u);
    ddr_trace_read_ahead(blocks);
    return true;
}

#ifdef EMUMMC_DDR200_STREAM
/* Sequential stream: the 2 MiB window holds two 1 MiB halves. After a
   sequential read returns, the next 1 MiB CMD18 runs in the background
   while FS copies the data out. Horizon never asks for more than 512 KiB,
   so without this the card idles for its command latency on every call.
   The next emuMMC lock finishes the in-flight read before any other use
   of the host. Reads are CRC checked like every ordinary data command. */
enum {
    StreamHalfBlocks = ReadAheadBlocks / 2,
    StreamRunIn = 256 * 1024 / 512,
    StreamMinRequest = 32 * 1024 / 512,
    /* A reader built from requests under 32 KiB must cover 1 MiB first, so
       short runs of metadata reads never start fills. */
    StreamSmallRunIn = 1024 * 1024 / 512,
    StreamFailureLimit = 8,
    StreamPauseUs = 2000000,
    StreamOverlap = 32 * 1024 / 512,
};

typedef struct { u32 first, blocks, used; } stream_half_t;
static struct {
    stream_half_t half[2];
    sdmmc_storage_t *storage;
    bool inflight;
    u8 inflight_half;
    u32 inflight_first;
    u64 inflight_at;
    /* Up to four sequential readers. Only the active one prefetches. */
    struct { u64 expect, seen; u32 run; bool small; } readers[4];
    int active;
    u32 failures;
    u64 paused_until;
    u64 last_wait_us;
} stream = {.active = -1};

static void stream_drop(stream_half_t *half)
{
    if (half->blocks > half->used)
        ddr_trace_stream(DdrStreamUnusedBlocks, half->blocks - half->used);
    *half = (stream_half_t){0};
}

static u8 *stream_data(unsigned half)
{
    return read_window.data + half * StreamHalfBlocks * 512u;
}

void sdmmc_read_ahead_quiesce(void)
{
    if (!stream.inflight)
        return;
    stream.inflight = false;
    sdmmc_storage_t *storage = stream.storage;
    u32 done = 0;
    u64 wait_start = get_tmr_us();
    bool running = !(storage->sdmmc->regs->norintsts & (SDHCI_INT_DATA_END | SDHCI_INT_ERROR));
    bool ok = sdmmc_storage_read_finish(storage, &done) && done == StreamHalfBlocks;
    ddr_trace_read_ahead_fill(ok);
    stream_half_t *half = &stream.half[stream.inflight_half];
    stream.last_wait_us = 0;
    if (running) {
        stream.last_wait_us = get_tmr_us() - wait_start;
        ddr_trace_stream(DdrStreamWaits, 1);
        ddr_trace_stream(DdrStreamWaitUs, stream.last_wait_us);
    }
    if (ok) {
        *half = (stream_half_t){stream.inflight_first, StreamHalfBlocks, 0};
        /* Count card time, not the idle time before this lock. */
        u64 estimate = (u64)StreamHalfBlocks * 512u / 150u;
        sdmmc_ddr200_count_io(storage, StreamHalfBlocks, MIN(get_tmr_us() - stream.inflight_at, estimate));
        return;
    }
    half->blocks = 0;
    /* The ordinary read path retunes on its own CRC errors. Stop
       prefetching for a while so it gets the next command. */
    stream.paused_until = get_tmr_us() + StreamPauseUs;
    if (++stream.failures >= StreamFailureLimit)
        read_ahead.fill_failed = true;
}

static void stream_reset(void)
{
    sdmmc_read_ahead_quiesce();
    stream_drop(&stream.half[0]);
    stream_drop(&stream.half[1]);
    memset(stream.readers, 0, sizeof(stream.readers));
    stream.active = -1;
}

static void stream_invalidate(u32 sector, u32 blocks)
{
    sdmmc_read_ahead_quiesce();
    for (unsigned i = 0; i < 2; ++i) {
        stream_half_t *half = &stream.half[i];
        if (half->blocks && blocks && (u64)sector + blocks > half->first &&
            sector < (u64)half->first + half->blocks)
            stream_drop(half);
    }
}

static const stream_half_t *stream_lookup(u32 sector, unsigned *index)
{
    for (unsigned i = 0; i < 2; ++i) {
        const stream_half_t *half = &stream.half[i];
        if (half->blocks && sector >= half->first && sector < (u64)half->first + half->blocks) {
            *index = i;
            return half;
        }
    }
    return NULL;
}

static bool stream_serve(u32 sector, u32 blocks, u8 *out)
{
    u32 at = sector, left = blocks;
    while (left) {
        unsigned index = 0;
        const stream_half_t *found = stream_lookup(at, &index);
        stream_half_t *half = &stream.half[index];
        (void)found;
        u32 count = MIN(left, half->first + half->blocks - at);
        half->used += count;
        memcpy(out, stream_data(index) + (at - half->first) * 512u, count * 512u);
        /* Callers may treat this buffer as DMA output. Put the copy in
           memory so a later cache invalidate cannot discard it. */
        armDCacheFlush(out, count * 512u);
        out += count * 512u;
        at += count;
        left -= count;
    }
    ddr_trace_read_ahead(blocks);
    return true;
}

/* Start the next fill. Halves holding [keep, end) are still being copied
   out by the caller and are never overwritten. */
static u8 stream_prefetch(sdmmc_storage_t *storage, Handle das, u32 keep, u32 end)
{
    sdmmc_t *host = storage->sdmmc;
    if (stream.inflight)
        return DdrStreamFull;
    if ( read_ahead.fill_failed || get_tmr_us() < stream.paused_until || !storage->ddr.ready ||
        host->handoff_sdma || host->wake_sdma || host->wake_commands || !sdmmc_adma2_supported(host))
        return 0;

    /* Skip past data that is already buffered ahead of the reader. */
    u64 fetch = end;
    bool busy[2] = {false, false};
    for (unsigned i = 0; i < 2; ++i) {
        const stream_half_t *half = &stream.half[i];
        busy[i] = half->blocks && end > half->first && keep < (u64)half->first + half->blocks;
    }
    for (unsigned pass = 0; pass < 2; ++pass) {
        unsigned index;
        const stream_half_t *half = stream_lookup(fetch, &index);
        if (!half)
            break;
        busy[index] = true;
        fetch = (u64)half->first + half->blocks;
    }
    unsigned target = busy[0] ? 1 : 0;
    if (busy[target]) {
        ddr_trace_stream(DdrStreamNoFreeHalf, 1);
        return DdrStreamFull;
    }
    if (fetch + StreamHalfBlocks > storage->sec_cnt)
        return 0;
    if (!sdmmc_ddr200_before_io(storage, fetch, false) || !storage->ddr.ready)
        return 0;
    if (!map_window(&read_ahead.mapping, das, &read_window, sizeof(read_window), Perm_W))
        return 0;

    stream_drop(&stream.half[target]);
    stream.storage = storage;
    if (!sdmmc_storage_read_issue(storage, fetch, StreamHalfBlocks, stream_data(target))) {
        ddr_trace_read_ahead_fill(false);
        stream.paused_until = get_tmr_us() + StreamPauseUs;
        if (++stream.failures >= StreamFailureLimit)
            read_ahead.fill_failed = true;
        return 0;
    }
    stream.inflight = true;
    stream.inflight_half = target;
    stream.inflight_first = fetch;
    stream.inflight_at = get_tmr_us();
    return DdrStreamIssued;
}

static bool stream_covered(u32 sector, u32 blocks)
{
    u32 at = sector, left = blocks;
    while (left) {
        unsigned index;
        const stream_half_t *half = stream_lookup(at, &index);
        if (!half)
            return false;
        u32 count = MIN(left, half->first + half->blocks - at);
        at += count;
        left -= count;
    }
    return true;
}

/* Entered with the emuMMC locks held but without the lock-time wait, so a
   background read may still be running. Data in finished halves is served
   without waiting for it. Every other path waits first. */
int sdmmc_stream_read(sdmmc_storage_t *storage, Handle das, u32 sector, u32 blocks, void *out)
{
    bool usable = out && blocks && storage->has_sector_access && storage->sdmmc->id == SDMMC_1 &&
        (u64)sector + blocks <= storage->sec_cnt && das && sdmmc_get_sd_inserted();
    if (!usable) {
        stream_reset();
        return sdmmc_storage_read(storage, sector, blocks, out);
    }
    if (read_ahead.mapping.dma && read_ahead.mapping.das != das)
        stream_reset();

    /* Metadata and other reads elsewhere must not end a stream. A request
       continues a reader if it lands just past its last read (within
       1 MiB past for the active reader), or in data buffered or in flight for the active reader.
       Other requests start a new reader in the oldest non-active slot. A
       reader takes over the window after 256 KiB of adjacent reads, or
       1 MiB if it started with a request under 32 KiB. */
    u64 end = (u64)sector + blocks;
    u64 now = get_tmr_us();
    u8 flags = 0;
    int match = -1;
    for (int i = 0; i < 4; ++i) {
        u64 expect = stream.readers[i].expect;
        /* FS rereads the cluster tail before the next read, so a request
           may start up to 32 KiB before the last end. */
        u64 slack = i == stream.active ? StreamHalfBlocks : 1;
        if (stream.readers[i].seen && (u64)sector + StreamOverlap >= expect &&
            (sector < expect || sector - expect < slack)) {
            match = i;
            if (sector > expect)
                flags |= DdrStreamSkip;
            break;
        }
    }
    bool inflight_hit = stream.inflight && sector >= stream.inflight_first &&
        sector < (u64)stream.inflight_first + StreamHalfBlocks;
    if (match < 0 && stream.active >= 0 && (inflight_hit || stream_covered(sector, blocks)))
        match = stream.active;
    if (match >= 0) {
        stream.readers[match].run = MIN(stream.readers[match].run + blocks, StreamSmallRunIn);
        stream.readers[match].expect = MAX(stream.readers[match].expect, end);
        stream.readers[match].seen = now;
    } else {
        int oldest = 0;
        for (int i = 1; i < 4; ++i)
            if (stream.readers[i].seen < stream.readers[oldest].seen && i != stream.active)
                oldest = i;
        if (oldest == stream.active)
            oldest = (oldest + 1) % 4;
        bool small = blocks < StreamMinRequest;
        stream.readers[oldest].expect = end;
        stream.readers[oldest].run = 0;
        stream.readers[oldest].seen = now;
        stream.readers[oldest].small = small;
        if (!small) {
            flags |= DdrStreamRestart;
            ddr_trace_stream(DdrStreamRestarts, 1);
        } else {
            flags |= DdrStreamSide;
            ddr_trace_stream(DdrStreamSideReads, 1);
        }
    }

    /* Any read of the active stream may start the next fill, including
       the small cluster-tail reads that often finish waiting for one. */
    bool streaming = false;
    if (match >= 0) {
        bool small = stream.readers[match].small;
        streaming = stream.readers[match].run >= (small ? StreamSmallRunIn : StreamRunIn) &&
            stream.readers[match].expect == end &&
            (small || blocks >= StreamMinRequest || match == stream.active);
    }
    if (streaming)
        stream.active = match;
    stream.last_wait_us = 0;
    bool ok;
    if (!stream_covered(sector, blocks)) {
        bool was_inflight = stream.inflight;
        sdmmc_read_ahead_quiesce();
        if (was_inflight && stream.last_wait_us)
            flags |= DdrStreamWaited;
        if (!stream_covered(sector, blocks)) {
            if (!(flags & DdrStreamSide)) {
                flags |= DdrStreamMiss;
                ddr_trace_stream(DdrStreamMisses, 1);
                ddr_trace_stream(DdrStreamMissBlocks, blocks);
            }
            ok = sdmmc_storage_read(storage, sector, blocks, out);
            if (ok && streaming)
                flags |= stream_prefetch(storage, das, sector, sector + blocks);
            ddr_trace_stream_request(sector, blocks, flags, stream.last_wait_us);
            return ok;
        }
    }
    /* Keep the card busy: start the next fill before copying out. */
    if (streaming)
        flags |= stream_prefetch(storage, das, sector, sector + blocks);
    ok = stream_serve(sector, blocks, out);
    ddr_trace_stream_request(sector, blocks, flags | DdrStreamServed, stream.last_wait_us);
    return ok;
}
#endif

bool sdmmc_read_ahead(sdmmc_storage_t *storage, Handle das, u32 sector, u32 blocks, void *out)
{
    if (!out || !blocks || !storage->has_sector_access || storage->sdmmc->id != SDMMC_1 ||
        (u64)sector + blocks > storage->sec_cnt)
        return false;
    if (!sdmmc_get_sd_inserted()) {
        sdmmc_reset_private_dma();
        return false;
    }

    u32 preceding = advance_stream(sector, blocks, get_tmr_us());
    bool served = serve_batch(storage, das, sector, blocks, out, preceding);
#ifdef EMUMMC_DDR200_ADMA_PROBE
    if (preceding)
        ddr_trace_batch_seq(blocks, served);
#endif
    return served;
}
#endif
#endif
