/* SPDX-License-Identifier: GPL-2.0-only */
#include <string.h>
#include "sdmmc.h"
#include "../nx/cache.h"
#include "../nx/svc.h"
#include "../utils/ddr_trace.h"
#include "../utils/util.h"

enum {
    DeviceAlignment = 4 * 1024 * 1024,
    ReadAheadBytes = 2 * 1024 * 1024,
    ReadAheadBlocks = ReadAheadBytes / 512,
};

typedef struct { Handle das; u64 dma; bool failed; } dma_window_t;
/* One device-mapped page holds the ADMA2 descriptors and a 512-byte buffer
   for SD extension register commands. The buffer belongs to whoever holds
   the SD I/O lock, so the cache code never needs an FS DMA buffer. */
enum { ExtRegOffset = 0x800 };
static union {
    _Alignas(0x1000) u8 page[0x1000];
    sdmmc_adma2_descriptor_t entries[SdmmcAdmaDescriptors];
} descriptor_table;
_Static_assert(sizeof(descriptor_table) == 0x1000, "ADMA table page");
_Static_assert(sizeof(descriptor_table.entries) <= ExtRegOffset, "descriptors fit below the register buffer");
static dma_window_t descriptor_mapping;
extern volatile Handle *sdmmc_das_handle;
static const Handle current_process = 0xFFFF8001u;

static struct { _Alignas(0x1000) u8 data[ReadAheadBytes]; } read_window;

/* The SD I/O lock protects the window and its device mapping. */
static struct {
    dma_window_t mapping;
    bool fill_failed;
} read_ahead;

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
        ddr_trace_read_ahead_map(rc);
        if (mapping == &descriptor_mapping) {
            ddr_trace_descriptor_mapping(false, das, rc);
        }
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
    if (mapping == &descriptor_mapping)
        ddr_trace_descriptor_mapping(true, mapping->das, rc);
    mapping->dma = 0;
    mapping->failed = rc != 0;
    if (!rc)
        mapping->das = 0;
}

static bool map_descriptor_page(void)
{
    if (!sdmmc_das_handle)
        return false;
    if (descriptor_mapping.failed && descriptor_mapping.das != *sdmmc_das_handle)
        return sdmmc_adma_remap();
    return map_window(&descriptor_mapping, *sdmmc_das_handle,
        &descriptor_table, sizeof(descriptor_table), Perm_Rw);
}

/* The device address of buf, when [buf, buf + bytes) lies inside
   [base, base + size). `mapped` is where the mapping starts, which is not
   always `base`: the register buffer sits 0x800 into its page. */
static u64 window_dma(const dma_window_t *mapping, const void *mapped, const void *base,
    size_t size, const void *buf, u64 bytes)
{
    uintptr_t offset = (uintptr_t)buf - (uintptr_t)base;
    if (!mapping->dma || !bytes || offset >= size || bytes > size - offset)
        return 0;
    return mapping->dma + ((uintptr_t)buf - (uintptr_t)mapped);
}

u64 sdmmc_private_dma(const void *buf, u64 bytes)
{
    u64 dma = window_dma(&read_ahead.mapping, &read_window, read_window.data, ReadAheadBytes,
        buf, bytes);
    return dma ? dma : window_dma(&descriptor_mapping, &descriptor_table,
        descriptor_table.page + ExtRegOffset, 512, buf, bytes);
}

u8 *sdmmc_ext_reg_buffer(void)
{
    return map_descriptor_page() ? descriptor_table.page + ExtRegOffset : NULL;
}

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
        &descriptor_table, sizeof(descriptor_table), Perm_Rw);
}

u64 sdmmc_adma_table(u64 dma, u32 bytes)
{
    if (!dma || !bytes || (dma & 7) || bytes > SdmmcAdmaBytes || dma + bytes < dma ||
        !map_descriptor_page())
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

static void stream_reset(void);

void sdmmc_reset_private_dma(void)
{
    stream_reset();
    unmap_window(&descriptor_mapping, &descriptor_table, sizeof(descriptor_table));
    if (!descriptor_mapping.das)
        descriptor_mapping.failed = false;
    unmap_window(&read_ahead.mapping, &read_window, sizeof(read_window));
}

static void stream_invalidate(u32 sector, u32 blocks);

void sdmmc_read_ahead_invalidate(u32 sector, u32 blocks)
{
    stream_invalidate(sector, blocks);
}

/* Sequential stream: the 2 MiB window holds two 1 MiB halves. After a
   sequential read returns, the next 1 MiB CMD18 runs in the background
   while FS copies the data out. Horizon never asks for more than 512 KiB,
   so without this the card idles for its command latency on every call.
   A 4 MiB window does not fit: FS fails to boot with the extra BSS. A
   3 MiB window (1.5 MiB commands) boots but reads at 130 MB/s instead of
   148 on a Samsung PRO Plus, so the card prefers 1 MiB commands.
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
    /* No fill starts until writes near a reader have been quiet this long.
       FS reads around its small writes look sequential, and every write
       would wait for the fill and then discard it: 4 KiB writes ran a
       third slower than stock, with 240 MiB of fills unused in a minute of
       writing. Pausing for every write cost 5% of read speed, because
       Horizon writes elsewhere on the card in the background. */
    StreamWriteQuietUs = 250000,
    StreamWriteNearBlocks = 64 * 1024 * 1024 / 512,
    StreamOverlap = 32 * 1024 / 512,
};
_Static_assert(StreamHalfBlocks * 512 <= SdmmcAdmaBytes, "one fill is one ADMA2 chain");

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
    u64 last_write_us;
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

/* Called for every SD write. */
static void stream_invalidate(u32 sector, u32 blocks)
{
    u64 first = sector, last = (u64)sector + blocks;
    for (unsigned i = 0; i < 4; ++i) {
        u64 expect = stream.readers[i].expect;
        if (stream.readers[i].seen && last + StreamWriteNearBlocks > expect &&
            first < expect + StreamWriteNearBlocks)
            stream.last_write_us = get_tmr_us();
    }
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
    u64 now = get_tmr_us();
    if (read_ahead.fill_failed || now < stream.paused_until ||
        (stream.last_write_us && now - stream.last_write_us < StreamWriteQuietUs) || !storage->ddr.ready ||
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
       continues a reader if it lands just past its last read (for the
       active reader, up to one half past), or in data buffered or in
       flight for the active reader.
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

