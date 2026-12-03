/* SPDX-License-Identifier: GPL-2.0-only */
/* Host model of the background sequential stream: data integrity,
   overlap of the in-flight read with the caller, write invalidation,
   failure pause and reset. */
#include <assert.h>
#include <stdio.h>
#include "../source/emmc/sdmmc_read_ahead.c"

enum { Sectors = 1u << 20 };
static u64 time_us = 10;
static bool issue_fails, finish_fails, before_io_ok = true;
static unsigned issued, finished, plain_reads, plain_blocks;
static u32 inflight_sector, inflight_count;
static void *inflight_buf;
static bool pending;
static u32 generation;   /* bumps when the "card" is written */
static u32 written_lo, written_hi;

u64 get_tmr_us(void) { return time_us += 5; }
bool sdmmc_get_sd_inserted(void) { return true; }
/* The device address each mapping got, by the CPU address it starts at. */
static struct { u64 address, dma; } mappings[4];
Result svcMapDeviceAddressSpaceAligned(Handle das, Handle process, u64 address, u64 size, u64 dma, u32 perm)
{
    (void)das; (void)process; (void)size; (void)perm;
    for (unsigned i = 0; i < 4; ++i)
        if (!mappings[i].address) {
            mappings[i].address = address;
            mappings[i].dma = dma;
            break;
        }
    return 0;
}
static u64 device_address(const void *cpu)
{
    for (unsigned i = 0; i < 4; ++i)
        if (mappings[i].address && (uintptr_t)cpu >= mappings[i].address &&
            (uintptr_t)cpu - mappings[i].address < 0x400000)
            return mappings[i].dma + ((uintptr_t)cpu - mappings[i].address);
    return 0;
}
Result svcUnmapDeviceAddressSpace(Handle das, Handle process, u64 address, u64 size, u64 dma)
{ (void)das; (void)process; (void)address; (void)size; (void)dma; return 0; }
void armDCacheFlush(void *addr, size_t size) { (void)addr; (void)size; }
void armDCacheClean(void *addr, size_t size) { (void)addr; (void)size; }

static u8 card_byte(u32 sector, u32 offset)
{
    u32 g = sector >= written_lo && sector < written_hi ? generation : 0;
    return (u8)(sector * 31u + offset * 7u + g * 13u);
}
static void fill(u8 *out, u32 sector, u32 count)
{
    for (u32 s = 0; s < count; ++s)
        for (u32 i = 0; i < 512; ++i)
            out[s * 512 + i] = card_byte(sector + s, i);
}

int sdmmc_storage_read(sdmmc_storage_t *storage, u32 sector, u32 count, void *buf)
{
    (void)storage;
    assert(!pending);
    ++plain_reads;
    plain_blocks += count;
    fill(buf, sector, count);
    return 1;
}
bool sdmmc_storage_read_issue(sdmmc_storage_t *storage, u32 sector, u32 count, void *buf)
{
    (void)storage;
    assert(!pending);
    assert((u8 *)buf >= read_window.data && (u8 *)buf + count * 512 <= read_window.data + sizeof(read_window.data));
    if (issue_fails)
        return false;
    ++issued;
    pending = true;
    inflight_sector = sector;
    inflight_count = count;
    inflight_buf = buf;
    return true;
}
bool sdmmc_storage_read_finish(sdmmc_storage_t *storage, u32 *done)
{
    (void)storage;
    assert(pending);
    pending = false;
    ++finished;
    if (finish_fails) {
        memset(inflight_buf, 0xee, inflight_count * 512);
        *done = 0;
        return false;
    }
    fill(inflight_buf, inflight_sector, inflight_count);
    *done = inflight_count;
    return true;
}
bool sdmmc_ddr200_before_io(sdmmc_storage_t *storage, u32 sector, bool writing)
{ (void)storage; (void)sector; (void)writing; assert(!pending); return before_io_ok; }
void sdmmc_ddr200_count_io(sdmmc_storage_t *storage, u32 blocks, u64 elapsed)
{ (void)storage; assert(blocks && elapsed <= blocks * 4); }
/* Legacy read-ahead references that the stream build never reaches. */
int sdmmc_storage_transfer(sdmmc_storage_t *s, u32 *d, u32 a, u32 b, void *c, u32 w)
{ (void)s; (void)d; (void)a; (void)b; (void)c; (void)w; assert(false); return 0; }
bool sdmmc_ddr200_recover(sdmmc_storage_t *s, u32 sector, bool degrade)
{ (void)s; (void)sector; (void)degrade; assert(false); return false; }
void sdmmc_set_ddr200_tap(sdmmc_t *h, u32 tap) { (void)h; (void)tap; assert(false); }
void ddr_trace_read_ahead(u32 blocks) { (void)blocks; }
void ddr_trace_read_ahead_map(Result r) { assert(!r); }
void ddr_trace_read_ahead_fill(bool ok) { (void)ok; }
void ddr_trace_stream(enum DdrStreamStat stat, u64 value) { (void)stat; (void)value; }
void ddr_trace_stream_request(u32 sector, u32 blocks, u8 flags, u64 wait_us)
{ (void)sector; (void)blocks; (void)flags; (void)wait_us; }
void ddr_trace_descriptor_mapping(bool unmap, u32 handle, Result result) { (void)unmap; (void)handle; (void)result; }
volatile Handle *sdmmc_das_handle;

static t210_sdmmc_t regs = {.hcver = 3, .capareg = SDHCI_CAN_ADMA2,
    .hostctl2 = SDHCI_HOST_VERSION_4_EN | SDHCI_ADDRESSING_64BIT_EN};
static sdmmc_t host = {.regs = &regs, .id = SDMMC_1, .divisor = 199680};
static sdmmc_storage_t card = {.sdmmc = &host, .has_sector_access = true, .sec_cnt = Sectors,
    .ddr = {.ready = true}};
static u8 out[512 * 1024], expect[512 * 1024];

static unsigned served_while_pending;

/* One FS SD read: the lock defers the wait, so a background read may
   still be running when the stream code is entered. */
static void fs_read(u32 sector, u32 count)
{
    bool was_pending = pending;
    unsigned finished_before = finished;
    assert(sdmmc_stream_read(&card, 1, sector, count, out));
    if (was_pending && finished == finished_before)
        ++served_while_pending;
    fill(expect, sector, count);
    assert(!memcmp(out, expect, count * 512));
}

int main(void)
{
    /* The extension register buffer DMAs to its own bytes, 0x800 into the
       descriptor page, never over the descriptors. */
    static volatile Handle das = 0x1234;
    sdmmc_das_handle = &das;
    u8 *ext = sdmmc_ext_reg_buffer();
    assert(ext == descriptor_table.page + ExtRegOffset);
    assert(sdmmc_private_dma(ext, 512) == device_address(ext));
    assert(sdmmc_private_dma(ext + 8, 8) == device_address(ext + 8));
    assert(!sdmmc_private_dma(ext, 513) && !sdmmc_private_dma(descriptor_table.page, 512));
    sdmmc_das_handle = NULL;

    /* Sequential 512 KiB reads: after run-in, every call is served from
       the stream and one read is always in flight on return. */
    for (u32 s = 0; s < 48 * 1024; s += 1024)
        fs_read(s, 1024);
    /* 48 requests: the first two go direct, the other 46 come from 1 MiB
       background reads, which stay up to 2 MiB ahead of the reader. */
    assert(plain_reads == 2 && pending && served_while_pending >= 20);

    /* Small FAT-style reads elsewhere do not break a running stream. */
    stream_reset();
    for (u32 s = 10000; s < 10000 + 4096; s += 1024) fs_read(s, 1024);
    unsigned plain_before = plain_reads;
    for (u32 s = 10000 + 4096; s < 10000 + 16384; s += 1024) {
        fs_read(100 + s % 64, 8);
        fs_read(s, 1024);
    }
    /* Only the small side reads went direct. */
    assert(plain_reads - plain_before == 12);

    /* 32-80 KiB metadata reads elsewhere neither break the stream nor
       waste buffered data. */
    stream_reset();
    for (u32 s = 20000; s < 20000 + 4096; s += 1024) fs_read(s, 1024);
    plain_before = plain_reads;
    u32 meta = 1000;
    for (u32 s = 20000 + 4096; s < 20000 + 16384; s += 1024) {
        fs_read(meta, 64);
        fs_read(meta + 64, 96);
        meta += 1000;
        fs_read(s, 1024);
    }
    assert(plain_reads - plain_before == 24);

    /* 16 KiB sequential reads go direct for the first MiB, then stream:
       of 256 reads over 4 MiB, only the run-in reads reach the card. */
    stream_reset();
    plain_before = plain_reads;
    for (u32 k = 0; k < 256; ++k)
        fs_read(1000 + k * 32, 32);
    assert(plain_reads - plain_before <= 66);

    /* Short runs of small metadata reads never start a fill. */
    stream_reset();
    unsigned issued_before = issued;
    for (u32 k = 0; k < 8; ++k)
        for (u32 j = 0; j < 8; ++j)
            fs_read(10000 + k * 600 + j * 32, 32);
    assert(issued == issued_before);

    /* Horizon's soak pattern per MiB: 511 KiB, a 16 KiB reread of the
       cluster tail, then 512 KiB. After run-in nothing goes direct and a
       fill is in flight behind every read. */
    stream_reset();
    plain_before = plain_reads;
    unsigned in_flight = 0;
    for (u32 k = 0; k < 12; ++k) {
        u32 s = 30000 + k * 2048;
        fs_read(s, 1022);
        fs_read(s + 992, 32);
        fs_read(s + 1024, 1024);
        if (k >= 2) {
            in_flight += pending;
        }
    }
    assert(plain_reads - plain_before <= 4 && in_flight == 10);

    /* A random read waits for the background read and goes direct. */
    unsigned before = plain_reads;
    fs_read(123, 8);   /* not buffered: waits, then reads directly */
    assert(plain_reads == before + 1 && !pending);

    /* Restart a stream; a write into buffered data invalidates it. */
    stream_reset();
    for (u32 s = 0; s < 8192; s += 1024) fs_read(s, 1024);
    sdmmc_read_ahead_quiesce();
    written_lo = 8192; written_hi = 8192 + 4096; ++generation;
    sdmmc_read_ahead_invalidate(8192, 4096);
    fs_read(8192, 1024);  /* must see the new data */
    fs_read(9216, 1024);

    /* A write far from every reader does not pause fills. */
    stream_reset();
    time_us += StreamWriteQuietUs;
    for (u32 s = 70000; s < 70000 + 4096; s += 1024) fs_read(s, 1024);
    sdmmc_read_ahead_invalidate(Sectors - 4096, 8);
    unsigned issued_far = issued;
    for (u32 s = 70000 + 4096; s < 70000 + 8192; s += 1024) fs_read(s, 1024);
    assert(issued > issued_far);

    /* A write near a reader pauses fills while writes are recent; reads
       go to the card. */
    stream_reset();
    time_us += StreamWriteQuietUs;
    for (u32 s = 80000; s < 80000 + 4096; s += 1024) fs_read(s, 1024);
    sdmmc_read_ahead_quiesce();
    sdmmc_read_ahead_invalidate(80000 + 8192, 8);
    unsigned issued_writing = issued;
    before = plain_reads;
    for (u32 s = 90000; s < 90000 + 8192; s += 1024) fs_read(s, 1024);
    assert(issued == issued_writing && plain_reads == before + 8 && !pending);
    time_us += StreamWriteQuietUs;
    for (u32 s = 100000; s < 100000 + 8192; s += 1024) fs_read(s, 1024);
    assert(issued > issued_writing);

    /* Unaligned sequential sizes straddle both halves. */
    stream_reset();
    for (u32 s = 20000; s < 20000 + 40 * 300; s += 300) fs_read(s, 300);

    /* A failed background read is discarded, pauses the stream and the
       caller still gets correct data from the plain path. */
    stream_reset();
    const u32 half = StreamHalfBlocks;
    for (u32 s = 30000; s < 30000 + 2 * half; s += 1024) fs_read(s, 1024);
    assert(pending);
    finish_fails = true;
    before = plain_reads;
    sdmmc_read_ahead_quiesce();            /* the failed half is never served */
    finish_fails = false;
    unsigned issued_paused = issued;
    for (u32 s = 30000 + 2 * half; s < 30000 + 5 * half; s += 1024)
        fs_read(s, 1024);
    assert(plain_reads >= before + 2 && issued == issued_paused);   /* paused */
    time_us += StreamPauseUs;
    fs_read(30000 + 5 * half, 1024);
    fs_read(30000 + 5 * half + 1024, 1024);
    assert(issued > issued_paused);

    /* Issue failure leaves no read pending. */
    sdmmc_read_ahead_quiesce();
    stream_reset();
    issue_fails = true;
    time_us += StreamPauseUs;
    for (u32 s = 40000; s < 44096; s += 1024) fs_read(s, 1024);
    assert(!pending);
    issue_fails = false;

    /* Near the end of the card no read past sec_cnt is issued. */
    stream_reset();
    time_us += StreamPauseUs;
    for (u32 s = Sectors - 4096; s < Sectors; s += 1024) fs_read(s, 1024);
    sdmmc_read_ahead_quiesce();
    assert(!pending);

    /* Reset retires an in-flight read. */
    for (u32 s = 0; s < 4096; s += 1024) fs_read(s, 1024);
    sdmmc_reset_private_dma();
    assert(!pending && !stream.half[0].blocks && !stream.half[1].blocks);

    puts("DDR200 stream overlaps sequential reads, keeps data exact, invalidates writes, waits for writes to go quiet and pauses after failures");
    return 0;
}
