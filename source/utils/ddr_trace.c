/* SPDX-License-Identifier: GPL-2.0-only */
#include <stdatomic.h>
#include <string.h>
#include "ddr_trace.h"
#include "ddr_watchdog.h"
#include "util.h"
#include "../emmc/mmc.h"
#include "../soc/clock.h"
#include "../soc/gpio.h"
#include "../soc/pinmux.h"
#include "../soc/t210.h"

enum {
    HistoryCount = 48,
    StreamCount = 17,   /* two reads per slot */
    WriteTimingCount = 5,
    DmaCount = DdrDmaSamples,
    RuntimeCount = HistoryCount - DmaCount - StreamCount - WriteTimingCount
};
_Static_assert(RuntimeCount == 3, "decoder layout");
typedef struct {
    _Atomic u64 timing;
    _Atomic u64 settings;
} sweep_event_t;

static sweep_event_t history[HistoryCount];
/* The last 44 SD reads the hook saw. */
static _Atomic u32 stream_requests;
void ddr_trace_stream_request(u32 sector, u32 blocks, u8 flags, u64 wait_us)
{
    /* Keep the ring for data reads; small side reads would flush it. */
    if (flags & DdrStreamSide)
        return;
    unsigned index = stream_requests++ % (StreamCount * 2);
    sweep_event_t *entry = &history[RuntimeCount + index / 2];
    u64 value = ((u64)sector << 32) | ((u64)MIN(blocks, 0xffffu) << 16) | ((u64)flags << 8) |
        MIN(wait_us / 100, 255u);
    if (index & 1)
        entry->settings = value;
    else
        entry->timing = value;
}

void ddr_trace_stream(enum DdrStreamStat stat, u64 value)
{
    sweep_event_t *slot = &history[HistoryCount - DmaCount + DdrDmaStream + stat / 2];
    if (stat & 1)
        slot->settings += value;
    else
        slot->timing += value;
}

static u64 trace_started;
static _Atomic u32 runtime_events;
static _Atomic u32 reasserts, io_errors, ready_khz;
static _Atomic u32 boot_power_recoveries, waiting_native;
static _Atomic u32 verify_attempts, verify_passed, verify_pair;
static _Atomic u32 recovery_attempts, recovery_passed;
static _Atomic u32 hygiene_attempts, hygiene_passed, hygiene_last;
static _Atomic u32 function_status;
static _Atomic u64 checkpoint, functions, ladder, bytes_since_reassert;
static _Atomic u64 first_failure[2], last_failure[2];
static _Atomic u64 sd_stats[2][2], fs_stats[2][2];
static _Atomic u64 large_read_blocks, large_read_us, large_read_dma_us, large_read_copied;
static _Atomic u32 large_read_commands, large_read_restarts, largest_read, write_errors;
static _Atomic u32 largest_fs_read, read_ahead_blocks, map_attempts, map_result;
static _Atomic u32 read_ahead_fills[2];
static _Atomic u64 bus_registers, clock_registers;
static _Atomic u64 native_before, native_after;
static _Atomic u32 sampled_rate;

void ddr_trace_stage(enum DdrStage stage, u32 detail)
{
    atomic_store_explicit(&checkpoint, ((u64)stage << 32) | detail, memory_order_relaxed);
    if (stage == DdrReady)
        ready_khz = detail;
}

void ddr_trace_host(enum DdrSnapshot slot, const sdmmc_t *host)
{
    if (slot != DdrBeforeOpen && slot != DdrAfterOpen && slot != DdrReassert)
        return;
    u32 power = gpio_get_pin_state(GPIO_PORT_E, GPIO_PIN_4);
    u32 mux = PINMUX_AUX(PINMUX_AUX_DMIC3_CLK);
    bool live = host->regs && clock_sdmmc_is_not_reset_and_enabled(SDMMC_1);
    u64 state = ((u64)mux << 32) | ((u64)power << 16) | (live ? host->regs->hostctl2 : 0);
    if (slot == DdrAfterOpen)
        native_after = state;
    else
        native_before = state;
}

static void record_event(u8 kind, u32 khz, ddr_eye_t eye, unsigned tap, u8 drive, u64 time)
{
    if (!trace_started)
        trace_started = time;
    unsigned index = runtime_events % RuntimeCount;
    u64 elapsed = MIN(time - trace_started, 0xffffffffull);
    u64 bytes = MIN(bytes_since_reassert, 0xffffffffull);
    history[index].timing = elapsed | (bytes << 32);
    history[index].settings = (khz / 10) | ((u64)MIN(reasserts, 255u) << 16) |
        ((u64)kind << 24) | ((u64)eye.left << 32) | ((u64)eye.right << 40) |
        ((u64)(tap < DdrTapCount ? tap : 255) << 48) | ((u64)drive << 56);
    ++runtime_events;
}

void ddr_trace_policy_sweep(const sdmmc_t *host, ddr_eye_t eye, unsigned tap, u8 kind, u8 drive, u64 started)
{
    record_event(kind, host->divisor, eye, tap, drive, started);
    bus_registers = ((u64)host->divisor << 32) | ((u32)host->regs->hostctl2 << 16) | host->regs->clkcon;
    clock_registers = ((u64)CLOCK(CLK_RST_CONTROLLER_CLK_SOURCE_SDMMC1) << 32) | host->regs->venclkctl;
}

void ddr_trace_tuning(sdmmc_t *host, const u32 raw[4], const u32 complete[4],
                      u32 count, u32 tap, u32 width, u32 selected)
{
    (void)raw;
    (void)complete;
    (void)count;
    unsigned start = width ? tap - (width - 1) / 2 : DdrTapCount;
    ddr_eye_t eye = {start, width ? start + width - 1 : 0};
    ddr_trace_policy_sweep(host, eye, selected, DdrSweepInitial, 0, get_tmr_us());
}

void ddr_trace_ladder(enum DdrRate rate, bool ready, bool unstable, unsigned upgrades)
{
    ladder = (u64)rate | ((u64)ready << 8) | ((u64)unstable << 9) | ((u64)upgrades << 16);
    record_event(DdrSweepLadder, 0, (ddr_eye_t){rate, ready}, 255,
                 (u8)(unstable ? 0x80 | upgrades : upgrades), get_tmr_us());
}

void ddr_trace_verify(unsigned tap, unsigned second, bool passed)
{
    verify_pair = (tap << 8) | second;
    ++verify_attempts;
    if (passed)
        ++verify_passed;
}

void ddr_trace_hygiene(bool stopped, bool ready, bool reset)
{
    hygiene_last = stopped | ((u32)ready << 1) | ((u32)reset << 2);
    ++hygiene_attempts;
    if (reset)
        ++hygiene_passed;
}

void ddr_trace_functions(u16 drive, u16 power, u8 selected_drive, u8 selected_power)
{
    functions = ((u64)drive << 32) | power | ((u32)selected_drive << 16) | ((u32)selected_power << 24);
}

void ddr_trace_card(const u8 *status, bool selected)
{
    if (selected)
        function_status = ((u32)status[16] << 8) | status[15];
}


static _Atomic u32 cache_flushes, cache_flush_failures, cache_lost;
static _Atomic u64 cache_status, cache_flush_us, cache_flush_max_us;

void ddr_trace_cache_status(enum DdrCacheStatus status, u32 scr, u32 detail)
{
    cache_status = (u64)status | (u64)(scr & 0xfff) << 8 | (u64)detail << 20;
}

void ddr_trace_cache(enum DdrCacheEvent event, u64 detail)
{
    switch (event) {
    case DdrCacheFlushed:
        ++cache_flushes;
        cache_flush_us += detail;
        if (detail > cache_flush_max_us)
            cache_flush_max_us = detail;
        break;
    case DdrCacheFlushFailed:
        ++cache_flush_failures;
        break;
    case DdrCacheLost:
        ++cache_lost;
        break;
    }
}

void ddr_trace_sdma_restart(bool handoff)
{
    ++history[HistoryCount - DmaCount + DdrDmaStats].timing;
    if (handoff)
        ++history[HistoryCount - DmaCount + DdrDmaHandoff].settings;
}

void ddr_trace_handoff_sdma(void)
{
    ++history[HistoryCount - DmaCount + DdrDmaHandoff].timing;
}

void ddr_trace_descriptor_mapping(bool unmap, u32 das, Result result)
{
    sweep_event_t *slot = &history[HistoryCount - DmaCount + DdrDmaMappings];
    u64 sample = ((u64)das << 32) | result;
    if (unmap)
        slot->settings = sample;
    else
        slot->timing = sample;
}

void ddr_trace_clock_drop(enum DdrRate from, enum DdrRate to, enum DdrDropReason reason,
    u8 probes, ddr_eye_t eye)
{
    u64 now = get_tmr_us();
    sweep_event_t *slot = &history[HistoryCount - DmaCount + DdrDmaLastDrop];
    slot->timing = now;
    slot->settings = from | ((u64)to << 8) | ((u64)reason << 16) | ((u64)probes << 24) |
        ((u64)eye.left << 32) | ((u64)eye.right << 40);
    record_event(DdrSweepClockDrop, 0, eye, probes, (from << 6) | (to << 4) | reason, now);
}

void ddr_trace_io_error(const sdmmc_t *host, u32 cmd, u32 blocks)
{
    u32 tap = (host->regs->venclkctl >> 16) & 0xff;
    const sdmmc_dma_progress_t *dma = &host->dma_progress;
    unsigned progress = host->dma_resumes;
    if (dma->mode == SdmmcDmaAdma2 && dma->sampled && dma->remaining <= dma->blocks) {
        unsigned completed_bytes = (dma->blocks - dma->remaining) * dma->block_bytes;
        progress = dma->remaining ? completed_bytes / SdmmcAdmaChunk : dma->descriptors;
    }
    unsigned slot_id = HistoryCount - DmaCount + DdrDmaFailures + io_errors % DdrDmaFailureCount;
    history[slot_id].timing = host->command_irq | ((u64)(dma->blocks ? dma->blocks : MIN(blocks, 0xffffu)) << 32) |
        ((u64)dma->remaining << 48);
    history[slot_id].settings = dma->address_low | ((u64)MIN(progress, 0x1ffu) << 19) |
        ((u64)tap << 28) | ((u64)dma->mode << 36) | ((u64)dma->adma_error << 38) |
        ((u64)cmd << 46) | ((u64)dma->sampled << 54) | ((u64)dma->descriptors << 55);
    if (cmd == MMC_WRITE_MULTIPLE_BLOCK)
        ++write_errors;
    last_failure[0] = ((u64)host->divisor << 32) | host->command_irq;
    last_failure[1] = ((u64)host->command_auto_stop_error << 48) |
        ((u64)tap << 40) | ((u64)host->command_failure << 32) | (cmd << 16) | MIN(blocks, 0xffffu);
    if (++io_errors == 1) {
        first_failure[0] = last_failure[0];
        first_failure[1] = last_failure[1];
    }
}

void ddr_trace_read_recovery(const sdmmc_t *host, bool succeeded)
{
    (void)host;
    if (succeeded)
        ++recovery_passed;
    else
        ++recovery_attempts;
}

void ddr_trace_sd_perf(const sdmmc_t *host, bool write, bool succeeded, bool copied,
                       u32 blocks, u64 elapsed, u64 dma)
{
    (void)copied;
    (void)dma;
    u64 previous_time = atomic_fetch_add_explicit(&sd_stats[write][1], elapsed, memory_order_relaxed);
    if (!succeeded)
        return;
    u64 total = atomic_fetch_add_explicit(&sd_stats[write][0], blocks, memory_order_relaxed);
    if (host->dma_progress.mode == SdmmcDmaAdma2) {
        sweep_event_t *slot = &history[HistoryCount - DmaCount + (write ? DdrDmaWriteTotals : DdrDmaTotals)];
        slot->timing += elapsed;
        slot->settings += blocks;
    }
    if (!write && host->divisor == 199680 && (host->regs->hostctl2 & 7) == UHS_DDR50_BUS_SPEED &&
        blocks >= DdrVerifyBlocks) {
        large_read_blocks += blocks;
        large_read_us += elapsed;
        large_read_dma_us += dma;
        ++large_read_commands;
        large_read_restarts += host->dma_resumes;
        if (blocks > largest_read)
            largest_read = blocks;
        if (copied)
            large_read_copied += blocks;
    }
    atomic_fetch_add_explicit(&bytes_since_reassert, (u64)blocks * 512, memory_order_relaxed);
    if (!previous_time || (total >> 12) != ((total + blocks) >> 12) || sampled_rate != host->divisor) {
        sampled_rate = host->divisor;
        bus_registers = ((u64)host->divisor << 32) | ((u32)host->regs->hostctl2 << 16) | host->regs->clkcon;
        clock_registers = ((u64)CLOCK(CLK_RST_CONTROLLER_CLK_SOURCE_SDMMC1) << 32) | host->regs->venclkctl;
        sweep_event_t *slot = &history[HistoryCount - DmaCount + DdrDmaHost];
        slot->timing = host->regs->capareg;
        slot->settings = (1ull << 32) | ((u32)host->regs->hostctl2 << 16) | host->regs->hcver;
    }
}

static _Atomic u32 write_calls, write_sequential, write_small, write_medium, largest_write;
static _Atomic u32 write_next, write_gaps;
static _Atomic u64 write_last_end, write_gap_us;

/* Sizes: small is 32 KiB or less, medium up to 128 KiB. A gap is the time
   from one write's return to the next write's start, counted when under
   20 ms, i.e. while FS is busy writing. */
void ddr_trace_fs_write(u32 sector, u32 blocks, u64 started, u64 finished)
{
    ++write_calls;
    if (sector == write_next)
        ++write_sequential;
    write_next = sector + blocks;
    if (blocks <= 64)
        ++write_small;
    else if (blocks <= 256)
        ++write_medium;
    if (blocks > largest_write)
        largest_write = blocks;
    u64 last = write_last_end;
    if (last && started > last && started - last < 20000) {
        ++write_gaps;
        write_gap_us += started - last;
    }
    write_last_end = finished;
}

/* Small writes: sums and two histograms of 8 buckets, <0.5, <1, <2, <4,
   <8, <16, <32 and >=32 ms. Only FS threads holding the SD lock write
   these, so plain updates are enough. */
static struct {
    u32 calls, cmds;
    u64 hook_us, lock_us, calibration_us, data_us, cmd_us;
    u16 hook_hist[8], data_hist[8];
} small;

static unsigned bucket(u64 us)
{
    unsigned b = 0;
    for (u64 edge = 500; b < 7 && us >= edge; edge *= 2)
        ++b;
    return b;
}

static void count(u16 *hist, u64 us)
{
    u16 *cell = &hist[bucket(us)];
    if (*cell != 0xffff)
        ++*cell;
}

void ddr_trace_small_write(u64 lock_us, u64 total_us)
{
    ++small.calls;
    small.lock_us += lock_us;
    small.hook_us += total_us;
    count(small.hook_hist, total_us);
}

void ddr_trace_small_write_cmd(u64 calibration_us, u64 data_us, u64 total_us)
{
    ++small.cmds;
    small.calibration_us += calibration_us;
    small.data_us += data_us;
    small.cmd_us += total_us;
    count(small.data_hist, data_us);
}

void ddr_trace_fs_perf(bool write, u32 blocks, u64 elapsed)
{
    atomic_fetch_add_explicit(&fs_stats[write][0], blocks, memory_order_relaxed);
    atomic_fetch_add_explicit(&fs_stats[write][1], elapsed, memory_order_relaxed);
    u32 previous = atomic_load_explicit(&largest_fs_read, memory_order_relaxed);
    while (!write && blocks > previous &&
        !atomic_compare_exchange_weak_explicit(&largest_fs_read, &previous, blocks,
            memory_order_relaxed, memory_order_relaxed)) {
    }
}


void ddr_trace_read_ahead_map(Result result)
{
    map_result = result;
    ++map_attempts;
}

void ddr_trace_read_ahead(u32 blocks)
{
    atomic_fetch_add_explicit(&read_ahead_blocks, blocks, memory_order_relaxed);
}

void ddr_trace_read_ahead_fill(bool succeeded)
{
    ++read_ahead_fills[succeeded];
}

void ddr_trace_reassert(void)
{
    ++reasserts;
    bytes_since_reassert = 0;
}

void ddr_trace_boot_power(void) { ddr_trace_stage(DdrBootPower, ++boot_power_recoveries); }
void ddr_trace_wait_native(void) { ++waiting_native; }

void ddr_trace_power(enum DdrPowerEvent event, bool ok)
{
    _Static_assert(DdrPowerWaiting < 8, "power count layout");
    sweep_event_t *slot = &history[HistoryCount - DmaCount + DdrDmaPower];
    unsigned shift = event * 8;
    u64 count = slot->timing;
    if (((count >> shift) & 0xff) != 0xff)
        slot->timing = count + (1ull << shift);
    count = slot->settings;
    if (ok && ((count >> shift) & 0xff) != 0xff)
        slot->settings = count + (1ull << shift);
    record_event(DdrSweepPower, ready_khz, (ddr_eye_t){event, ok}, 255, 0, get_tmr_us());
}

void ddr_trace_report(atmosphere_fatal_error_ctx *ctx)
{
    ctx->report_identifier = get_tmr_us();
    ctx->gprs[0] = 0x4444523230300023ull;
    ctx->gprs[1] = checkpoint;
    ctx->gprs[2] = ((u64)large_read_commands << 32) | large_read_restarts;
    ctx->gprs[3] = ((u64)MIN(stream_requests, 0xffffu) << 48) | ((u64)reasserts << 32) | runtime_events;
    ctx->gprs[4] = ((u64)MIN(read_ahead_fills[0], 0xffffu) << 48) |
                   ((u64)MIN(read_ahead_fills[1], 0xffffu) << 32);
    ctx->gprs[5] = functions;
    ctx->gprs[6] = ((u64)io_errors << 32) | ready_khz;
    ctx->gprs[7] = last_failure[1];
    ctx->gprs[8] = last_failure[0];
    ctx->gprs[9] = first_failure[1];
    ctx->gprs[10] = first_failure[0];
    ctx->gprs[11] = ((u64)hygiene_attempts << 32) | ((u64)MIN(hygiene_passed, 0xffffffu) << 8) | hygiene_last;
    ctx->gprs[12] = ((u64)verify_attempts << 32) | ((u64)MIN(verify_passed, 0xffffu) << 16) | verify_pair;
    ctx->gprs[13] = ((u64)waiting_native << 32) | boot_power_recoveries;
    for (unsigned i = 0; i < 2; ++i) {
        ctx->gprs[14 + i * 2] = sd_stats[i][0];
        ctx->gprs[15 + i * 2] = sd_stats[i][1];
        ctx->gprs[18 + i * 2] = fs_stats[i][0];
        ctx->gprs[19 + i * 2] = fs_stats[i][1];
    }
    ctx->gprs[22] = (MIN(large_read_us, 0xffffffffull) << 32) | MIN(large_read_blocks, 0xffffffffull);
    ctx->gprs[23] = (MIN(large_read_dma_us, 0xffffffffull) << 32) | MIN(large_read_copied, 0xffffffffull);
    ddr_watchdog_report(&ctx->gprs[24]);
    ctx->gprs[28] = bus_registers;
    ctx->gprs[29] = clock_registers;
    ctx->gprs[30] = ladder | ((u64)function_status << 32) | ((u64)MIN(write_errors, 0xffffu) << 48);
    ctx->gprs[31] = ((u64)largest_fs_read << 32) | largest_read;
    ctx->pstate = map_attempts;
    ctx->far = ((u64)map_result << 32) | read_ahead_blocks;
    ctx->afsr0 = native_before >> 16;
    ctx->afsr1 = native_after >> 16;
    ctx->esr = (MIN(recovery_attempts, 0xffffu) << 16) | MIN(recovery_passed, 0xffffu);

    u64 data[HistoryCount][2];
    for (unsigned i = 0; i < HistoryCount; ++i) {
        data[i][0] = history[i].timing;
        data[i][1] = history[i].settings;
    }
    data[HistoryCount - DmaCount + DdrDmaStats][1] = io_errors;
    u64 *timing = data[RuntimeCount + StreamCount];
    timing[0] = (u64)small.calls | (u64)small.cmds << 32;
    timing[1] = small.hook_us;
    timing[2] = small.lock_us;
    timing[3] = small.calibration_us;
    timing[4] = small.data_us;
    timing[5] = small.cmd_us;
    memcpy(&timing[6], small.hook_hist, sizeof(small.hook_hist));
    memcpy(&timing[8], small.data_hist, sizeof(small.data_hist));
    /* Cache status: code 0-7, SCR 8-19, extension count 20-27, support
       byte 28-35, first SFC 36-51. */
    data[HistoryCount - DmaCount + DdrDmaWritePattern][0] = (u64)write_calls |
        (u64)write_sequential << 32;
    data[HistoryCount - DmaCount + DdrDmaWritePattern][1] = (u64)MIN(write_small, 0xfffffu) |
        (u64)MIN(write_medium, 0xfffffu) << 20 | (u64)MIN(largest_write, 0xffffffu) << 40;
    ctx->pc = write_gap_us;
    ctx->module_base = write_gaps;
    data[HistoryCount - DmaCount + DdrDmaCache][0] = cache_flushes;
    data[HistoryCount - DmaCount + DdrDmaCache][1] = cache_flush_us;
    data[HistoryCount - DmaCount + DdrDmaCacheStatus][0] = cache_status;
    data[HistoryCount - DmaCount + DdrDmaCacheStatus][1] = (u64)cache_flush_failures |
        (u64)cache_lost << 16 | MIN(cache_flush_max_us, 0xffffffffull) << 32;
    _Static_assert(sizeof(data) == sizeof(ctx->stack_trace) + sizeof(ctx->stack_dump) + sizeof(ctx->tls),
        "sweep trace capacity");
    memcpy(ctx->stack_trace, data, sizeof(ctx->stack_trace));
    memcpy(ctx->stack_dump, data + 16, sizeof(ctx->stack_dump));
    memcpy(ctx->tls, data + 32, sizeof(ctx->tls));
}
