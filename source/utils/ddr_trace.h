/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once
#include "fatal.h"
#include "../emmc/sdmmc_driver.h"

enum DdrSnapshot { DdrBeforeOpen = 2, DdrAfterOpen, DdrReassert };
enum DdrStage { DdrBoot, DdrInit, DdrReady, DdrNativeOpen, DdrCheckState,
    DdrReadFunctions, DdrCheckFunction, DdrSetFunction, DdrSetClock, DdrSweep,
    DdrCheckStatus, DdrRead, DdrWrite, DdrSetSdr12, DdrDma, DdrNativePower,
    DdrBootPower, DdrCheckCardIdentity, DdrCheckDmaBuffers, DdrResetLink, DdrWaitForNative, DdrNativeClose };
enum DdrCommandFailure { DdrCommandClock = 1, DdrCommandInhibit, DdrCommandDmaSetup,
    DdrCommandResponse, DdrCommandTransfer, DdrCommandBusy };

void ddr_trace_stage(enum DdrStage stage, u32 detail);
void ddr_trace_host(enum DdrSnapshot slot, const sdmmc_t *host);
void ddr_trace_tuning(sdmmc_t *host, const u32 raw[4], const u32 complete[4],
                      u32 count, u32 tap, u32 width, u32 selected_tap);
void ddr_trace_card(const u8 *status, bool selected);
enum DdrCacheEvent { DdrCacheFlushed, DdrCacheFlushFailed, DdrCacheLost };
void ddr_trace_cache(enum DdrCacheEvent event, u64 detail);
/* Why the write cache is or isn't on. The decoder relies on these values. */
enum DdrCacheStatus { DdrCacheNoWatchdog = 1, DdrCacheNoBuffer, DdrCacheNoCmd48,
    DdrCacheInfoFailed, DdrCacheBadInfo, DdrCacheNoExtension, DdrCachePerfFailed,
    DdrCacheUnsupported, DdrCacheEnabled, DdrCacheEnableFailed, DdrCacheEnableUnconfirmed,
    DdrCacheEnableIgnored };
/* scr: sda_vsn | sda_spec3 << 4 | sda_spec4 << 5 | cmds << 8.
   detail: extension count | performance support byte << 8 | first SFC << 16. */
void ddr_trace_cache_status(enum DdrCacheStatus status, u32 scr, u32 detail);
void ddr_trace_io_error(const sdmmc_t *host, u32 command, u32 blocks);
void ddr_trace_read_recovery(const sdmmc_t *host, bool succeeded);
void ddr_trace_sd_perf(const sdmmc_t *host, bool write, bool succeeded, bool copied,
                       u32 blocks, u64 elapsed_us, u64 dma_us);
void ddr_trace_fs_perf(bool write, u32 blocks, u64 elapsed_us);
/* One SD filesystem write as FS issued it, for the write pattern. */
void ddr_trace_fs_write(u32 sector, u32 blocks, u64 started_us, u64 finished_us);
/* Small SD writes (4 KiB or less), timed by phase. The hook call from FS,
   with the time spent taking the locks; and each write command, with the
   pad calibration before it and the data phase up to transfer complete. */
enum { DdrSmallWriteBlocks = 8 };
void ddr_trace_small_write(u64 lock_us, u64 total_us);
void ddr_trace_small_write_cmd(u64 calibration_us, u64 data_us, u64 total_us);
void ddr_trace_read_ahead_map(Result result);
void ddr_trace_read_ahead(u32 blocks);
void ddr_trace_read_ahead_fill(bool succeeded);
void ddr_trace_reassert(void);
void ddr_trace_boot_power(void);
void ddr_trace_report(atmosphere_fatal_error_ctx *ctx);

#include "../emmc/ddr200_policy.h"

enum DdrDropReason { DdrDropUnknown, DdrDropNoEye, DdrDropMargin, DdrDropScratch,
    DdrDropProbeIo, DdrDropMismatch, DdrDropDeadline, DdrDropClockSetup, DdrDropWriteMargin,
    DdrDropDiagnostic, DdrDropWakeCheck, DdrDropSuspend, DdrDropLinkLost, DdrDropRetryLimit };

/* Report slots at the end of the history. */
enum DdrDmaSample { DdrDmaPower = 0, DdrDmaCache = 1, DdrDmaWriteTotals = 2, DdrDmaMappings = 3,
    DdrDmaCacheStatus = 4, DdrDmaHandoff = 5, DdrDmaTotals = 6, DdrDmaHost = 7, DdrDmaStream = 8,
    DdrDmaWritePattern = 12, DdrDmaStats = 13, DdrDmaLastDrop, DdrDmaFailures, DdrDmaFailureCount = 8,
    DdrDmaSamples = DdrDmaFailures + DdrDmaFailureCount };

void ddr_trace_sdma_restart(bool handoff);
void ddr_trace_handoff_sdma(void);
void ddr_trace_descriptor_mapping(bool unmap, u32 das, Result result);
enum DdrStreamStat { DdrStreamRestarts, DdrStreamWaits, DdrStreamWaitUs, DdrStreamUnusedBlocks,
    DdrStreamNoFreeHalf, DdrStreamMisses, DdrStreamMissBlocks, DdrStreamSideReads, DdrStreamStats };
enum DdrStreamFlag { DdrStreamServed = 1, DdrStreamWaited = 2, DdrStreamMiss = 4, DdrStreamSide = 8,
    DdrStreamRestart = 16, DdrStreamIssued = 32, DdrStreamSkip = 64, DdrStreamFull = 128 };
void ddr_trace_stream(enum DdrStreamStat stat, u64 value);
void ddr_trace_stream_request(u32 sector, u32 blocks, u8 flags, u64 wait_us);
void ddr_trace_clock_drop(enum DdrRate from, enum DdrRate to, enum DdrDropReason reason,
    u8 probes, ddr_eye_t eye);

/* Event kinds in the report; the decoder relies on these values. */
enum DdrSweepKind {
    DdrSweepInitial = 0, DdrSweepHandoff = 1, DdrSweepRecovery = 3, DdrSweepUpgrade = 4,
    DdrSweepLadder = 5, DdrSweepPower = 6, DdrSweepClockDrop = 7,
};
enum DdrPowerEvent {
    DdrPowerClosing, DdrPowerHandback, DdrPowerClosed, DdrPowerOpened, DdrPowerReasserted,
    DdrPowerRetained, DdrPowerReasserting, DdrPowerWaiting,
};

void ddr_trace_policy_sweep(const sdmmc_t *host, ddr_eye_t eye, unsigned tap, u8 kind, u8 drive, u64 started);
void ddr_trace_ladder(enum DdrRate rate, bool ready, bool unstable, unsigned upgrades);
void ddr_trace_verify(unsigned tap, unsigned second, bool passed);
void ddr_trace_hygiene(bool stopped, bool ready, bool reset);
void ddr_trace_functions(u16 drive, u16 power, u8 selected_drive, u8 selected_power);
void ddr_trace_wait_native(void);
void ddr_trace_power(enum DdrPowerEvent event, bool ok);
