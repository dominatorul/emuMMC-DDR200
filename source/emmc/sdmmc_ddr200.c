/* SPDX-License-Identifier: GPL-2.0-only */
#include <string.h>
#include "sdmmc.h"
#include "mmc.h"
#include "sd.h"
#include "../nx/cache.h"
#include "../utils/ddr_trace.h"
#include "../utils/util.h"

enum { DdrVerifyBytes = DdrVerifyBlocks * 512 };
static u8 verify_backup[DdrVerifyBytes];

static u32 tap_readback(const sdmmc_t *host)
{
    return (host->regs->venclkctl >> 16) & 0xff;
}

static void exclude_tap(u32 used[4], unsigned tap)
{
    if (tap < DdrTapCount)
        used[tap / 32] |= 1u << (tap % 32);
}

/* The caller owns both storage mutexes. A probe can temporarily use an FS
   DMA window as long as its complete contents are saved and restored. */
char *sdmmc_borrow_dma(unsigned blocks, void *backup)
{
    if (!_current_accessor || !_current_accessor->parent)
        return NULL;
    int index = sdmmc_calculate_fitting_dma_index(_current_accessor, blocks);
    sdmmc_dma_buffer_t *pool = &_current_accessor->parent->dmaBuffers[index];
    size_t bytes = blocks * 512u;
    if (!pool->device_addr_buffer || !pool->device_addr_buffer_masked ||
        pool->device_addr_buffer_size < bytes)
        return NULL;
    armDCacheFlush(pool->device_addr_buffer, bytes);
    memcpy(backup, pool->device_addr_buffer, bytes);
    return pool->device_addr_buffer;
}

void sdmmc_restore_dma(char *dma, const void *backup, size_t bytes)
{
    memcpy(dma, backup, bytes);
    armDCacheFlush(dma, bytes);
}

static u64 begin_budget(sdmmc_t *host, u64 budget)
{
    u64 old = host->deadline_us;
    host->deadline_us = get_tmr_us() + budget;
    if (old)
        host->deadline_us = MIN(old, host->deadline_us);
    return old;
}

static bool probe_read(sdmmc_storage_t *storage, char *dma, u32 sector, unsigned tap, u64 *hash)
{
    u32 done = 0;
    sdmmc_set_ddr200_tap(storage->sdmmc, tap);
    if (tap_readback(storage->sdmmc) != tap ||
        !sdmmc_storage_transfer(storage, &done, sector, DdrVerifyBlocks, dma, 0) ||
        done != DdrVerifyBlocks)
        return false;
    *hash = ddr_data_checksum((const u8 *)dma, DdrVerifyBytes);
    return true;
}

static int verification_neighbor(ddr_eye_t eye, int tap, int guard, const u32 used[4])
{
    int left = eye.left + guard;
    int right = eye.right - guard;
    if (tap - 1 >= left && tap - 1 <= right && !ddr_tap_passes(used, tap - 1))
        return tap - 1;
    if (tap + 1 >= left && tap + 1 <= right && !ddr_tap_passes(used, tap + 1))
        return tap + 1;
    return ddr_pick_tap_in_range(left, right, used, false);
}

static bool verify_tap(sdmmc_storage_t *storage, ddr_eye_t eye, u32 sector, unsigned tap,
    unsigned guard, u32 used[4])
{
    if (!storage->has_sector_access || storage->sec_cnt < DdrVerifyBlocks)
        return false;
    exclude_tap(used, tap);
    int neighbor = verification_neighbor(eye, tap, guard, used);
    /* A seven-tap eye has only one tap with a three-tap guard. The
       secondary data probe can use the next margin, leaving the primary guarded. */
    if (neighbor < 0)
        neighbor = verification_neighbor(eye, tap, guard - 1, used);
    if (neighbor < 0)
        return false;

    char *dma = sdmmc_borrow_dma(DdrVerifyBlocks, verify_backup);
    if (!dma)
        return false;
    sector = MIN(sector, storage->sec_cnt - DdrVerifyBlocks);
    storage->sdmmc->regs->hostctl2 |= SDHCI_CTRL_TUNED_CLK;
    u64 first, second;
    bool ok = probe_read(storage, dma, sector, tap, &first);
    if (ok) {
        exclude_tap(used, neighbor);
        ok = probe_read(storage, dma, sector, neighbor, &second) && first == second;
    }
    sdmmc_restore_dma(dma, verify_backup, sizeof(verify_backup));
    if (ok) {
        sdmmc_set_ddr200_tap(storage->sdmmc, tap);
        ok = tap_readback(storage->sdmmc) == tap;
    }
    ddr_trace_verify(tap, neighbor, ok);
    return ok;
}

/* Only a guarded tap can be installed. Other passing taps can supply the
   independent checksum or expose why the full-rate eye cannot be used. */
static unsigned verify_full_rate(sdmmc_storage_t *storage, const ddr_history_t *history,
    ddr_eye_t eye, u32 sector, unsigned guard, u32 tried[4])
{
    enum { MaxProbes = 6 };
    ddr_policy_t *policy = &storage->ddr;
    sdmmc_t *host = storage->sdmmc;
    char *dma = sdmmc_borrow_dma(DdrVerifyBlocks, verify_backup);
    if (!dma || !storage->has_sector_access || storage->sec_cnt < DdrVerifyBlocks) {
        policy->tune_failure = DdrDropScratch;
        return SDMMC_INVALID_TAP;
    }

    sector = MIN(sector, storage->sec_cnt - DdrVerifyBlocks);
    host->regs->hostctl2 |= SDHCI_CTRL_TUNED_CLK;
    u64 hashes[MaxProbes];
    u8 taps[MaxProbes];
    bool guarded[MaxProbes];
    unsigned good = 0, applied = SDMMC_INVALID_TAP, partner = SDMMC_INVALID_TAP;
    unsigned relaxed = SDMMC_INVALID_TAP, relaxed_partner = SDMMC_INVALID_TAP;
    bool mismatch = false;
    unsigned first_probe = 255, second_probe = 255;
    policy->tune_failure = DdrDropMargin;
    while (policy->tune_probes < MaxProbes && policy->rate == DdrRateFull) {
        if (host->deadline_us && get_tmr_us() >= host->deadline_us) {
            policy->tune_failure = DdrDropDeadline;
            break;
        }

        int tap = good && guarded[0] ? verification_neighbor(eye, taps[0], guard, tried) :
            ddr_pick_tap(history, tried, guard, true);
        if (tap < 0)
            tap = ddr_pick_tap_in_range(eye.left, eye.right, tried, false);
        if (tap < 0)
            break;

        exclude_tap(tried, tap);
        if (policy->tune_probes == 0)
            first_probe = tap;
        else if (policy->tune_probes == 1)
            second_probe = tap;
        ++policy->tune_probes;
        u64 hash;
        if (!probe_read(storage, dma, sector, tap, &hash)) {
            policy->tune_failure = policy->rate == DdrRateUnknown ? DdrDropLinkLost : DdrDropProbeIo;
            continue;
        }
        bool guarded_tap = tap >= eye.left + (int)guard && tap + (int)guard <= eye.right;
        for (unsigned i = 0; i < good; ++i) {
            if (hash != hashes[i]) {
                mismatch = true;
                continue;
            }
            if (guarded_tap && guarded[i]) {
                applied = taps[i];
                partner = tap;
                policy->narrow_pair = true;
                break;
            }
            if ((guarded_tap || guarded[i]) && relaxed == SDMMC_INVALID_TAP) {
                relaxed = guarded[i] ? taps[i] : tap;
                relaxed_partner = guarded[i] ? tap : taps[i];
            }
        }
        if (applied != SDMMC_INVALID_TAP || (relaxed != SDMMC_INVALID_TAP && policy->tune_probes >= 3))
            break;
        hashes[good] = hash;
        taps[good] = tap;
        guarded[good++] = guarded_tap;
    }
    sdmmc_restore_dma(dma, verify_backup, sizeof(verify_backup));
    if (applied == SDMMC_INVALID_TAP && policy->rate == DdrRateFull && policy->tune_failure != DdrDropDeadline) {
        applied = relaxed;
        partner = relaxed_partner;
    }
    if (applied == SDMMC_INVALID_TAP) {
        if (mismatch && policy->tune_failure != DdrDropDeadline && policy->tune_failure != DdrDropLinkLost)
            policy->tune_failure = DdrDropMismatch;
        if (policy->tune_probes)
            ddr_trace_verify(first_probe, second_probe, false);
        return applied;
    }

    sdmmc_set_ddr200_tap(host, applied);
    bool ok = tap_readback(host) == applied;
    ddr_trace_verify(applied, partner, ok);
    policy->tune_failure = ok ? DdrDropUnknown : DdrDropClockSetup;
    return ok ? applied : SDMMC_INVALID_TAP;
}

static ddr_eye_t scan_eye(sdmmc_storage_t *storage, const ddr_history_t *history,
                          bool local, u32 *raw, u32 *passing, u32 *samples)
{
    sdmmc_t *host = storage->sdmmc;
    unsigned first = 0, end = DdrTapCount;
    ddr_eye_t old = history->count ? history->eyes[0] : (ddr_eye_t){DdrTapCount, 0};
    if (local && ddr_eye_width(old)) {
        int center = (old.left + old.right) / 2;
        first = MAX(0, center - 16);
        end = MIN(DdrTapCount, center + 17);
    }
    *samples = sdmmc_scan_ddr200(host, first, end, raw, passing);
    ddr_eye_t eye = ddr_select_eye(passing, first, first + *samples, DdrRuntimeWidth, old);
    if (first || end < DdrTapCount) {
        if (ddr_eye_width(eye) && eye.left != first && eye.right + 1u < end && *samples == end - first)
            return eye;
        memset(raw, 0, sizeof(u32) * 4);
        memset(passing, 0, sizeof(u32) * 4);
        *samples = sdmmc_scan_ddr200(host, 0, DdrTapCount, raw, passing);
        return ddr_select_eye(passing, 0, *samples, DdrRuntimeWidth, old);
    }
    return eye;
}

static ddr_eye_t scan_after_pad_calibration(sdmmc_storage_t *storage, ddr_eye_t before)
{
    ddr_history_t hint = {.eyes = {before}, .count = 1};
    u32 raw[4] = {0}, passing[4] = {0}, samples;
    ddr_eye_t eye = scan_eye(storage, &hint, true, raw, passing, &samples);
    if (ddr_eye_width(eye) >= SDMMC_SAMPLE_WIN_SIZE_MIN) {
        /* Accept a wider eye only where consecutive scans agree. */
        hint.eyes[0] = eye;
        memset(raw, 0, sizeof(raw));
        memset(passing, 0, sizeof(passing));
        ddr_eye_t confirmed = scan_eye(storage, &hint, true, raw, passing, &samples);
        eye.left = MAX(eye.left, confirmed.left);
        eye.right = MIN(eye.right, confirmed.right);
    }
    ddr_trace_pad_recalibration(before, eye, storage->sdmmc->autocal_fallback);
    return eye;
}

static bool train_link(sdmmc_storage_t *storage, enum DdrRate rate, u8 kind, bool local,
                  u32 sector, int failed_tap, const u32 failed[4])
{
    ddr_policy_t *policy = &storage->ddr;
    sdmmc_t *host = storage->sdmmc;
    bool reduced = rate == DdrRateReduced;
    policy->tune_failure = DdrDropLinkLost;
    policy->tune_probes = 0;
    policy->tune_eye = (ddr_eye_t){DdrTapCount, 0};
    ddr_history_t *history = &policy->history[reduced];
    if (policy->rate == DdrRateUnknown)
        return false;
    bool clock_changed = policy->rate != rate;
    policy->rate = rate;
    if (clock_changed) {
        if (!sdmmc_setup_ddr200_clock(host, reduced)) {
            policy->tune_failure = DdrDropClockSetup;
            policy->rate = DdrRateUnknown;
            return false;
        }
        local = false;
    }
    u32 raw[4] = {0}, passing[4] = {0}, samples;
    u64 started = get_tmr_us();
    ddr_eye_t eye;
    if (kind == DdrSweepInitial) {
        *history = (ddr_history_t){0};
        samples = sdmmc_scan_ddr200(host, 0, DdrTapCount, raw, passing);
        eye = ddr_widest_eye(passing, samples);
    } else {
        eye = scan_eye(storage, history, local, raw, passing, &samples);
    }
    bool recalibrated = false;
    unsigned baseline_width = ddr_eye_width(eye);
    if (rate == DdrRateFull && (kind == DdrSweepTrack || kind == DdrSweepRecovery) &&
        !policy->narrow_recalibrated && !host->handoff_sdma && !host->wake_pending && !host->wake_commands &&
        baseline_width >= 2 * DdrNarrowMargin + 1 && baseline_width < SDMMC_SAMPLE_WIN_SIZE_MIN &&
        sdmmc_recalibrate_ddr200_pads(host)) {
        policy->narrow_recalibrated = recalibrated = true;
        eye = scan_after_pad_calibration(storage, eye);
    }
    ddr_eye_t previous = history->eyes[0];
    bool had_eye = history->count != 0;
    if (ddr_eye_width(eye))
        ddr_remember_eye(history, eye);

    u32 prior_tap = tap_readback(host);
    bool tracking = kind == DdrSweepTrack && !clock_changed;
    bool runtime_full = rate == DdrRateFull && kind != DdrSweepInitial;
    unsigned width = ddr_eye_width(eye);
    policy->tune_eye = eye;
    policy->tune_failure = width ? DdrDropMargin : DdrDropNoEye;
    bool narrow = runtime_full && width >= 2 * DdrNarrowMargin + 1 && width < 2 * DdrTapMargin + 1;
    unsigned guard = narrow ? DdrNarrowMargin : DdrTapMargin;
    unsigned applied = SDMMC_INVALID_TAP;
    bool verified_narrow = policy->ready && policy->narrow && had_eye &&
        previous.left == eye.left && previous.right == eye.right &&
        prior_tap == policy->narrow_verified_tap &&
        started - policy->narrow_verified_at < DdrNarrowVerifyUs;
    bool reuse = tracking && !recalibrated && (!narrow || verified_narrow) && width >= 2 * guard + 1 &&
        prior_tap >= eye.left + guard && prior_tap <= eye.right - guard &&
        (!had_eye || previous.right < eye.right + 3u);
    if (reuse) {
        applied = prior_tap;
    } else if (width >= (kind == DdrSweepInitial ? SDMMC_SAMPLE_WIN_SIZE_MIN : DdrRuntimeWidth)) {
        u32 tried[4] = {0};
        if (failed)
            memcpy(tried, failed, sizeof(tried));
        if (failed_tap >= 0)
            exclude_tap(tried, failed_tap);

        if (runtime_full && !host->handoff_sdma) {
            policy->narrow_pair = false;
            applied = verify_full_rate(storage, history, eye, sector, guard, tried);
        } else
        for (unsigned attempt = 0; attempt < 2; ++attempt) {
            int tap = ddr_pick_tap(history, tried, guard, runtime_full);
            if (tap < 0 || policy->rate == DdrRateUnknown)
                break;
            if (kind == DdrSweepInitial) {
                sdmmc_set_ddr200_tap(host, tap);
                host->regs->hostctl2 |= SDHCI_CTRL_TUNED_CLK;
                if (tap_readback(host) == (unsigned)tap && sdmmc_storage_wait_ready(storage, get_tmr_us() + 100000))
                    applied = tap;
                break;
            }
            if (verify_tap(storage, eye, sector, tap, guard, tried)) {
                applied = tap;
                break;
            }
        }
    }
    if (narrow && applied != SDMMC_INVALID_TAP && !reuse) {
        policy->narrow_verified_tap = applied;
        policy->narrow_verified_at = get_tmr_us();
    }
    ddr_trace_policy_sweep(host, eye, applied, kind, policy->drive, started);
    policy->ready = applied != SDMMC_INVALID_TAP;
    policy->narrow = policy->ready && narrow;
    if (policy->ready)
        ddr_trace_stage(DdrReady, host->divisor);
    return policy->ready;
}

static bool train(sdmmc_storage_t *storage, enum DdrRate rate, u8 kind, bool local,
                  u32 sector, int failed_tap)
{
    return train_link(storage, rate, kind, local, sector, failed_tap, NULL);
}

static void remember_functions(sdmmc_storage_t *storage, const u8 *status)
{
    storage->ddr.drive_support = (u16)status[8] << 8 | status[9];
    storage->ddr.power_support = (u16)status[6] << 8 | status[7];
    storage->ddr.drive = status[15] & 15;
    storage->ddr.power = status[15] >> 4;
    ddr_trace_functions(storage->ddr.drive_support, storage->ddr.power_support,
                        storage->ddr.drive, storage->ddr.power);
}

static bool check_ddr_switch(sdmmc_storage_t *storage, u8 status[64], u32 arg)
{
    return sdmmc_sd_switch(storage, status, arg) && status[16] == 0xe0 &&
        ((unsigned)status[0] << 8 | status[1]) <= 800;
}

static bool enter_ddr(sdmmc_storage_t *storage, u8 status[64])
{
    /* Check and set function 14 in command-system group 2. Access group 1
       stays at SDR12. The status block uses the preceding signaling. */
    const u32 no_drive_change = 0x00ffffef;
    u32 arg = no_drive_change;
    if (arg == no_drive_change && !check_ddr_switch(storage, status, arg))
        return false;
    if (!sdmmc_sd_switch(storage, status, arg | 0x80000000) || status[16] != 0xe0) {
        storage->ddr.rate = DdrRateUnknown;
        return false;
    }
    ddr_trace_card(status, true);
    remember_functions(storage, status);
    bool clock = sdmmc_setup_ddr200_clock(storage->sdmmc, false);
    storage->ddr.rate = clock ? DdrRateFull : DdrRateUnknown;
    return clock;
}

static bool enter_from_sdr104(sdmmc_storage_t *storage, u8 status[64])
{
    if (!sdmmc_setup_clock(storage->sdmmc, SDHCI_TIMING_UHS_SDR12) ||
        !sdmmc_sd_switch(storage, status, 0x80fffff0) || status[16] != 0) {
        storage->ddr.rate = DdrRateUnknown;
        return false;
    }
    return enter_ddr(storage, status);
}

static bool set_sdr104(sdmmc_storage_t *storage, u8 status[64])
{
    /* Even an eye too narrow for production can carry the CMD6 status
       block. Park the host at its center before changing both modes. */
    if (storage->ddr.rate >= DdrRateReduced) {
        const ddr_history_t *history = &storage->ddr.history[storage->ddr.rate == DdrRateReduced];
        if (history->count) {
            ddr_eye_t eye = history->eyes[0];
            sdmmc_set_ddr200_tap(storage->sdmmc, (eye.left + eye.right) / 2);
            storage->sdmmc->regs->hostctl2 |= SDHCI_CTRL_TUNED_CLK;
        }
    }

    /* Select standard command system and SDR104 in one SET. Only a
       CRC-checked reply confirming both groups lets us commit the mode. */
    if (!sdmmc_sd_switch(storage, status, 0x80ffff03) || status[16] != 3) {
        storage->ddr.rate = DdrRateUnknown;
        return false;
    }
    storage->ddr.rate = DdrRateSdr104;
    return sdmmc_setup_clock(storage->sdmmc, SDHCI_TIMING_UHS_SDR104) &&
        sdmmc_tuning_execute(storage->sdmmc, SDHCI_TIMING_UHS_SDR104, MMC_SEND_TUNING_BLOCK) &&
        sdmmc_storage_wait_ready(storage, get_tmr_us() + 100000);
}

/* There is no SDR104 fallback: retrain 199.68 MHz with a full sweep. If
   the card's mode is unknown, switch it into DDR200 again from SDR12. */
static bool fallback(sdmmc_storage_t *storage, u8 status[64])
{
    ddr_policy_t *policy = &storage->ddr;
    policy->ready = false;
    memset(policy->history, 0, sizeof(policy->history));
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        if (policy->rate != DdrRateFull && !enter_from_sdr104(storage, status))
            continue;
        if (train(storage, DdrRateFull, DdrSweepRecovery, false, 0, -1)) {
            policy->ready = true;
            storage->csd.busspeed = 200;
            policy->blocks = policy->busy_us = 0;
            ddr_trace_stage(DdrReady, storage->sdmmc->divisor);
            ddr_trace_ladder(DdrRateFull, true, policy->unstable, policy->upgrades);
            return true;
        }
        policy->rate = DdrRateUnknown;
    }
    ddr_trace_ladder(policy->rate, false, policy->unstable, policy->upgrades);
    return false;
}

bool sdmmc_ddr200_initial(sdmmc_storage_t *storage, const u8 *functions)
{
    u8 status[64];
    if (!(((u16)functions[10] << 8 | functions[11]) & SD_MODE_UHS_DDR200))
        return false;
    remember_functions(storage, functions);
    /* Boot starts in standard SD signaling. A rejected CHECK leaves it
       there. An ambiguous DDR200 SET invalidates this state in enter_ddr. */
    storage->ddr.rate = DdrRateSdr104;
    if (!enter_ddr(storage, status) ||
        !train(storage, DdrRateFull, DdrSweepInitial, false, 0, -1))
        return fallback(storage, status) && (storage->ddr.capable = true);
    storage->ddr.capable = true;
    storage->csd.busspeed = 200;
    ddr_trace_ladder(DdrRateFull, true, false, 0);
    return true;
}

static bool probe_native_sdr104(sdmmc_storage_t *storage, u8 status[64])
{
    sdmmc_t *host = storage->sdmmc;
    u64 old = begin_budget(host, 120000);
    bool read = sdmmc_sd_switch(storage, status, 0x00ffffff);
    host->deadline_us = old;
    if (read)
        return (status[16] >> 4) == 0;

    /* Native wake can program the SDR104 mode with the tap it sampled
       while the physical link was DDR200. Recheck at a tuned SDR104 tap. */
    old = begin_budget(host, 200000);
    read = sdmmc_setup_clock(host, SDHCI_TIMING_UHS_SDR104) &&
        sdmmc_tuning_execute(host, SDHCI_TIMING_UHS_SDR104, MMC_SEND_TUNING_BLOCK) &&
        sdmmc_sd_switch(storage, status, 0x00ffffff);
    host->deadline_us = old;
    return read && (status[16] >> 4) == 0;
}

static bool train_retained_ddr(sdmmc_storage_t *storage, enum DdrRate rate)
{
    sdmmc_t *host = storage->sdmmc;
    u64 old = begin_budget(host, 500000);
    /* The software rate predates the host reset. Always program the clock. */
    sdmmc_card_clock_powersave(host, SDMMC_POWER_SAVE_DISABLE);
    bool clock = sdmmc_setup_ddr200_clock(host, rate == DdrRateReduced);
    bool ready = clock && sdmmc_storage_wait_ready(storage, get_tmr_us() + 50000);
    storage->ddr.rate = ready ? rate : DdrRateUnknown;
    bool verified = ready && train(storage, rate, DdrSweepHandoff, true, 0, -1);
    host->deadline_us = old;
    ddr_trace_wake(WakeRetained, rate, (clock ? 1 : 0) | (ready ? 2 : 0) | (verified ? 4 : 0));
    return verified;
}

static bool restore_retained_ddr(sdmmc_storage_t *storage, enum DdrRate requested, u8 status[64])
{
    /* Horizon may have restored only the controller. Confirm the retained
       DDR200 link before relying on it to carry the SDR104 switch. */
    bool ok = train_retained_ddr(storage, requested);
    ddr_trace_power(DdrPowerRetained, ok);
    if (!ok)
        storage->ddr.tune_failure = DdrDropWakeCheck;
    return ok || fallback(storage, status);
}

bool sdmmc_ddr200_handoff(sdmmc_storage_t *storage)
{
    ddr_policy_t *policy = &storage->ddr;
    sdmmc_t *host = storage->sdmmc;
    u8 backup[512], status[64];
    char *dma = sdmmc_borrow_dma(1, backup);
    if (!dma)
        return false;
    /* Horizon owns the SD address space during the handoff. Use its
       existing DMA buffers until the card and host agree on the mode. */
    bool previous_sdma = host->handoff_sdma;
    host->handoff_sdma = true;
    policy->narrow_pair = false;
    u64 old = begin_budget(host, 1500000);
    sdmmc_card_clock_powersave(host, SDMMC_POWER_SAVE_DISABLE);
    enum DdrRate requested = policy->resume_rate;
    if (requested == DdrRateUnknown && policy->unstable)
        requested = policy->rate;
    if (requested == DdrRateUnknown)
        requested = DdrRateFull;
    policy->rate = DdrRateSdr104;
    policy->ready = false;
    policy->blocks = policy->busy_us = 0;
    ddr_trace_reassert();

    bool want_ddr = policy->capable && requested >= DdrRateReduced;
    if (want_ddr)
        sdmmc_ddr200_restore_host_cfg(host);
    bool standard = probe_native_sdr104(storage, status);
    bool ok = false;
    if (standard && want_ddr) {
        remember_functions(storage, status);
        sdmmc_sd_set_current_limit(storage, policy->power_support, status);
        if (enter_from_sdr104(storage, status)) {
            /* A fresh CMD6 switch starts a new link. The pre-handoff
               samples can force the tap too far right as the eye contracts. */
            memset(policy->history, 0, sizeof(policy->history));
            ok = train(storage, requested, DdrSweepHandoff, false, 0, -1);
        }
        if (!ok)
            ok = fallback(storage, status);
    } else if (standard) {
        /* Horizon has already completed its native SDR104 init. Reuse the
           standard timing while keeping our serialized emuMMC transport. */
        ok = sdmmc_setup_clock(host, SDHCI_TIMING_UHS_SDR104) &&
             sdmmc_tuning_execute(host, SDHCI_TIMING_UHS_SDR104, MMC_SEND_TUNING_BLOCK) &&
             sdmmc_storage_wait_ready(storage, get_tmr_us() + 100000);
        storage->csd.busspeed = 104;
    } else if (want_ddr) {
        ok = restore_retained_ddr(storage, requested, status);
    }
    if (!ok && standard && !want_ddr && policy->rate == DdrRateSdr104)
        ok = set_sdr104(storage, status);
    sdmmc_restore_dma(dma, backup, sizeof(backup));
    sdmmc_card_clock_powersave(host, SDMMC_POWER_SAVE_ENABLE);
    host->deadline_us = old;
    host->handoff_sdma = previous_sdma;
    policy->ready = ok;
    if (ok) {
        storage->csd.busspeed = policy->rate >= DdrRateReduced ? 200 : 104;
        policy->resume_rate = DdrRateUnknown;
    }
    ddr_trace_ladder(policy->rate, ok, policy->unstable, policy->upgrades);
    return ok;
}

bool sdmmc_ddr200_prepare_suspend(sdmmc_storage_t *storage)
{
    ddr_policy_t *policy = &storage->ddr;
    if (!policy->ready)
        return false;
    policy->resume_rate = policy->rate;
    if (policy->rate == DdrRateSdr104)
        return true;
    if (policy->rate < DdrRateReduced)
        return false;

    u8 backup[512], status[64];
    char *dma = sdmmc_borrow_dma(1, backup);
    if (!dma)
        return false;
    sdmmc_t *host = storage->sdmmc;
    u64 old = begin_budget(host, 350000);
    bool powersave = host->powersave_enabled;
    bool previous_sdma = host->handoff_sdma;
    host->handoff_sdma = true;
    sdmmc_card_clock_powersave(host, SDMMC_POWER_SAVE_DISABLE);
    bool ok = sdmmc_storage_wait_ready(storage, get_tmr_us() + 50000) &&
        set_sdr104(storage, status);
    sdmmc_restore_dma(dma, backup, sizeof(backup));
    sdmmc_card_clock_powersave(host, powersave);
    host->deadline_us = old;
    host->handoff_sdma = previous_sdma;
    policy->ready = ok;
    if (ok) {
        ddr_trace_clock_drop(policy->resume_rate, DdrRateSdr104, DdrDropSuspend, 0, (ddr_eye_t){DdrTapCount, 0});
        storage->csd.busspeed = 104;
        ddr_trace_stage(DdrReady, host->divisor);
    }
    return ok;
}

bool sdmmc_ddr200_profile_ready(const sdmmc_storage_t *storage)
{
    return storage->ddr.ready;
}

static bool recover_io(sdmmc_storage_t *storage, u32 sector, bool degrade, const u32 failed[4])
{
    ddr_policy_t *policy = &storage->ddr;
    sdmmc_t *host = storage->sdmmc;
    enum DdrRate rate = policy->rate;
    if (!policy->ready || rate < DdrRateReduced)
        return false;
    u8 backup[512], status[64];
    char *dma = sdmmc_borrow_dma(1, backup);
    if (!dma)
        return false;

    int failed_tap = tap_readback(host);
    u64 old = begin_budget(host, 1500000);
    sdmmc_card_clock_powersave(host, SDMMC_POWER_SAVE_DISABLE);
    ddr_trace_read_recovery(host, false);
    if (degrade) {
        policy->tune_failure = failed ? DdrDropRetryLimit : DdrDropDiagnostic;
        policy->tune_probes = 0;
        if (failed)
            for (unsigned i = 0; i < 4; ++i)
                policy->tune_probes += __builtin_popcount(failed[i]);
        policy->tune_eye = policy->history[rate == DdrRateReduced].count ?
            policy->history[rate == DdrRateReduced].eyes[0] : (ddr_eye_t){DdrTapCount, 0};
    }
    bool ok = (!degrade && train_link(storage, rate, DdrSweepRecovery, true, sector, failed_tap, failed)) ||
        fallback(storage, status);
    if (ok)
        ddr_trace_read_recovery(host, true);
    policy->blocks = policy->busy_us = 0;
    sdmmc_restore_dma(dma, backup, sizeof(backup));
    sdmmc_card_clock_powersave(host, SDMMC_POWER_SAVE_ENABLE);
    host->deadline_us = old;
    return ok;
}

bool sdmmc_ddr200_retry_io(sdmmc_storage_t *storage, u32 sector, u32 failed[4], bool exhausted)
{
    exclude_tap(failed, tap_readback(storage->sdmmc));
    return recover_io(storage, sector, exhausted, failed);
}

/* Like Hekate, the link is tuned once and retuned only after a data
   error, so ordinary I/O needs no work here. The one exception is a link
   that recovery left below full rate: after a quiet period, a read tries
   to bring it back to 199.68 MHz. */
bool sdmmc_ddr200_before_io(sdmmc_storage_t *storage, u32 sector, bool writing)
{
    ddr_policy_t *policy = &storage->ddr;
    sdmmc_t *host = storage->sdmmc;
    if (!policy->capable || !policy->ready)
        return policy->ready;

    u64 now = get_tmr_us();
    if (writing) {
        policy->last_write = now;
        return true;
    }
    if (!ddr_should_upgrade(policy, now))
        return true;
    u8 backup[512], status[64];
    char *dma = sdmmc_borrow_dma(1, backup);
    if (!dma)
        return true;

    u64 old = begin_budget(host, 1500000);
    sdmmc_card_clock_powersave(host, SDMMC_POWER_SAVE_DISABLE);
    enum DdrRate was = policy->rate;
    ++policy->upgrades;
    policy->retry_at = get_tmr_us() + ddr_retry_delay(policy->upgrades);
    ddr_trace_ladder(DdrRateFull, false, policy->unstable, policy->upgrades);
    if (was != DdrRateSdr104 || enter_from_sdr104(storage, status)) {
        if (!train(storage, DdrRateFull, DdrSweepUpgrade, false, sector, -1))
            fallback(storage, status);
        else
            storage->csd.busspeed = 200;
    } else {
        policy->ready = policy->rate == DdrRateSdr104 && set_sdr104(storage, status);
    }
    ddr_trace_ladder(policy->rate, policy->ready, policy->unstable, policy->upgrades);
    policy->blocks = policy->busy_us = 0;
    sdmmc_restore_dma(dma, backup, sizeof(backup));
    sdmmc_card_clock_powersave(host, SDMMC_POWER_SAVE_ENABLE);
    host->deadline_us = old;
    return policy->ready;
}

void sdmmc_ddr200_count_io(sdmmc_storage_t *storage, u32 blocks, u64 elapsed)
{
    storage->ddr.blocks = MIN((u64)storage->ddr.blocks + blocks, 0xffffffffu);
    storage->ddr.busy_us = MIN(storage->ddr.busy_us + elapsed, 0xffffffffu);
    storage->ddr.last_io = get_tmr_us();
}



