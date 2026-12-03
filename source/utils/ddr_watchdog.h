/* SPDX-License-Identifier: GPL-2.0-only */
#pragma once
#include "types.h"
#include "util.h"

enum DdrOperation { DdrOpRead = 1, DdrOpWrite, DdrOpOpen, DdrOpClose };
enum DdrOpPhase { DdrOpEntered = 1, DdrOpWaitSd, DdrOpWaitNand, DdrOpRunning, DdrOpUnlock };

/* Starts the watchdog thread. It polls the volume buttons and calls poll
   every 100 ms. */
void ddr_watchdog_start(volatile const u32 *buttons, void (*poll)(void));
bool ddr_watchdog_running(void);
u32 ddr_watchdog_enter(uintptr_t thread, enum DdrOperation op, u32 mmc_id);
void ddr_watchdog_phase(uintptr_t thread, enum DdrOpPhase phase);
void ddr_watchdog_leave(u32 slot);
void ddr_watchdog_report(u64 *out);
