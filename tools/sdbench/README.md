# SDBench

An SD card benchmark for Horizon OS. This fork is used to measure
[emuMMC DDR200](../../README.md) builds, so it puts
accuracy and data integrity before speed. See [CHANGELOG.md](CHANGELOG.md).

## What it measures

1. **Sequential read** at 8, 4, 2 and 1 MiB, then 512, 256, 128, 64, 16 and
   4 KiB blocks. Each size runs three times. The median is reported, with
   the range in brackets.
2. **Sustained read**: four full passes over the 512 MiB test file at
   1 MiB blocks, to show thermal or tuning drift.
3. **Random read** at queue depth 1 with 4 KiB, 64 KiB and 512 KiB blocks.
   Reports MB/s, IOPS and average latency, and verifies every read.
4. **Verify**: an untimed read of the whole test file, checked word by word.
5. **Sequential write** to a new file at 8 MiB, 1 MiB, 512 KiB, 64 KiB and
   4 KiB blocks, including the final flush. The 8 MiB file is read back
   and verified.
6. **Overwrite in place** of the existing test file with the same sizes. No
   space is allocated, as with an install that creates its file at full
   size first. The whole file is verified again afterwards.

## How it keeps results accurate

- It calls `fsFileRead` and `fsFileWrite` directly. There is no stdio
  buffering or fsdev path handling in the timed loop.
- Buffers are 4 KiB aligned.
- Only transfers (and the write flush) are timed, using the 19.2 MHz system
  tick. Opening files and generating patterns are not timed.
- Every test waits 250 ms before starting so earlier I/O has settled.
- The test file `/bench/fixture_v2.bin` holds a pattern that depends on each
  word's offset, so stale, shifted or corrupted data fails the check.
  A fast but unreliable bus shows up as `DATA ERRORS` instead of a good
  score.
- **MB/s** is decimal (10^6 bytes/s), the unit SD card vendors use.
  **MiB/s** is shown next to it.

Each run deletes test files left by earlier runs or older versions,
writes a fresh 512 MiB test file, checks it, and deletes every test file
when it finishes or is stopped. Only `/bench/sdbench.log` stays.

## Using it

Launch it from the Homebrew Menu. Press **+** to stop at any time. Results
are appended to `/bench/sdbench.log`, with the date, HOS version, card size,
CID, the card's maker, product name and manufacture date decoded from the
CID as Hekate shows them, and the console, clocks, firmware and emuMMC
build, for example:

```
SD 512.7 GB, FS speed mode 3, CID 74A18157F21C3035533846464D531B00
Card: Samsung (1B) FF8S5, OEM SM, rev 3.0, made 04/2023
Console: Switch OLED (Aula)
Clocks: CPU 1785 MHz, GPU 768 MHz, RAM 1600 MHz
Firmware: Atmosphere 1.12.2, emuMMC partition
emuMMC driver: emuMMC-DDR200 v1.0.2
Launched from: title override
```

A complete run ends with `Log check: XXXXXXXX`, a code over the run's text
that the [results page](https://dominatorul.github.io/sdbench-results/)
checks. Submit the log there unchanged. The recommended test is CPU 1785 MHz
and RAM 1600 MHz, started through title override.

## Developer build

`make DEV=1` builds `sdbench-dev.nro` for driver work. It takes about a
minute and logs to `/bench/sdbench-dev.log`:

1. A 128 MiB test file, timed.
2. One 1 MiB read pass over it.
3. Writes to a new file and overwrites in place at 8 MiB, 1 MiB, 128 KiB,
   32 KiB and 4 KiB, with the median, 99th percentile and longest call
   time and the flush time for each size. Every new file is read back.
4. Random overwrites at 4 KiB and 64 KiB, queue depth 1.
5. A 256 MiB sustained write, reported per 32 MiB, then verified.
6. 128 small files of 64 KiB, each created, written and flushed.

## Building

```sh
make -j8
```

Requires devkitPro with devkitA64 and libnx.

## Credits

SDBench is by Dominatorul, Souldbminer and Lightos. Souldbminer and Lightos wrote the original version.
