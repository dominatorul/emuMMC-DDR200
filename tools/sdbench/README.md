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
are appended to `/bench/sdbench.log`, with the date, HOS version, card size
and CID.

## Building

```sh
make -j8
```

Requires devkitPro with devkitA64 and libnx.

## Credits

Souldbminer and Lightos wrote the original SDBench.
