# SDBench changelog

## 1.2.3

- The log header also has the console model (`Console:`), the CPU, GPU and
  RAM clocks (`Clocks:`), the Atmosphere version and whether emuMMC or
  sysMMC is running (`Firmware:`), the emuMMC build in
  `bootloader/sys/emummc.kipm` (`emuMMC driver:`) and whether SDBench was
  started through title override or the album (`Launched from:`).
- The emuMMC build is named from the version string emuMMC-DDR200 builds
  now carry, or from the SHA-256 of a known release (v1.0.0 to v1.0.2, and
  stock emuMMC from Hekate 6.5.5).
- A complete run ends with `Log check:`, an FNV-1a code over the run's text.
  The [results page](https://dominatorul.github.io/sdbench-results/) uses it
  to accept only complete, unedited logs.

## 1.2.2

- The log header has a new `Card:` line with the card's maker, product
  name, OEM ID, revision and manufacture date, decoded from the CID. Maker
  names follow Hekate's list, so they match what Hekate's SD card info shows.
- Dominatorul is credited as an author, first, in the app info and README.
- `make DEV=1` builds `sdbench-dev.nro`, a one-minute developer build: one read pass, then write tests with per-call latency, random overwrites, a 256 MiB sustained write and a small-file test. It logs to `/bench/sdbench-dev.log`.

## 1.2.1

- Each run deletes test files left by earlier runs or older versions,
  writes a fresh 512 MiB test file and checks it.
- All test files are deleted when the run finishes or is stopped with +.
  Only `/bench/sdbench.log` stays.
- New overwrite-in-place test at 8 MiB, 1 MiB, 512 KiB, 64 KiB and 4 KiB.
  It rewrites the existing test file, so no space is allocated, as with an
  install that creates its file at full size first. The whole file is
  verified again afterwards.

## 1.2.0

- Reads and writes call `fsFileRead` and `fsFileWrite` directly, with 4 KiB
  aligned buffers. Stdio buffering no longer affects results.
- Only transfers (and the final write flush) are timed. Opening files and
  generating test patterns are not.
- Results are in MB/s (10^6 bytes/s) with MiB/s alongside.
- Each sequential read size runs three times and reports the median and
  range. New sizes: 128 KiB, 16 KiB and 4 KiB.
- New sustained-read test: four passes over 512 MiB.
- New random-read test at queue depth 1 with 4 KiB, 64 KiB and 512 KiB
  blocks, reporting MB/s, IOPS and latency.
- Data integrity checks: a 512 MiB test file with an offset-dependent
  pattern, a full verify pass, verified random reads and a readback of the
  8 MiB write. Corruption is reported instead of counted as speed.
- Writes go to a new file from empty, as an install or copy would.
- The log starts with the date, HOS version, card size, FS speed mode and
  CID, and holds up to 32 KiB per run.
- The old 128 MiB `read_fixture.bin` is replaced by
  `/bench/fixture_v2.bin` and deleted automatically.

## 1.1.4

- Read tests run first, from 8 MiB down to 64 KiB, followed by a read soak.
- Press + to stop at any point. The log is saved on exit.
