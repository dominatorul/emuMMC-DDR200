# emuMMC DDR200

A fork of [emuMMC](https://github.com/m4xw/emuMMC) that runs the SD card in
DDR200 mode under Horizon OS. It is built on the DDR200 support in Hekate's
SD driver.

DDR200 is a vendor bus mode that transfers data on both clock edges. On the
Switch it runs at 199.68 MHz. Horizon normally uses SDR104, which is limited
to about 100 MB/s. This fork reads at **148–177 MB/s** on the cards tested
so far, depending on the card.

## Performance

### Tested cards

v1.0.2, measured with [SDBench](tools/sdbench). Each value is the best block
size of a full run. MB/s means 10^6 bytes per second. Clocks are CPU / RAM
in MHz; the recommended test is 1785 / 1600.

| Card | Console | Clocks | HOS | Seq read | Sustained read | Random 4 KiB read | Write (new file) | Overwrite | 4 KiB write | 4 KiB overwrite |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Samsung PRO Ultimate 512 GB | OLED | 1020 / 1331 (stock) | 16.0.3 | **177.1 MB/s** | **177.0 MB/s** | **2,621 IOPS** | **69.4 MB/s** | **74.1 MB/s** | **2.43 MB/s** | **4.20 MB/s** |
| Samsung PRO Plus 512 GB | OLED | 1785 / 1600 | 21.2.0 | 147.8 MB/s | 141.1 MB/s | 1,761 IOPS | 26.9 MB/s | 28.3 MB/s | 1.01 MB/s | 1.95 MB/s |
| Samsung EVO Select 512 GB | Lite | 1785 / 1600 | 23.0.1 | 124.2 MB/s | 124.2 MB/s | 2,007 IOPS | 4.9 MB/s | 5.0 MB/s | 0.61 MB/s | 1.12 MB/s |

Every run verified 1,680 MiB with 0 data errors. The PRO Ultimate result is
from muha, at stock clocks. The EVO Select read about 105 MB/s before DDR200;
its writes are about 5 MB/s with or without it, so the card limits them. More cards, consoles and versions are collected on the
**[SDBench results page](https://dominatorul.github.io/sdbench-results/)**;
[submit yours](https://github.com/dominatorul/sdbench-results/issues/new?template=submit.yml).

### v1.0.1 and v1.0.2 compared

Measured with [SDBench 1.2.1](tools/sdbench) on a Samsung PRO Plus 512 GB,
HOS 21.2.0. MB/s means 10^6 bytes per second.

| Test | v1.0.1 | v1.0.2 |
| --- | ---: | ---: |
| Sequential read, 8 MiB | 147.8 MB/s | 147.7 MB/s |
| Sequential read, 2 MiB to 64 KiB blocks | 145.9–147.9 MB/s | 140.6–141.0 MB/s\* |
| Sequential read, 16 KiB blocks | 141.2 MB/s | 134.8 MB/s\* |
| Sequential read, 4 KiB blocks | 47.6 MB/s | 45.6 MB/s |
| Sustained read, 4 × 512 MiB at 1 MiB | 147.8–147.9 MB/s | 141.0–141.2 MB/s\* |
| Random read, 512 KiB, queue depth 1 | 128.0 MB/s | 123.5 MB/s |
| Random read, 4 KiB, queue depth 1 | 1,986 IOPS | 1,761 IOPS |
| Write to a new file, 8 MiB | 27.2 MB/s | 26.9 MB/s |
| **Write to a new file, 4 KiB** | 0.72 MB/s | **1.01 MB/s** |
| Overwrite in place, 512 KiB | 27.7 MB/s | 27.6 MB/s |
| **Overwrite in place, 4 KiB** | 1.09 MB/s | **1.95 MB/s** |
| Data verified during the run | 1,680 MiB, 0 errors | 1,680 MiB, 0 errors |

\* Sequential reads on this card measure either about 148 or about
141 MB/s, sometimes changing in the middle of a run, on builds with and
without the v1.0.2 changes. The card probably reads a freshly written test
file faster than one it has had time to move internally. The v1.0.2 run
changed speed after its first test.

Small writes now match or beat Nintendo's own driver, measured with stock
emuMMC: 1.79 MB/s for 4 KiB overwrites and 1.01 MB/s for a new file.

The card limits sequential reads: the PRO Ultimate reads about 20% faster
than the PRO Plus on the same driver. The driver keeps a card read running
behind every Horizon read, so the card never waits for Horizon.

## Status

- **Tested setup:** Samsung PRO Plus on HOS 21.2.0, Atmosphère 1.12.2 and
  Hekate 6.5.5, Samsung PRO Ultimate on HOS 16.0.3 (both on a Switch OLED),
  and Samsung EVO Select on a Switch Lite with HOS 23.0.1. See the
  [results page](https://dominatorul.github.io/sdbench-results/) for more.
- **Supported HOS:** 1.0.0 to 23.5.0, from the mainline emuMMC FS tables.
- **Cards:** see [SD cards](#sd-cards) below.
- **Boot:** Hekate launches Atmosphère directly with `emummcforce=1`.
  Fusée isn't needed.

## SD cards

The card must support DDR200. Check the
[Switchroot SD card guide](https://wiki.switchroot.org/wiki/sd-card-guide)
before buying or installing: it lists which cards run DDR200 on the Switch.

> [!WARNING]
> This build runs DDR200 only. A card limited to SDR104 hangs at boot.
> Keep a backup of your previous `emummc.kipm` so you can restore it from
> a PC if the console doesn't boot.

SanDisk cards need DLL sync, which the Tegra X1 SD controller can't do, so
they don't run DDR200 on the Switch.

## Features

- DDR200 at 199.68 MHz with manual tap tuning, as in Hekate. The driver
  centers the widest passing CMD19 window and retunes only after a data
  error.
- DDR200 only, with no runtime fallback to SDR104. A failed link retrains
  at 199.68 MHz.
- ADMA2 for all ordinary SD transfers.
- **Background read streaming.** Horizon never asks for more than 512 KiB
  at a time, and the card waits about 0.5 ms before each command. The
  driver recognises sequential readers (up to four at once, so metadata
  reads don't break a game's data stream) and keeps the next 1 MiB card
  read running while Horizon copies out the previous one. It pauses while
  Horizon writes next to the data it reads, so small writes never wait
  behind a background read.
- **SD card write cache.** SD 6.0 cards (all A2 cards) can take writes
  into their own RAM. The driver turns the cache on and flushes it after
  every write to the emuMMC NAND image, 100–200 ms after the last SD
  write, and before sleep. A hard power cut can lose SD writes from the
  last 200 ms; emuMMC system and save data is always flushed first. Cards
  that list no cache, such as the Samsung PRO Plus tested, are left alone.
- Sleep and wake support. The link is handed back at SDR104 before sleep
  and returned to DDR200 after wake.
- A diagnostic trace. Hold **VOL+ and VOL−** for three seconds, then
  release both to save a report to `atmosphere/fatal_errors`. Decode it
  with `python3 tools/read-ddr-trace.py report_*.bin`.

The upstream emuMMC features are unchanged: raw-partition and file-based
emuMMC, `/Nintendo` folder redirection and exosphere-based configuration.

## Testing

Testers are welcome, especially with other cards and consoles. Please
report results, crashes and anything unexpected as a
[GitHub issue](https://github.com/dominatorul/emuMMC-DDR200/issues/new?template=test-report.md).
Include the SDBench log, a DDR200 trace (hold **VOL+ and VOL−** for three
seconds) and your card, console and firmware versions.

Running SDBench through title override (hold **R** while starting a game)
is also recommended, as well as from the album applet.

To add your card to the
[SDBench results page](https://dominatorul.github.io/sdbench-results/),
[submit your SDBench log there](https://github.com/dominatorul/sdbench-results/issues/new?template=submit.yml)
with just your name. SDBench 1.2.3 and newer log the card (from its CID,
as Hekate shows it), console model, CPU/GPU/RAM clocks, emuMMC build and
firmware, and end each run with a log check, so the page reads everything
from the log and rejects edited ones. The recommended test is CPU 1785 MHz
and RAM 1600 MHz, through title override.

## Installing

1. Download `emummc.kipm` from the
   [latest release](https://github.com/dominatorul/emuMMC-DDR200/releases/latest).
2. Back up `bootloader/sys/emummc.kipm` on the SD card.
3. Copy the new `emummc.kipm` to `bootloader/sys/`.
4. Add or keep a Hekate entry like this:

   ```ini
   [CFW on emuMMC (DDR200)]
   pkg3=atmosphere/package3
   emummcforce=1
   ```

To roll back, restore the backup.

## Building

You need devkitPro with devkitA64 and libnx.

```sh
make clean
make -j4
python3 tools/package-build.py
```

This produces `emummc.kipm`. Run the host tests with `sh tests/run.sh`
(clang with ASan and UBSan).

SDBench, the benchmark used for the numbers above, lives in
[tools/sdbench](tools/sdbench). Build it with `make -C tools/sdbench`; a
prebuilt `sdbench.nro` is attached to each release. Its log names the card,
console, clocks and emuMMC build. Each `emummc.kipm` carries its version
(`git describe`, or `DDR200_VERSION=...` on the make line) so SDBench can
name it.

See [DDR200.md](DDR200.md) for how the link, recovery, streaming and
trace work.

## Credits

- **Dominatorul** develops and maintains this fork.
- **CTCaer** wrote the original DDR200 implementation in
  [Hekate](https://github.com/CTCaer/hekate/blob/8e1392df4569ac501a115867056b13c361429e9e/bdk/storage/sdmmc.c#L1388).
- **Lightos** wrote the [first DDR200 port to Horizon OS](https://github.com/Lightos1/emuMMC_ddr200).
- **HAZEL** helped with development and debugging.
- **m4xw** wrote emuMMC. **SciresM** and **hexkyz** provided FS offsets and
  research. **naehrwert** wrote the original Hekate SDMMC driver.
  **jakibaki** wrote the KIP injection PoC. **switchbrew** and
  **devkitPro** provided the toolchain.

## License

GPLv2. See [LICENSE](LICENSE).
