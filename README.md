# emuMMC DDR200

A fork of [emuMMC](https://github.com/m4xw/emuMMC) that runs the SD card in
DDR200 mode under Horizon OS. It is built on the DDR200 support in Hekate's
SD driver.

DDR200 is a vendor bus mode that transfers data on both clock edges. On the
Switch it runs at 199.68 MHz. Horizon normally uses SDR104, which is limited
to about 100 MB/s. This fork reads at **148–177 MB/s** on the cards tested
so far, depending on the card.

## Performance

The best SDBench result for each card tested so far, updated from the
**[SDBench results page](https://dominatorul.github.io/sdbench-results/)**
whenever a result is added:

<a href="https://dominatorul.github.io/sdbench-results/">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://dominatorul.github.io/sdbench-results/summary-dark.svg">
    <img alt="Best SDBench result per SD card with emuMMC-DDR200" src="https://dominatorul.github.io/sdbench-results/summary-light.svg">
  </picture>
</a>

The page has every result, all seven tests, and filters for emuMMC version,
console and clocks. [Submit yours](https://github.com/dominatorul/sdbench-results/issues/new?template=submit.yml)
with SDBench 1.2.3 or newer; the recommended test is CPU 1785 MHz and RAM
1600 MHz.

The card limits sequential reads: the PRO Ultimate reads about 20% faster
than the PRO Plus on the same driver. The driver keeps a card read running
behind every Horizon read, so the card never waits for Horizon. Small writes
match or beat Nintendo's own driver: with stock emuMMC on the PRO Plus, 4 KiB
overwrites ran at 1.79 MB/s and new-file writes at 1.01 MB/s, against 1.95
and 1.01 MB/s with v1.0.2.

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
