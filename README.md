# emuMMC DDR200

A fork of [emuMMC](https://github.com/m4xw/emuMMC) that runs the SD card in
DDR200 mode under Horizon OS. It is the first DDR200 implementation for HOS,
built on the DDR200 support in Hekate's SD driver.

DDR200 is a vendor bus mode that doubles the SD data rate over SDR104. On
the Switch it runs at 199.68 MHz on both clock edges. The usual SD limit is
about 95 MB/s, and DDR200 can read much faster.

## Status

- **Tested setup:** Samsung PRO Plus on HOS 21.2.0, Atmosphère and Hekate.
- **Supported HOS:** 1.0.0 to 23.5.0, from the mainline emuMMC FS tables.
- **Cards:** the card must advertise DDR200. SanDisk cards need DLL sync,
  which the Tegra X1 SD controller can't do, so they don't work.
- **Boot:** Hekate launches Atmosphère directly with `emummcforce=1`. Fusée isn't needed.

## Features

- DDR200 at 199.68 MHz with manual tap tuning. The driver picks the center
  of the widest passing window and retunes as the window drifts with load
  and temperature.
- Runs only at DDR200, with no runtime fallback to SDR104. A failed link
  retrains at 199.68 MHz.
- ADMA2 for all ordinary SD transfers.
- Background streaming of sequential reads. Horizon reads the SD in
  512 KiB pieces. The driver keeps the next 1 MiB read running while
  Horizon copies the previous one, so the card doesn't idle between commands.
- Sleep and wake support. The link is handed back to Horizon at SDR104
  before sleep and returned to DDR200 after wake.
- A diagnostic trace. Hold **VOL+ and VOL−** for three seconds, then release
  both to save a report to `atmosphere/fatal_errors`. Decode it with
  `python3 tools/read-ddr-trace.py report_*.bin`.

The upstream emuMMC features are unchanged: raw-partition and file-based
emuMMC, `/Nintendo` folder redirection and exosphere-based configuration.

## Building

You need devkitPro with devkitA64 and libnx.

```sh
make clean
make -j4
python3 tools/package-build.py
```

This produces `emummc.kipm`. Run the host tests with `sh tests/run.sh`
(clang with ASan and UBSan).

## Installing

1. Back up `bootloader/sys/emummc.kipm` on the SD card.
2. Copy the new `emummc.kipm` to `bootloader/sys/`.
3. Add or keep a Hekate entry like this:

   ```ini
   [CFW on emuMMC (DDR200)]
   pkg3=atmosphere/package3
   emummcforce=1
   ```

To roll back, restore the backup.

See [DDR200.md](DDR200.md) for the runtime policy, build options and
diagnostic builds.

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
