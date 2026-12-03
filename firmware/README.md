# openxl330 firmware source (FW231 fast18)

This folder is the source of the firmware the Python package bundles: release 18, register map ABI 6. Its source ID is `0x4aced1d9`, the first four bytes of the release source tree hash in [SOURCES.md](SOURCES.md). Comments, some names, unused build options and some tests were edited after the release was built. The compiled firmware is the same. It is open-source under the MIT licence ([LICENSE](LICENSE)). `firmware/bam_native.c` adapts code from BAM under Apache-2.0: see [NOTICE](NOTICE), [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) and [LICENSES/Apache-2.0.txt](LICENSES/Apache-2.0.txt).

> **Hardware status.** fast18 keeps fast17's control law bit for bit: the golden control traces of every image are unchanged. fast17 has run on a six-servo XL330-M288 arm: motion at 100 Hz, grouped reads and writes, the raw torque command, an over-the-bus ID change across a power cycle, and installation from stock and back. fast18 was then qualified on the same arm. The tests covered:
> - start-up state identical to fast17;
> - the single-servo regression checks, and grouped reads at 1 and 3 Mbaud;
> - a 4 Mbaud traffic soak, with the output off and holding position;
> - a saved rate across a power cycle;
> - recovery in the 200 ms start-up window, by PING and by a rate change;
> - a scan over all seven rates;
> - a long reply at 9600 baud;
> - the first erase of the settings-log page.
>
> Not yet run on hardware:
> - a bus shared with a stock servo at the same rate;
> - sensor reacquire after an encoder dropout;
> - armed operation between 7 and 8 V;
> - the XL330-M077 images, which are a beta with constants estimated from the gear ratio ([docs/M077_BETA.md](docs/M077_BETA.md)).

## What release 18 adds

- **Rate change (write 844):** accepts all seven stock rates, 9600 baud to 4 Mbaud. The servo confirms or reverts within 2 s, as in fast17.
- **Saved start-up rate:** write 1148 saves the current, confirmed rate as the start-up rate. Read 1148 reports the saved rate and how this power cycle started.
- **Start-up window:** a servo saved at a rate other than 1 Mbaud listens at 1 Mbaud for its first 200 ms. A PING, or an accepted rate change, in that window keeps the host in control.
- **Write-protection report:** read 1144 byte 7 reports whether the settings-log page is write-protected.
- **Room for the new code:** the performance images drop read 1080 and the 32, 48 and 52 B forms of read 1064. The logging images keep them and have no settings log (write 1148 answers 7).

## Build

You need `arm-none-eabi-gcc` 15.3.1 (Arm GNU Toolchain 15.3.Rel1) and Python 3. From this folder:

| Image | Command | Output |
| --- | --- | --- |
| `fw231-comp2-fast18` (XL330-M288, performance) | `COMP=1 FW_SOURCE_ID=0x4aced1d9 sh build.sh` | `build/role-1-comp/candidate.bin` |
| `fw231-comp2-fast18-log` (XL330-M288, logging) | `COMP=1 LOG=1 IDLOG=0 FW_SOURCE_ID=0x4aced1d9 sh build.sh` | `build/role-1-comp-log/candidate.bin` |
| `fw231-comp2-fast18-m077` (XL330-M077, performance) | `COMP=1 GEAR=77 FW_SOURCE_ID=0x4aced1d9 sh build.sh` | `build/role-1-comp-m077/candidate.bin` |
| `fw231-comp2-fast18-m077-log` (XL330-M077, logging) | `COMP=1 GEAR=77 LOG=1 IDLOG=0 FW_SOURCE_ID=0x4aced1d9 sh build.sh` | `build/role-1-comp-m077-log/candidate.bin` |

With that toolchain, each `candidate.bin` equals the bundled `src/openxl330/images/<image>/firmware.bin` byte for byte. Three things name the release a binary was built as:
- its manifest's `source_tree_sha256` starts with `4aced1d9`;
- the release ID the servo reports (read 1120, word 1) is `0x4aced1d9`;
- `FW_SOURCE_ID` is the value written into the image.

`build.sh` checks each image with `tests/check_image.py`. A performance image must end below the settings-log page at 0x0800D800.

## Native tests

`sh test_native.sh` builds and runs the host-side tests with clang, AddressSanitizer and UBSan. It covers:
- the controller;
- the bus, including the rate table and the start-up window;
- the settings log (ID and start-up rate);
- sensor reacquire;
- the voltage protection;
- golden control traces for every image variant.

It also runs mutation checks on the UART rate setup, the settings log, the bus scheduler, the torque path and the 844/1148 wiring.

## How the bundled image relates to this source

openxl330 installs through the servo's retained ROBOTIS loader. The loader takes the program in its own upload encoding: `firmware.enc` beside each bundled `firmware.bin`. The package ships both. The encoding step is not part of this repository, so openxl330 installs only the bundled, pinned images, and an image you build yourself cannot be installed with openxl330 as it stands. Each bundled image's manifest pins both files by SHA-256.

## Files

[SOURCES.md](SOURCES.md) lists every file of the firmware source with its SHA-256. This README and `LICENSES/Apache-2.0.txt` were added when the tree was published.
