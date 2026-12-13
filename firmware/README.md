# openxl330 firmware source (FW231 fast19)

This folder is the source of the firmware the Python package bundles: release 19, register map ABI 7. Its source ID is `0x75cbf253`, the first four bytes of the source tree hash in [SOURCES.md](SOURCES.md). It is open-source under the MIT licence ([LICENSE](LICENSE)). `firmware/bam_native.c` adapts code from BAM under Apache-2.0: see [NOTICE](NOTICE), [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) and [LICENSES/Apache-2.0.txt](LICENSES/Apache-2.0.txt).

> **Hardware status.** fast19 is fast18 plus two driver options, both off at every power-up. With both off, the control law is fast18's bit for bit: every existing golden control trace is unchanged, and a new trace covers the brake. fast18 was qualified on a six-servo XL330-M288 arm (start-up state, regression and grouped-read checks at 1 and 3 Mbaud, a 4 Mbaud traffic soak, a saved rate across a power cycle, the 200 ms start-up window, a scan over all seven rates, a long reply at 9600 baud, the first erase of the settings-log page), and a bus shared with a stock servo at 1 Mbaud was scanned with the output off. fast19 was then qualified on two XL330-M288 servos carrying pendulum loads. Those servos ran a build with source ID `0x1caf4cf2`. Only comments, documents, tests and code that is not in these images changed after it, so each image here differs from that build in the four source-ID bytes and nowhere else. The tests covered:
> - installation over fast18, with start-up state identical to fast18;
> - with both options off: the single-servo regression checks, grouped reads and a traffic soak, with a worst-case control tick within a few microseconds of fast18's on the same servos (one check, the small torque pulses, cannot be judged with a pendulum attached and failed there on fast18 and fast19 alike);
> - a saved rate and the power-on reset reason across real power cycles, and both options cleared by a power-up;
> - the brake: a joint's run-on after a duty pulse, coasting against braking, and a loaded joint released from +30°;
> - the driver fault check: its counters while holding, braking and driving into a stall at full duty, with no false trip;
> - both options on under grouped traffic, with the same tick and interrupt-masked times as with them off.
>
> Not yet run on hardware:
> - fast19 on the six-servo arm;
> - a real motor-driver cut-out (overcurrent or over-temperature), so the fault path itself has not been seen;
> - sensor reacquire after an encoder dropout;
> - armed operation between 7 and 8 V;
> - the XL330-M077 images, which are a beta with constants estimated from the gear ratio ([docs/M077_BETA.md](docs/M077_BETA.md)).

## What release 19 adds

- **Driver options (write 1156, 1 byte, only while the output is off):** bit 0 is brake at zero, bit 1 the driver fault check. Both are RAM settings, off after every boot. A write while armed answers 7, a wrong size 5, an unknown bit 4. Every accepted write zeroes the counters.
- **Brake at zero (bit 0):** while armed, a control tick whose planned duty is 0 keeps the motor bridge on with duty 0, so the motor is shorted instead of coasting. That is always the case for open-loop duty 0 (write 260) and raw torque 0 (write 268), and for the PD law when its total rounds to duty 0. **Compensated torque 0 (write 264) does not brake**: it means zero output torque, and the gear-train compensation keeps cancelling friction and back-EMF while the joint moves, so a loaded joint falls faster than with the output off. Turning the output off, every fault and a sensor reject still coast. Braking current does not pass the current-sense resistor, so the current reading and the current-overload shutoff do not see it.
- **Driver fault check (bit 1):** the motor driver's EN/FAULT line (PA12) is read every tick the bridge is on. 51 low ticks in a row (25.5 ms) latch fault bit 2048 ("driver") and turn the output off; the clear-faults write clears it. One-tick lows at each bridge re-enable are normal.
- **Driver status (read 1156, 16 bytes):** the options, the ticks checked with the bridge on (0 while the output is off), the low ticks among them, and the current and longest run of lows.
- **Torque units in the source:** the register words and the control law are unchanged. The source now documents one firmware torque unit as 2 N·m (a firmware torque number is half the N·m value; torque constant 0.1008 N·m/V), from a pendulum measurement. Hosts before openxl330 0.4.0 converted with half that value.

## Build

You need `arm-none-eabi-gcc` 15.3.1 (Arm GNU Toolchain 15.3.Rel1) and Python 3. From this folder:

| Image | Command | Output |
| --- | --- | --- |
| `fw231-comp2-fast19` (XL330-M288, performance) | `COMP=1 FW_SOURCE_ID=0x75cbf253 sh build.sh` | `build/role-1-comp/candidate.bin` |
| `fw231-comp2-fast19-log` (XL330-M288, logging) | `COMP=1 LOG=1 IDLOG=0 FW_SOURCE_ID=0x75cbf253 sh build.sh` | `build/role-1-comp-log/candidate.bin` |
| `fw231-comp2-fast19-m077` (XL330-M077, performance) | `COMP=1 GEAR=77 FW_SOURCE_ID=0x75cbf253 sh build.sh` | `build/role-1-comp-m077/candidate.bin` |
| `fw231-comp2-fast19-m077-log` (XL330-M077, logging) | `COMP=1 GEAR=77 LOG=1 IDLOG=0 FW_SOURCE_ID=0x75cbf253 sh build.sh` | `build/role-1-comp-m077-log/candidate.bin` |

With that toolchain, each `candidate.bin` equals the bundled `src/openxl330/images/<image>/firmware.bin` byte for byte. Another compiler version gives different machine code. Three things name the release a binary was built as:
- its manifest's `source_tree_sha256` starts with `75cbf253`;
- the release ID the servo reports (read 1120, word 1) is `0x75cbf253`;
- `FW_SOURCE_ID` is the value written into the image.

`build.sh` checks each image with `tests/check_image.py`. A performance image must end below the settings-log page at 0x0800D800.

## Native tests

`sh test_native.sh` builds and runs the host-side tests with clang, AddressSanitizer and UBSan. It covers:
- the controller;
- the bus, including the rate table and the start-up window;
- the settings log (ID and start-up rate);
- sensor reacquire;
- the voltage protection;
- the driver options: the brake in the bridge and the planner, the fault check and register 1156;
- golden control traces for every image variant.

It also runs mutation checks on the UART rate setup, the settings log, the bus scheduler, the torque path, the 844/1148 wiring and the driver options.

## How the bundled image relates to this source

openxl330 installs through the servo's retained ROBOTIS loader. The loader takes the program in its own upload encoding: `firmware.enc` beside each bundled `firmware.bin`. The package ships both. The encoding step is not part of this repository, so openxl330 installs only the bundled, pinned images, and an image you build yourself cannot be installed with openxl330 as it stands. Each bundled image's manifest pins both files by SHA-256.

## Files

[SOURCES.md](SOURCES.md) lists every file of the firmware source with its SHA-256. This README and `LICENSES/Apache-2.0.txt` were added when the tree was published.
