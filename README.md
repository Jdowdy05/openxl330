![openxl330 — open firmware for XL330 servos: 2 kHz torque PD, gains in N·m/rad, gear-train compensation, N·m torque feedback](https://raw.githubusercontent.com/Jdowdy05/openxl330/main/assets/banner.png)

<p align="center">
<b>Open replacement firmware for the ROBOTIS XL330 servo, with a Python library and installer.</b><br>
2 kHz torque-based position control, gains in N·m/rad, gear-train compensation and N·m torque feedback, on the same servo.
</p>

<p align="center">
  <a href="https://github.com/Jdowdy05/openxl330/releases/download/v0.2.1/openxl330_comparison_1080p.mp4"><img src="https://raw.githubusercontent.com/Jdowdy05/openxl330/main/assets/arm/teaser.gif" width="640" alt="The same six-servo arm with the same commands: stock firmware vs openxl330 tracking a figure-8. End-effector error 41.4 mm vs 6.7 mm RMS."></a><br>
  <a href="https://github.com/Jdowdy05/openxl330/releases/download/v0.2.1/openxl330_comparison_1080p.mp4"><b>▶ Watch the 95 s comparison video</b></a> (silent)
</p>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/Jdowdy05/openxl330/main/assets/features/features-card-dark.png">
  <source media="(prefers-color-scheme: light)" srcset="https://raw.githubusercontent.com/Jdowdy05/openxl330/main/assets/features/features-card-light.png">
  <img src="https://raw.githubusercontent.com/Jdowdy05/openxl330/main/assets/features/features-card-light.png" width="800"
       alt="What makes openxl330 different. 2 kHz torque PD: torque-based position control running at 2 kHz on the servo. Torque in real units: torque commands and feedback in N·m; Kp in N·m/rad, Kd in N·m·s/rad (see Notes at the end). Gear-train compensation: compensation for gear-train friction, back-EMF and rotor inertia. Protections you set: adjustable voltage, temperature and I²t limits; no travel or speed cut-offs. Lower lag: 53 ms best-fit lag vs 76–102 ms for stock in a like-for-like chirp test. Fast group bus: Fast Sync Read and grouped Sync Write at 1, 2 or 3 Mbaud.">
</picture>

**What's new in 0.4.0:** torque numbers now use a corrected torque constant (twice the old numbers, see "Upgrading from 0.3" below), fast19 firmware with optional motor-driver brake and fault check, and an XL330 actuator model for simulators. See the [changelog](https://github.com/Jdowdy05/openxl330/blob/main/CHANGELOG.md).

# openxl330

openxl330 is replacement firmware for the XL330-M288 smart servo (and, as a beta, the XL330-M077), with a Python library and command-line installer. It provides 2 kHz torque-based position control, gear-train compensation, grouped motion commands, and position, velocity and estimated torque feedback. It uses Dynamixel Protocol 2.0 framing with its own [register map](https://github.com/Jdowdy05/openxl330/blob/main/docs/registers.md).

> **Installing replaces the stock ROBOTIS firmware. There is no supported way back to stock (an experimental route through ROBOTIS Dynamixel Wizard is described in [returning to stock firmware](https://github.com/Jdowdy05/openxl330/blob/main/docs/returning-to-stock.md)). Not affiliated with ROBOTIS. Use at your own risk.**

## Results on a six-servo arm

We ran one small arm, six XL330-M288 servos, through the same goal streams twice: once on openxl330 and once on stock firmware. Both firmwares received identical commands at 100 Hz, as plain position goals.

[![Figure-8 side by side: stock firmware at P800 and openxl330, with the end-effector path and the running error](https://raw.githubusercontent.com/Jdowdy05/openxl330/main/assets/arm/poster.jpg)](https://github.com/Jdowdy05/openxl330/releases/download/v0.2.1/openxl330_comparison_1080p.mp4)

| Test (medium speed, typical take) | Stock firmware (P800) | openxl330 |
|---|---:|---:|
| Figure-8: end-effector error, RMS | 41.4 mm | **6.7 mm** |
| Circle: end-effector error, RMS | 39.0 mm | **6.07 mm** |
| Pick-and-place: end-effector error, RMS | 44.6 mm | **7.68 mm** |
| Holding against gravity: shoulder sag | 4.35° | **1.14°** |
| Base step: lag / 10–90 % rise | 32 / 117 ms | **20 / 85 ms** |

Two more results from the same session:

- **Factory stock gain:** at the factory gain (P400), stock firmware let the shoulder sag 26.3° below the goal when lifting into the arm's ready pose. The table therefore uses P800, twice the factory gain, which is a generous setting for stock.
- **Timed goals:** openxl330 can also interpolate between goals on the servo (`move(..., duration=...)`). On the figure-8 this removed the 32 ms command lag and cut the error from 6.7 mm to 5.84 mm. The table does not use it, so that both firmwares get the same stream.

How we tested, and caveats:

- **One arm, two takes:** one five-joint arm plus a gripper, and two takes per condition. The table shows the typical take: with two takes, the worse openxl330 run and the better stock run.
- **Same commands:** both firmwares got the same 100 Hz stream of plain position goals over a BusLinker adapter at 1 Mbaud (macOS). Telemetry was read every other cycle, at 50 Hz. openxl330 ran fast17 with Kp 7.0 N·m/rad and Kd 0.20 N·m·s/rad (3.5 and 0.10 in the units before 0.4.0).
- **End-effector error:** the 3D distance between the tip computed from the joint readings and the target, through the arm's kinematic model.
- **Video sync:** the stock takes are synced to the video on the start of motion, because their status LEDs were not visible to the camera. The openxl330 takes use the LEDs. The numbers come from the telemetry and do not depend on the video sync.
- **Power wiring:** fast moves needed thicker motor power cables. With thin cables, supply-voltage excursions at the far end of the chain tripped openxl330's supply-voltage protection (`voltage` fault, 0x400); the firmware does not record which bound tripped. Stock firmware ignores input-voltage errors by default.
- **No guarantee:** your servos, load, wiring and gains will give different numbers.

The earlier single-servo pendulum tests (chirp, steps and sag) are on [their own page](https://github.com/Jdowdy05/openxl330/blob/main/docs/single-servo-tests.md).

## Gravity-compensated teach mode

With a torque command per joint, the arm can carry its own weight while you move it by hand. In the [teach-mode example](https://github.com/Jdowdy05/openxl330/blob/main/examples/gravity_teach.py), each joint gets a scaled share of the gravity torque from your own robot model, through the raw motor-torque command. Gear friction then holds the arm wherever you let go.

On our arm it held within 0.18° of where it was released, with no dither, while moving freely under one finger. In a separate 10 s hands-off check, the joints it carried stayed within 0.09° (one encoder count). The example also calibrates the per-joint scale. Our arm needed 0.80–1.38 of the model's gravity torque (0.40–0.69 in the units before 0.4.0). Read the safety notes at the top of the example before running it.

## Quickstart

This example expects three openxl330 servos at IDs 1–3. Replace the example port with the name from `openxl330 ports`. For a bench run, support any load that could fall and keep clear of the joints.

```python
from time import sleep
from openxl330 import Bus

with Bus("/dev/ttyUSB0") as bus:
    with bus.group([1, 2, 3], off_on_exit=True) as arm:
        arm.configure()
        arm.enable()
        arm.move({1: arm.read()[1].position + 0.08}, duration=0.5)
        sleep(0.6)
        print(arm.read()[1].position)
```

To try the same code in simulation, replace `Bus("/dev/ttyUSB0")` with `Bus.simulated(3)`. `off_on_exit=True` requests torque OFF when leaving the group. Confirm that every joint is OFF if communication fails. The [quickstart](https://github.com/Jdowdy05/openxl330/blob/main/docs/quickstart.md) and [examples](https://github.com/Jdowdy05/openxl330/tree/main/examples/) cover discovery, control, calibration, a guided first move, a gripper, gravity-compensated teaching and simulated installation.

## Install the Python package

Use Python 3.10 or later.

```sh
pip install openxl330
```

The graphical tool is a separate package, openxl-studio. Once it is on PyPI, `pip install "openxl330[studio]"` installs it together with openxl330; plain `pip install openxl330` stays without Qt.

To install from a checkout instead, build the wheel and source archive from the source tree, then install the wheel in your environment.

```sh
python -m pip install build
python -m build
python -m pip install dist/openxl330-0.4.0-py3-none-any.whl
```

## Upgrading from 0.3

**Torque numbers in 0.4.0 are twice as large as in 0.3.0 for the same servo behaviour.** The torque constant is now 0.1008 N·m/V (the old value was about half the real one; [the evidence](https://github.com/Jdowdy05/openxl330/blob/main/docs/models.md#where-the-xl330-m288s-torque-constant-comes-from)). A 0.3.0 script with hard-coded gains, such as `configure(3.5, 0.10)`, still runs on 0.4.0 with no error, but at half the stiffness. To keep the same behaviour, double these numbers:

- Kp and Kd: `configure` and `set_gains`, on a servo and on a group, and the command line's `openxl330 configure --kp` and `--kd`;
- torque commands (`set_torque`);
- torque limits and the torque constant, where a script builds the PD configuration itself (`registers.pd_config`'s gain and limit);
- the `Compensation` fields `friction`, `damping`, `inertia_ff`, `inertia_fb` and `boost`;
- the `Model` fields `k_nm_per_v`, `kp_comp`, `kd_comp`, `kp_plain` and `kd_plain`, if a script builds its own `Model`;
- gravity scales saved under 0.3.0 for `examples/gravity_teach.py --scales`: they now give half the gravity support, so the arm sags when you let go of it. Double them, or calibrate again.

`friction_load`, `friction_speed`, `boost_s`, `accel_filter_shift`, positions, velocities, currents, duty, temperature and voltage do not change. Torques, gains, the torque constant and the torque limit that the library reads back are also twice as large. A script that calls `configure()` with no gains needs no change (the defaults moved from 3.5 / 0.10 to 7.0 / 0.20).

**Do the servos need an update too?**

- **With openxl330's own API or command line: no.** Servos on fast18 keep working and need no reinstall, because the firmware words are unchanged.
- **With the compat layer (LeRobot, Reachy Mini, `StockTable`): yes, before you run a script.** The compat layer serves only the release this openxl330 bundles, fast19. On a servo still running fast18 the script stops with `NotSupported`. Update every servo with `openxl330 update`, or stay on openxl330 0.3.0: fast19 has not yet run on the six-servo arm or through openxl330's own commands. The stock-unit P and D gains in such a script need no change, because openxl330 converts them.

Upgrade openxl330 on every computer before you update a servo: openxl330 0.3.0 refuses a servo running fast19. The full list is in the [changelog](https://github.com/Jdowdy05/openxl330/blob/main/CHANGELOG.md).

## Supported hardware

The installer supports the **XL330-M288** (model 1200). The proven starting combinations use stock firmware V50, V52 or V53 and retained loader v6. The **XL330-M077** (model 1190) is a **beta**: its constants are estimated from its gear ratio, not yet measured on hardware, and installing on one needs `--beta` (see [servo models](https://github.com/Jdowdy05/openxl330/blob/main/docs/models.md)). Use a half-duplex TTL Dynamixel adapter and a separate servo power supply. See [wiring](https://github.com/Jdowdy05/openxl330/blob/main/docs/wiring.md) and [adapter setup](https://github.com/Jdowdy05/openxl330/blob/main/docs/adapters.md).

Install one servo at a time using the [install guide](https://github.com/Jdowdy05/openxl330/blob/main/docs/install.md). This release keeps the ID in the servo’s nonvolatile settings and starts at 1 Mbaud after each boot, unless you save another start-up rate (`openxl330 set-baud --to 115200 --save`; it runs at 9,600 baud to 4 Mbaud). Installing keeps the ID the servo has on its stock firmware, so set a unique ID in Dynamixel Wizard first; afterwards change it over the bus with `openxl330 set-id` (Dynamixel Wizard cannot change the ID of a servo running openxl330).

**Tested on hardware so far (macOS):** the bundled firmware, `fw231-comp2-fast19`, was qualified on two pendulum-loaded XL330-M288 servos with the project's bench tools (that build differs from the bundled one only in its source-ID bytes: see [firmware/README.md](https://github.com/Jdowdy05/openxl330/blob/main/firmware/README.md)). It has not yet run on the six-servo arm, and not yet through openxl330's own commands. That qualification covered:

- installation over fast18, with the start-up state identical to fast18's;
- the single-servo regression checks, grouped reads and a traffic soak with the driver options off, with a worst-case control tick within a few microseconds of fast18's on the same servos (one check, the small torque pulses, cannot be judged with a pendulum attached and failed there on fast18 and fast19 alike);
- a saved start-up rate and the power-on reset reason across real power cycles, with both driver options cleared by a power-up;
- the brake option (a joint's run-on after a duty pulse, coasting against braking) and the driver fault check (counters while holding, braking and driving into a stall at full duty, no false trip), with both on under grouped traffic.

Its predecessor fast18 (release 18) had run on the six-servo XL330-M288 arm above, over a U2D2, installed and checked with the project's bench tools. That covered:

- grouped reads at 1 and 3 Mbaud, and a 4 Mbaud traffic soak with torque off and with the arm holding still;
- a saved start-up rate across a power cycle (57,600 and 9,600 baud), the 1 Mbaud rescue window, and a scan at all seven rates;
- a 256-byte read at 9,600 baud, and the settings-log write-protection report.

openxl330 0.3.0's own commands then ran with release 18 on the same arm and U2D2:

- `scan --all-bauds`, `update` (keeping a saved start-up rate), and `set-id` across power cycles;
- saved, cleared and mixed start-up rates, and runtime switches from 9,600 baud to 4 Mbaud;
- the experimental route to stock and back for one servo with the other five connected, including a stock servo on the bus next to five openxl330 servos at 1 Mbaud (torque off).

Its controller is the one release 17 (`fw231-comp2-fast17`) ran on the same arm, with both a BusLinker and a U2D2. That covered:

- installing from stock with `experimental flash-all`, and going back to stock through Dynamixel Wizard, with the other servos connected;
- 100 Hz motion with grouped reads and writes;
- the raw torque command (teach mode);
- an over-the-bus ID change across a power cycle.

Not yet tested on hardware: fast19 on the six-servo arm and through openxl330's own commands, a real motor-driver cut-out (the driver fault check's fault path), `openxl330 install` from stock with release 18 or 19 (`flash-all` ran the same install steps, from a stock servo at 1 Mbaud), `openxl330 recover` with release 18 or 19, the logging image (`update --variant logging` and the DAQ drain), a bus mixing stock and openxl330 servos with torque on, sensor reacquire after an encoder dropout, armed behaviour between 7 and 8 V, the 65 °C shutoff, and the XL330-M077 images.

## Protections

The firmware turns torque OFF and latches a fault for three protections:

- **Supply voltage** outside 3.5–8.0 V. Above 7.0 V it raises a warning, not a fault. One switch turns off both the warning and the upper trip.
- **Temperature** at 65 °C or above.
- **Current overload** above 1.0 A RMS (I²t, time constant about 2 s).

These defaults apply after every boot, and you can change the limits. There are no travel or speed cut-offs. The other faults are integrity checks, mainly: `sensor` when more than 5 % of encoder or ADC samples in 1 s are bad, `timing` when more than 5 % of control ticks in 1 s miss their deadline, and, only if you turn on the driver fault check (off by default), `driver` when the motor driver holds its fault line low for 25.5 ms. The [API guide](https://github.com/Jdowdy05/openxl330/blob/main/docs/api.md#protections) shows how to read them.

The voltage check acts on a single reading. On a long daisy chain with thin power cables, fast current reversals can briefly push the supply at the far end outside the 3.5–8.0 V window, so keep the power wiring short and thick.

## Documentation

- [Quickstart](https://github.com/Jdowdy05/openxl330/blob/main/docs/quickstart.md), [install](https://github.com/Jdowdy05/openxl330/blob/main/docs/install.md), [wiring](https://github.com/Jdowdy05/openxl330/blob/main/docs/wiring.md) and [adapters](https://github.com/Jdowdy05/openxl330/blob/main/docs/adapters.md)
- [API guide](https://github.com/Jdowdy05/openxl330/blob/main/docs/api.md), [register map](https://github.com/Jdowdy05/openxl330/blob/main/docs/registers.md), [torque estimates and commands](https://github.com/Jdowdy05/openxl330/blob/main/docs/torque.md) and [gripper](https://github.com/Jdowdy05/openxl330/blob/main/docs/gripper.md)
- [Servo models](https://github.com/Jdowdy05/openxl330/blob/main/docs/models.md), [troubleshooting](https://github.com/Jdowdy05/openxl330/blob/main/docs/troubleshooting.md) and [known limitations](https://github.com/Jdowdy05/openxl330/blob/main/docs/limitations.md)
- **Simulating the servo:** [actuator-model/](https://github.com/Jdowdy05/openxl330/blob/main/actuator-model/README.md) has the XL330-M288 actuator model (equations, parameters, MuJoCo files and a Python reference) to copy into your simulator. `pip install openxl330` does not install it.
- [Changelog](https://github.com/Jdowdy05/openxl330/blob/main/CHANGELOG.md), which also lists what each firmware release added

Use `openxl330 version` to check the bundled release and `openxl330 status --ids 1-3 --port /dev/ttyUSB0` to check what the servos are running.

## Using stock Dynamixel software (beta)

`openxl330.compat` lets software written for stock XL330 servos drive openxl330 servos. It translates on the host, so nothing changes in the firmware and nothing is written to a servo's nonvolatile memory. It serves only servos that run the release this openxl330 bundles, so run `openxl330 update` on them after you upgrade openxl330. It provides:

- `StockTable`: the stock control table (names, addresses, units) for any code that uses stock register names;
- a stand-in bus for Hugging Face LeRobot 0.7 (`pip install "openxl330[lerobot]"`);
- the Pollen Robotics Reachy Mini motor-controller API.

It has been tested against simulated servos and LeRobot's own bus class. The layer itself has not run on hardware; only the gains it maps to were checked. See [compatibility with stock Dynamixel software](https://github.com/Jdowdy05/openxl330/blob/main/docs/compat.md).

## Firmware source

The firmware source of the bundled release is in [firmware/](https://github.com/Jdowdy05/openxl330/tree/main/firmware), under the MIT licence, with one Apache-2.0 component. Its [README](https://github.com/Jdowdy05/openxl330/blob/main/firmware/README.md) has the rebuild recipe; each build reproduces the bundled `firmware.bin` byte for byte. The package installs only the bundled, pre-encoded images: the loader's upload encoding is not part of the repository.

## Experimental: flash-all and going back to stock

`openxl330 experimental flash-all` installs on every stock servo of a bus in one run, each keeping its ID. `openxl330 experimental uninstall` hands a servo to ROBOTIS Dynamixel Wizard's Firmware Recovery and restores its stock settings afterwards. Both directions have now run on the six servos of the arm above, with the other servos connected to the bus. See [experimental commands](https://github.com/Jdowdy05/openxl330/blob/main/docs/experimental.md) and [returning to stock firmware](https://github.com/Jdowdy05/openxl330/blob/main/docs/returning-to-stock.md).

## Known limitations

The logging images cannot change IDs (no room for the ID log). A stuck encoder bus needs a power cycle; the bus-clear fix did not fit in flash. The voltage protection trips on a single reading (see Protections). openxl330 itself is a Python library and a command-line tool; the graphical tool is a separate package, openxl-studio (see "Install the Python package" above). See [known limitations](https://github.com/Jdowdy05/openxl330/blob/main/docs/limitations.md).

## Adapters

Use the U2D2’s three-pin TTL port or a compatible BusLinker-type adapter. An adapter that echoes its own requests is refused. FTDI driver latency can dominate read and write times, especially on macOS. On Windows, set the FTDI latency timer from its 16 ms default to 1 ms in Device Manager → Port Settings → Advanced. On macOS, an FTDI adapter such as the U2D2 waits about 16 ms per exchange, which limits a read-and-write loop to about 50 Hz. For 100 Hz or more, use a USB-CDC adapter such as the BusLinker. Linux and Windows: expected to work, not yet hardware-tested; reports welcome. See [adapters](https://github.com/Jdowdy05/openxl330/blob/main/docs/adapters.md) for detection and latency settings.

## Licence and credits

To report a bug or a hardware result, or to contribute, see [CONTRIBUTING](https://github.com/Jdowdy05/openxl330/blob/main/CONTRIBUTING.md); for security issues, see [SECURITY](https://github.com/Jdowdy05/openxl330/blob/main/SECURITY.md).

The library and the bundled openxl330 firmware are licensed under [MIT](https://github.com/Jdowdy05/openxl330/blob/main/LICENSE). The README images include third-party artwork; see [third-party notices](https://github.com/Jdowdy05/openxl330/blob/main/THIRD_PARTY_NOTICES.md). ROBOTIS and DYNAMIXEL are used to identify the hardware and tools this project interoperates with.

The arm model used in our demo is from [arXiv:2611.24554](https://arxiv.org/abs/2611.24554), with thanks to its authors.

Brand assets: the openxl330 logo and wordmark are in [assets/brand/](https://github.com/Jdowdy05/openxl330/tree/main/assets/brand) (`mark.svg`, `mark-512.png`, `icon-512.png`, `favicon-32.png`, `wordmark-on-dark.png`, `wordmark-on-light.png`).

## Notes

\* Stock firmware offers current-based control in mA; openxl330 states gains and torque in N·m using a fixed actuator model, so torque values are estimates (see <a href="https://github.com/Jdowdy05/openxl330/blob/main/docs/torque.md">torque estimates</a>). Torque commands (<code>set_torque()</code>, firmware release 16) are requested output torque through the same model, bounded by the motor's stall torque (full duty) and the configured limit; they are not measured at the horn. Of the feature card's cells, only the lag figure is a head-to-head measurement (one unit, one run, see the <a href="https://github.com/Jdowdy05/openxl330/blob/main/docs/single-servo-tests.md">single-servo tests</a>); stock also supports high baud rates.
