# Changelog

## 0.2.1 (2026-12-01, beta)

**fast17 has now run on hardware**, on a six-servo XL330-M288 arm (macOS, BusLinker and U2D2):
- 100 Hz motion with grouped reads and writes, at 1 Mbaud;
- the raw torque command (`set_torque(..., compensate=False)`), in a gravity-compensated teach mode;
- an over-the-bus ID change (`set-id`) across a power cycle;
- `experimental flash-all` from stock, and back to stock through Dynamixel Wizard's Firmware Recovery, each servo with the other five connected.

Not yet run on hardware: sensor reacquire, armed operation between 7 and 8 V, the 65 °C shutoff, and the XL330-M077 images. The bundled firmware is unchanged (fast17).

- **README:** results from the six-servo arm against stock firmware lead the page, with the comparison video. The earlier single-servo pendulum results moved to [docs/single-servo-tests.md](docs/single-servo-tests.md). The firmware release table moved here (below). New banner.
- **New example, [gravity_teach.py](examples/gravity_teach.py):** gravity-compensated teach mode from your own robot model, with a per-joint scale calibration. Gear friction holds the arm where it is released.
- **Fixed:** the `experimental flash-all` plan printed `install None` when the default release was used. It now names the release.
- **Docs:**
  - [adapters](docs/adapters.md): on macOS an FTDI adapter such as the U2D2 waits about 16 ms per exchange (about 50 Hz for a read-and-write loop), and pyftdi cannot avoid it without root. Use a USB-CDC adapter such as the BusLinker for 100 Hz or more.
  - [API guide](docs/api.md): how a control loop should handle an occasional missed or corrupted reply, and gravity compensation with the torque command.
  - [experimental](docs/experimental.md) and [returning to stock](docs/returning-to-stock.md): the six-servo evidence, and a stock bystander whose Goal Position RAM byte changed during another servo's install (a warning, RAM only).
  - [known limitations](docs/limitations.md): the supply-voltage trip acts on a single reading, so long chains need short, thick power wiring.

## Firmware releases

What each FW231 release added. `openxl330 version` shows the bundled release, and `openxl330 status` shows what each servo runs.

| FW231 release | Change |
| --- | --- |
| fast10 | Motion block and Fast Sync Read |
| fast11 | Application reboot after a hang and last-reset diagnostics |
| fast12 | Retargeting during a move, release ID and loader CRC readback |
| fast13 | Caches the loader CRC at boot |
| fast14 | Generates the temperature lookup table from a thermistor model with the same table values as fast13 |
| fast15 | Records when the watchdog's settings fail to apply at start-up (`last_reset()`: `iwdg_update_timeout`) |
| fast16 | Direct torque command in N·m (`set_torque()`; register map ABI 4) |
| `fw231-comp2-fast17` (bundled default), `-log`, `-m077`, `-m077-log` | Over-the-bus ID change (`openxl330 set-id`), sensor reacquire after an encoder dropout, the 8.0 V upper limit with its warning and switch, the XL330-M077 beta images, and logging images (register map ABI 5) |

## 0.2.0 (2026-11-24, beta)

**Not yet run on hardware.**
- The fast17 firmware this release bundles has not run on a servo yet. Its new features (the ID change over the bus, sensor reacquire, the voltage warning and switch) are verified in simulation and in the firmware's native tests only.
- The XL330-M077 is a beta, with constants estimated from its gear ratio, not measured.
- The hardware evidence listed for 0.1.0 applies to fast16.

- **Bundled firmware: fast17** (release 17, register map ABI 5), as four images:
  - `fw231-comp2-fast17` (XL330-M288, performance; the default), `fw231-comp2-fast17-log` (XL330-M288, logging);
  - `fw231-comp2-fast17-m077` and `fw231-comp2-fast17-m077-log` (XL330-M077, beta).
  - The installer picks by the servo's model and `--variant` (`performance` or `logging`; `images.release_for()`). `update` keeps the variant a servo runs, and `recover` reinstalls the failed run's image.
  - New in the firmware: the ID log (performance images), sensor reacquire after an encoder dropout, the 8.0 V upper limit with its warning and switch, and the XL330-M077 images. The logging images add the 2 kHz data-acquisition drain and extra counters, and have no ID log.
  - fast16 is no longer bundled. Servos on older releases show an update in `status`.

- **Change an ID over the bus** (release 17+, register 1144):
  - `Servo.set_id()` and `openxl330 set-id`. The servo must be OFF and the new ID free; nothing is sent until the checks pass.
  - The change is a recorded run with a receipt. The host calibration entry moves with the servo, and older handles for either ID refuse further use.
  - `update()` keeps an ID set this way when the new release can (re-applying it if the install erased the log). An older release needs `--allow-id-change`.
- **XL330-M077 beta:**
  - `openxl330.models` holds the per-model constants.
  - The XL330-M077 is accepted only with `--beta` / `allow_beta=True`, and only with an image built for it.
  - The bus refuses an image built for the other model. `ServoInfo.beta` marks a beta model.
  - The PD configuration uses each model's torque constant and default gains. XL330-M288 bytes are unchanged.
- **Upper-voltage protection (release 17):**
  - The upper limit can be set up to 8.0 V, and that is its default.
  - Above 7.0 V the servo raises a non-latching warning, `Status.warnings` `'supply_high'`; it clears at 6.8 V. The CLI `status` shows it.
  - `servo.voltage_protection = False` and `group.set_voltage_protection()` turn off both the warning and the upper trip; it is back on at every boot.
- **Compatibility with stock Dynamixel software (beta):** `openxl330.compat`, a host-side translation layer.
  - `StockTable` presents the stock XL330 control table. It respects each servo's EEPROM Homing_Offset and Drive_Mode, which the firmware already applies.
  - A stand-in for LeRobot 0.7's motor bus (`openxl330[lerobot]`).
  - The Reachy Mini motor-controller API, with the upper-voltage protection switch.
  - It serves only the bundled releases. Tested in simulation and against LeRobot's real bus class, not yet on hardware. See [compatibility](docs/compat.md).
- **Register map ABI 5** (release 17) is recognised. Registers that exist only in the logging images are marked in the [register reference](docs/registers.md). See [servo models](docs/models.md).

## 0.1.0 (2026-11-23, beta)

The first public release is a beta. Before release, a six-servo arm was installed from stock with `experimental flash-all`, the torque command was checked, and a 600 s loaded run passed. The README lists what has been qualified on hardware.

- Python API and CLI for XL330-M288 servos running FW231, with multi-servo motion, telemetry and diagnostics.
- First installation, update and recovery with one bundled firmware image, `fw231-comp2-fast16` (register map ABI 4). It is fast14 plus a direct torque command, and a diagnostic: `last_reset()` reports `iwdg_update_timeout` when the watchdog's settings fail to apply at start-up. As in fast14, the temperature lookup table is generated from a thermistor model and matches the values in fast13. First-time installations preserve the stock nonvolatile ID. Installed servos start at 1 Mbaud.
- A direct torque command in N·m: `set_torque()` and `release_torque()` on servos and groups, compensated or raw, with `control_mode()` to read it back.
- Grouped motion and gain writes with verification by default, opt-in command leases, torque estimates and host-side joint calibration.
- The CLI `install` needs `--stock-id`, asks for confirmation (`--yes` to skip; required without a terminal), and prints a notice and upload progress on stderr. `off` reaches servos on any firmware and has `--all`. `--sim` runs keep their records in a temporary folder.
- Simulator, examples and a maintainer self-test that can run entirely on an in-memory bus.
- Experimental: `openxl330 experimental flash-all` installs on every stock servo of a bus in one run, each keeping its ID; `openxl330 experimental uninstall` and `uninstall-restore` go back to stock firmware through ROBOTIS Dynamixel Wizard's Firmware Recovery. Tested on one two-servo bench only; see `docs/experimental.md`.
- Turning servos OFF goes on after a communication glitch: if the bus state becomes uncertain partway through `Group.disable`, `off_on_exit`, `Servo.disable` or `openxl330 off --ids`, every remaining servo still gets one OFF write (its reply drained without checking), and the error reports them as unconfirmed.
- Stock V53 joins the proven first-install versions. `recover` compares the factory calibration page with the servo's record, not the stock settings journal, which changes after a trip back to stock.
- User documentation, cross-platform CI configuration and local wheel and source distribution builds.
