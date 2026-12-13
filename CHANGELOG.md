# Changelog

## 0.4.0 (2026-12-13, beta)

**Upgrading from 0.3.0: torque numbers are now twice as large. A script with hard-coded gains still runs, with no error, but at half the stiffness.** For example, `configure(3.5, 0.10)` written for 0.3.0 now gives half the stiffness; write `configure(7.0, 0.20)` to get the same behaviour. To keep the same behaviour, double these numbers:

- Kp and Kd: `configure` and `set_gains`, on a servo and on a group, and the command line's `openxl330 configure --kp` and `--kd`;
- torque commands (`set_torque`);
- torque limits and the torque constant, where a script builds the PD configuration itself (`registers.pd_config`'s gain and limit);
- the `Compensation` fields `friction`, `damping`, `inertia_ff`, `inertia_fb` and `boost`;
- the `Model` fields `k_nm_per_v`, `kp_comp`, `kd_comp`, `kp_plain` and `kd_plain`, if a script builds its own `Model`;
- values you pass to the examples: `gripper.py --squeeze`, `--kp` and `--kd`, and `gravity_teach.py --scales` (also `--low`, `--high` and `--step` of its `calibrate` mode). Gravity scales you saved under 0.3.0 now give half the gravity support, so the arm sags when you let go of it: double them, or calibrate again.

These do not change: `friction_load`, `friction_speed`, `boost_s`, `accel_filter_shift`, positions, velocities, currents, duty, temperature and voltage. Everything the library reads back as a torque, a PD gain, the torque constant or the torque limit also reads twice as large. A script that calls `configure()` with no gains needs no change: its defaults moved from 3.5 / 0.10 to 7.0 / 0.20 (3.42 / 0.086 without compensation).

Raw register dictionaries (`pd_config().raw`, `registers.decode_pd_config`, `registers.decode_daq_record`) hold the same words under the same names as in 0.3.0, but for torques and gains the name no longer gives the scale. In N·m units, `kp_q16` and `kd_q16` are Q15 words (divide by `registers.GAIN_Q`), and `gain_q24`, `torque_limit_q24`, `nominal_q24` and `torque_q24` are Q23 words (divide by `registers.TORQUE_Q`). The velocity and angle words are still Q16.

What to do with your servos:

1. **Upgrade openxl330 on every computer that uses the servos.** openxl330 0.3.0 refuses a servo running fast19, because its register map is newer than the ones 0.3.0 knows.
2. **If you use the compat layer (LeRobot, Reachy Mini, `StockTable`), update every servo to fast19 with `openxl330 update` before you run a script.** The compat layer serves only the releases that this openxl330 bundles, and 0.4.0 bundles only fast19. On a servo still running fast18 the script stops with `NotSupported`, and the message names the command. fast19 has not yet run on the six-servo arm or through openxl330's own commands. If you do not want to update the servos yet, stay on openxl330 0.3.0. The stock-unit P and D gains in such a script need no change, because openxl330 converts them.
3. **If you use openxl330's own API or command line, servos on fast18 keep working and need no reinstall.** The words sent to and read from the servo are identical to 0.3.0's for the same behaviour: the numbers are relabelled, not changed on the servo.

In the compat layer, one number does double: `compat.model.M288_TORQUE_PER_AMP_NM`, which turns a stock Goal_Current into a torque command, went from 0.25 to 0.50 N·m/A, so a current goal gives the same firmware command as before.

Why: the old torque constant, 0.0504 N·m/V, was about half the real one. 0.1008 N·m/V lies between the two servos measured with weighed pendulums, 0.094 and 0.119 (see [servo models](docs/models.md#where-the-xl330-m288s-torque-constant-comes-from)).

**Bundled firmware: fast19** (release 19, register map ABI 7, source `75cbf253`), as four images: `fw231-comp2-fast19` (XL330-M288, performance; the default), `-log`, `-m077` and `-m077-log` (XL330-M077, beta). Compared with fast18, fast19 only adds the driver options below. It was qualified on two pendulum-loaded XL330-M288 servos with the project's bench tools (that build differs from the bundled one only in its source-ID bytes: see [firmware/README.md](firmware/README.md)): installation over fast18, the single-servo regression checks, grouped traffic, a saved start-up rate across real power cycles, the brake and the fault check. One of the single-servo checks, the small torque pulses, cannot be judged with a pendulum attached and failed there on fast18 and fast19 alike. fast19 has not yet run on the six-servo arm or through openxl330's own commands. The fast18 images are no longer bundled: `release="fw231-comp2-fast18"` raises `InvalidArgument`, and the CLI's `--release` no longer offers it. openxl330's own API and command line still support servos on fast18 (the compat layer does not, see above), and `update` moves them to fast19. The logging images have no settings log, so installing one drops a saved start-up rate (with a warning) and `update` refuses to drop an ID set with `set-id` unless you pass `--allow-id-change`. In fast19 the logging images are larger and overwrite the settings page, so both settings are gone for good: going back to a performance image does not bring them back. See [install](docs/install.md#performance-and-logging-images).

What's new:

- **Driver options** (release 19, feature `"driver_options"`): `servo.set_driver_options(brake=..., fault_check=...)` and `servo.driver_status()` (a `DriverStatus`). Both options are off by default, held in RAM (off again after every boot), and need torque OFF.
  - **Brake:** with it on, `set_duty(0)` and `set_torque(0, compensate=False)` brake: the driver shorts the motor, which stops a joint sooner than coasting. `set_torque(0)` with compensation does not brake. Torque OFF and every fault still coast. Braking current is not seen by the current reading or the I²t shutoff.
  - **Fault check:** 51 lows in a row (25.5 ms) on the driver's fault line latch a new fault, `driver`, and turn the servo OFF. The fault path has never been triggered on hardware: on the bench the line never stayed low.
  - A servo on an older release raises `NotSupported`, naming the `update` command.
  - See [driver options](docs/api.md#driver-options-release-19).
- **The `studio` extra:** the graphical tool is a separate package, openxl-studio. Once it is on PyPI, `pip install "openxl330[studio]"` installs it together with openxl330. Plain `pip install openxl330` stays without Qt.
- **`actuator-model/`:** the XL330-M288 actuator model (equations, parameters, MuJoCo files and a Python reference) to copy into your simulator. It is in the repository and the source archive, not in the wheel, and openxl330 does not import it. For simulators with a coarser physics step, the Python reference also computes one step of 2, 2.5, 3, 4 or 5 ms for a single joint, with check values. These steps were checked in simulation, on models of legged robots that stand and shift their weight; walking, landing impacts and closed linkages were not tested. A hand holding an object was not accurate enough at any of these rates, so use the 0.5 ms step there.
- **Fixed: `recover` after an openxl330 upgrade.** When the failed run's release is no longer bundled, `recover` now installs the bundled image for the servo model and variant that the failed run's receipt names. Before, it always took the XL330-M288 performance image, also for an XL330-M077 or a servo with a logging image.
- **New: `openxl330 recover --release`** chooses the image, as `install` and `update` do. By default the failed run's record decides. Without a record, `recover` installs the XL330-M288 performance image, so name the release for an XL330-M077 or a logging servo. If the record names a servo model that openxl330 has no image for, `recover` stops before it sends anything, names the record, and tells you to choose with `--release`.
- **Fixed: `recover` warns about a lost start-up rate.** `update` clears a saved start-up rate before it installs and saves it again at the end. When the update failed in between, `recover` finished the install and said nothing about the rate. It now prints a warning that names the rate and, for a performance image, the command that saves it again.
- **Fixed: `recover` and IDs from `set-id`.**
  - When the first `recover` failed as well, the next one did not know the ID that the failed update had recorded. It now does.
  - `recover` writes such an ID only to the servo it belongs to, and only when no other servo answers at it, at any rate that the adapter can run. If another servo uses the ID by now, the recovered one stays at its stock ID, and a warning names the ID, the rate and the command that gives it a free one. Before, both could end at the same ID.
- **Fixed: `recover` ignores an out-of-date failed run.** When a later run has reached the same servo, the old record no longer chooses the image, the ID or the warnings. A record that you name with `--receipt` still counts for the image and the start-up rate.
- **Messages:**
  - Every `openxl330 update` command that openxl330 prints now includes `--beta` for an XL330-M077, which `update` needs. The servo's own model decides, so this also holds for an XL330-M077 that was given the XL330-M288 image by mistake.
  - The messages that a servo cannot save a start-up rate or change its ID now print `openxl330 update ... --variant performance`. Without the option, `update` keeps the logging image on a servo that runs one, and the logging images have neither feature.
  - `flash-all` skips servos that already run openxl330 firmware and does not check which release they run. A note now says so, and names the command that shows the release (`openxl330 scan`) and the `openxl330 update` command that brings them to the bundled one.
  - The CLI's experimental notes now say what the experimental commands were tested on: one six-servo arm with releases 16 to 18, not yet release 19.
  - Messages that name servos say "ID 2" for one servo and "IDs 2, 3" for several (`set-baud`, `save-baud`, the `flash-all` plan).
  - The `flash-all` plan reports stock servos whose firmware version was not tested as one combined problem, not one per servo.
  - The uninstall text tells you to pick the right adapter in Dynamixel Wizard, which may preselect another.
- **Simulator and docs:** the simulator, examples and docs use the new units; `registers.TORQUE_Q` and `GAIN_Q` name the firmware's scales (Q23 torques, Q15 gains).

## 0.3.0 (2026-12-02, beta)

**Bundled firmware: fast18** (release 18, register map ABI 6, source `4aced1d9`), as four images: `fw231-comp2-fast18` (XL330-M288, performance; the default), `-log`, `-m077` and `-m077-log` (XL330-M077, beta). The controller is fast17's. fast18 has run on the six-servo arm over a U2D2 through the project's bench tools (group traffic at 1, 3 and 4 Mbaud, saved rates across a power cycle, the rescue window, the seven-rate scan, a 9,600 baud read, the write-protection report). The fast17 images are no longer bundled: `release="fw231-comp2-fast17"` raises `InvalidArgument`, and the CLI's `--release` no longer offers it. Servos on fast17 stay supported, and `update` moves them to fast18.

This release's openxl330 commands then ran with fast18 on the same arm and U2D2:
- the seven-rate scan;
- `update`, also keeping a saved start-up rate;
- `set-id`, with the new ID kept across power cycles and an `update`;
- saved, cleared and mixed start-up rates, and runtime switches from 9,600 baud to 4 Mbaud;
- `servo.reboot()`;
- the `flash-all` refusal of servos at 57,600 baud;
- the experimental route to stock and back: `uninstall`, Wizard's Firmware Recovery, `uninstall-restore` at 1 Mbaud, a stock servo on the bus next to five fast18 servos at 1 Mbaud (torque off), then `flash-all` from stock with the five connected.

What's new:

- **Seven baud rates** (release 18): 9,600, 57,600, 115,200 baud and 1, 2, 3 and 4 Mbaud. `bus.set_baud()` and `openxl330 set-baud --to` take them all; an older release on the bus limits a switch to 1, 2 and 3 Mbaud (`NotSupported`). `ServoInfo.features` gains `"seven_rates"`.
- **Saved start-up rate** (release 18 performance images, register 1148): `bus.set_baud(bps, save=True)` / `openxl330 set-baud --save`, `servo.save_baud()`, `servo.clear_saved_baud()` and `openxl330 save-baud --ids ... [--clear]`, all OFF only and checked before any write. `servo.baud_settings()` reads it back. `set_baud` reports `saved` and `unsaved`. Feature `"saved_baud"`. After power-up a servo with a saved rate listens at 1 Mbaud for 200 ms, and a ping there keeps it at 1 Mbaud.
- **Settings-log write protection** (release 18, read 1144 byte 7): `servo.settings_log()` reports `log_writable` and `wrp_areas`. `set_id` and saving a rate refuse a protected page before writing.
- **Scans at every rate:** `scan(all_bauds=True)` covers the seven rates and skips one the adapter refuses (`AdapterWarning`). At 9,600 baud, where broadcast-ping replies outlast their slots, a collision falls back to pinging each ID in turn. The installer's checks before the loader starts, `set_id`'s check for the new ID, and `experimental flash-all` cover the seven rates too.
- **`update` keeps a saved rate:** it clears it before the loader starts and saves it again after the verification. Updating to a logging image drops it with a warning (receipt `saved_baud`).
- **`flash-all`** refuses an openxl330 servo parked at 57,600 baud (the loader's rate) in its plan; openxl330 servos at other rates are skipped where they are.
- **`servo.reboot()`** meets a release 18 servo at its start-up rate and moves it back to the bus rate.
- **Wire timing:** reply deadlines include the time on the wire at the current rate, so long replies at 9,600 baud complete.
- **Garbled loader banner:** a U2D2 on macOS once kept only the tail `Yes\r\n` of the loader's banner across the host's switch to 57,600 baud, and the install stopped before the loader's prompt (`recover --loader-fresh` finished it). The installer now accepts a quiet line that ends in that tail within the banner's bound, logs it as `loader_banner_tail` in the wire log, and sends the `#` prompt once. Anything else still stops before any prompt, and a missing `#` echo still stops the install. Experimental uninstall accepts the same banner and still sends nothing to the loader.
- **Docs:** [baud rates and the start-up rate](docs/api.md#baud-rates-and-the-start-up-rate) (with mixed buses), [keep a baud rate after power-off](docs/install.md#keep-a-baud-rate-after-power-off), register 1148, and the settings-page power-cut window next to `set-id` and the saved rate. The [compat](docs/compat.md) Kd floor moved to checked on hardware (release 17, six-servo arm).
- **Repository:** the brand kit (`mark.svg`, `mark-512.png`, `icon-512.png`, `favicon-32.png`, the two wordmarks) moved from `assets/` to `assets/brand/` and is listed in the README; links to the old paths break. A release gate (`tools/release_gate.py`) checks pull requests, pushes to `main` and the distributions before upload.

Typed API additions for GUI front ends (simulator-tested; not yet run on hardware):

- **Protections:** `servo.protections()` returns a `Protections` (current limit A or `None` when off, temperature limit °C, upper voltage V, live RMS current A). `servo.set_protections(current_a=..., temperature_c=..., voltage_max_v=...)` changes the named limits, OFF only.
- **Gear-train compensation:** `servo.compensation()` returns a `Compensation` in SI units. `servo.set_compensation(c)` writes it live, after checking the firmware's bounds. `Compensation.off()` and `servo.default_compensation()` (the image's power-up table, now in `models.Model.comp_default`) give an on/off switch. `configure()` now counts compensation as active only when a term adds torque; filter settings alone no longer pick the compensated default gains.
- **PD configuration:** `servo.pd_config()` returns a `PDConfig` (configured, live gains, torque constant, torque limit, compensation active, token, epoch). `servo.configured()` answers whether `configure()` ran since power-up, in one read.
- **Group variants:** `group.protections()`, `group.compensation()` and `group.pd_config()` read with Sync Reads. `group.set_protections({...})` and `group.set_compensation({...})` check every value first.
- **Data acquisition on the logging images:** `servo.daq(decimation)` and `servo.daq_drain(max_records)` return SI columns plus the firmware's drop counter and ring fill level (`DAQBatch`). `ServoInfo.features` gains `"daq"`.
- **Installer progress:** `install.from_stock`, `update`, `recover` and `set_id` take `on_phase(servo_id, phase)`; its exceptions never stop an install. `experimental.flash_all` takes `on_phase` and `should_stop()`, checked between servos only, and reports `not_started`.
- **Simulator:**
  - `Bus.simulated(n, latency="u2d2" | "buslinker" | seconds)` adds the adapter's per-exchange delay;
  - `stock=[ids]` puts stock V53 servos at 57,600 baud on the bus, for install flows;
  - `variant="logging"` emulates the DAQ ring, overflow included;
  - `bus.port.servo(id).inject(voltage=..., temperature=..., current=...)` trips the protections as the firmware does (current through the I²t filter).
- **Rate lists:** `openxl330.BAUD_RATES` (the seven rates in code order, for `set_baud`) and `openxl330.SCAN_BAUDS` (the order `scan(all_bauds=True)` tries them in).
- **Simulator fidelity:** register 324 writes are checked against the firmware's bounds, and word 9 reads the live compensation torque. M077 images load their own power-up table. fast18 performance images refuse read 1080 and the 32, 48 and 52 B forms of read 1064, and release 17+ performance images refuse the 1064, 1080 and 1084 test writes, as the firmware does.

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
| fast14 | Computes the temperature lookup table from a thermistor (NTC) model |
| fast15 | Records when the watchdog's settings fail to apply at start-up (`last_reset()`: `iwdg_update_timeout`) |
| fast16 | Direct torque command in N·m (`set_torque()`; register map ABI 4) |
| fast17 | Over-the-bus ID change (`openxl330 set-id`), sensor reacquire after an encoder dropout, the 8.0 V upper limit with its warning and switch, the XL330-M077 beta images, and logging images (register map ABI 5) |
| fast18 | Seven baud rates (9,600 baud to 4 Mbaud), a saved start-up rate with a 200 ms rescue window at 1 Mbaud (register 1148), the settings-log write-protection report (register map ABI 6) |
| `fw231-comp2-fast19` (bundled default), `-log`, `-m077`, `-m077-log` | Driver options: the motor-driver brake at zero duty and the driver fault check, both off by default (register 1156; register map ABI 7) |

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
- First installation, update and recovery with one bundled firmware image, `fw231-comp2-fast16` (register map ABI 4). It is fast14 plus a direct torque command, and a diagnostic: `last_reset()` reports `iwdg_update_timeout` when the watchdog's settings fail to apply at start-up. First-time installations preserve the stock nonvolatile ID. Installed servos start at 1 Mbaud.
- A direct torque command in N·m: `set_torque()` and `release_torque()` on servos and groups, compensated or raw, with `control_mode()` to read it back.
- Grouped motion and gain writes with verification by default, opt-in command leases, torque estimates and host-side joint calibration.
- The CLI `install` needs `--stock-id`, asks for confirmation (`--yes` to skip; required without a terminal), and prints a notice and upload progress on stderr. `off` reaches servos on any firmware and has `--all`. `--sim` runs keep their records in a temporary folder.
- Simulator, examples and a maintainer self-test that can run entirely on an in-memory bus.
- Experimental: `openxl330 experimental flash-all` installs on every stock servo of a bus in one run, each keeping its ID; `openxl330 experimental uninstall` and `uninstall-restore` go back to stock firmware through ROBOTIS Dynamixel Wizard's Firmware Recovery. flash-all also ran on a six-servo arm; the route back to stock ran on a two-servo bench only. See `docs/experimental.md`.
- Turning servos OFF goes on after a communication glitch: if the bus state becomes uncertain partway through `Group.disable`, `off_on_exit`, `Servo.disable` or `openxl330 off --ids`, every remaining servo still gets one OFF write (its reply drained without checking), and the error reports them as unconfirmed.
- Stock V53 joins the proven first-install versions. `recover` compares the factory calibration page with the servo's record, not the stock settings journal, which changes after a trip back to stock.
- User documentation, cross-platform CI configuration and local wheel and source distribution builds.
