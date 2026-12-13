# Experimental: flash-all and uninstall

> **Experimental.** Both directions have run on real servos (macOS, November and December 2026):
> - `openxl330 experimental flash-all` has installed six-servo arms from stock twice: from V52 at 2 Mbaud on a U2D2 (release 16), and from V53 at 1 Mbaud on a BusLinker (release 17).
> - The route back to stock (`uninstall`, Dynamixel Wizard's Firmware Recovery without a power cycle, then `uninstall-restore`) has run on the same six servos, each one converted with the other five on the bus.
> - With release 18 (openxl330 0.3.0, on a U2D2), one servo of that arm went to stock V53 and back with the other five connected. In between it ran at 1 Mbaud as a stock servo next to five openxl330 servos (torque off).
>
> Neither direction has run yet with release 19 (bundled in 0.4.0); the runs above used releases 16 to 18.
>
> Read the limits below before using them, and please share receipts and reports.

Two commands are covered here:

- `openxl330 experimental flash-all` installs the bundled firmware on every stock XL330-M288 on the bus in one run. Each servo keeps its ID.
- `openxl330 experimental uninstall` and `uninstall-restore` put a servo back on stock firmware through ROBOTIS Dynamixel Wizard's Firmware Recovery.

openxl330 never ships, downloads or reads stock firmware. Dynamixel Wizard installs it.

## Flash every stock servo at once

Give every servo its own ID in Dynamixel Wizard first, as for a [single install](install.md). Factory servos all start at ID 1, and two servos at one ID collide. Then connect them all and run:

```sh
openxl330 experimental flash-all --port /dev/ttyUSB0
```

1. **Scan.** The bus is scanned at the seven rates openxl330 runs at: 57600, 1M, 2M, 3M, 4M, 115200 and 9600 baud (a rate the adapter cannot run is skipped). Only pings are sent.
2. **Refusals.** The run stops before anything is installed if:
   - two servos share an ID (the scan collides);
   - an ID answers at several bauds;
   - a device answers a ping with an error;
   - a servo is not an XL330-M288;
   - a stock version is not proven (V50, V52 and V53 are), unless you pass `--allow-untested`;
   - a stock servo at 57600 would stay on the bus through another servo's loader session, and its version is not V53, the only version tested that way. Update it to the latest stock firmware in Dynamixel Wizard (*Firmware Update*), or pass `--allow-untested`;
   - an openxl330 servo runs at 57600 (a saved start-up rate). No openxl330 servo was tested as a bystander to a loader session, and `--allow-untested` does not cover it: clear its saved rate (`openxl330 save-baud --baud 57600 --ids N --clear`) and power-cycle it, or unplug it.

   Every problem is listed at once.
3. **Plan.** The plan is shown and you confirm once. `--yes` skips the question, and outside a terminal `--yes` is required. Servos already on openxl330 firmware are skipped, at whatever rate they run (a saved start-up rate is kept), and the final scan expects them there. flash-all does not check which release they run, and they may be older than the bundled one. A note at the end names the commands that show their release and update them.
4. **Installs.** The stock servos are installed one at a time in ID order. Each install runs the same steps and checks as `openxl330 install`, with one difference: other stock XL330-M288 servos may stay on the bus, also at 57600 baud. Each of them has its control table bytes 0..119 read before the install and again after it. Its stock settings (0..63) and torque enable (64) must be unchanged. Other RAM differences, such as a hardware error status bit, are reported as warnings.
5. **Stops.** The first failed install stops the run. Its message names the servo, the IDs installed before it, the IDs not started, and the install's own recovery command. A stock servo whose control table changed also stops the run.
6. **Final check.** A final scan checks that every installed servo answers at 1 Mbaud on openxl330 firmware.

A stock servo at 4.5 Mbaud is not seen by the scan.

## Go back to stock firmware

`openxl330 experimental uninstall` and `uninstall-restore` hand a servo to Dynamixel Wizard's Firmware Recovery and then restore its recorded stock settings, without a power cycle. See [returning to stock firmware](returning-to-stock.md) for the steps.

## Evidence and limits

What the bench showed:

- **A stock servo at 57600 baud ignores another servo's loader session.** 57600 is the loader's own baud. During two full sessions, one of them an interrupted upload and its recovery, a stock V53 servo transmitted nothing. Its control table bytes 0..119 were unchanged afterwards. This is why flash-all lets stock servos stay on the bus.
- **The loader entry only reaches its target.** It is addressed to one ID, so the other servos stay in their applications.
- **Firmware Recovery works without a power cycle.** Wizard picked up a servo waiting in its loader three times, each time with the other servo on the bus. An openxl330 servo on the bus at 1 Mbaud only counted framing errors, and a stock servo at 57600 was unchanged.
- **Recovery leaves the calibration alone.** After it, the factory calibration page was byte-identical to the first-install backup. Stock position readings matched openxl330's.
- **Six servos, both directions.** All six servos of one arm went back to stock V53, one at a time, with the other five connected: openxl330 servos and already-converted stock servos, all at 1 Mbaud. `uninstall-restore` wrote back each ID and 1 Mbaud, and each servo's stock position reading matched what openxl330 had read. flash-all (release 17) then reinstalled all six in 96 s.
- **One stock bystander warning.** During the six-servo flash-all above, a stock V53 servo waiting at 1 Mbaud with torque OFF read a different RAM byte 116 (the low byte of Goal Position) after two other servos' installs. flash-all reports it as a warning: `RAM byte(s) [116] read differently after the install`. It is RAM only and the servo's EEPROM was unchanged. That servo was installed next. If a stock servo stays on stock after a flash-all, set its Goal Position before you enable its torque.
- **Release 18, one servo with five bystanders** (U2D2). `uninstall`, Wizard's recovery and `uninstall-restore --stock-baud 1000000` put one servo back on stock V53 at its ID and 1 Mbaud, next to five openxl330 servos at the same rate.
  - Reads and writes reached both kinds of servo with torque off.
  - The stock position reading equalled openxl330's.
  - `flash-all` then reinstalled it in 24 s and skipped the five.
  - Afterwards the loader, the calibration origin, the settings journal ID and the settings-log page all read exactly as before.
  - `uninstall-restore` wrote back one setting that differed from the factory default (return delay 0) along with the ID and baud, and read it back matching.
  - Over the round trip the five bystanders counted about 120,000 UART framing errors (`openxl330 diag`), most likely from Wizard's 57,600 baud recovery traffic, with no fault.

Not covered yet:

- stock servos other than V53 at 57600 staying on the bus as bystanders;
- writing back stock settings a user had changed, beyond the one non-factory return delay written back with release 18 (on the two-servo bench they were factory defaults, so only the ID was written);
- Dynamixel Wizard on Windows or Linux.

## Python

```python
from openxl330 import Bus, experimental

with Bus("/dev/ttyUSB0") as bus:
    result = experimental.flash_all(bus.wire, confirm=lambda plan: True)
```

These calls are also available from Python:

- `experimental.flash_all(wire, confirm=..., release=..., allow_untested=..., records=..., on_progress=..., on_phase=..., should_stop=...)`. `on_progress(servo_id, done_bytes, total_bytes)` and `on_phase(servo_id, phase)` report each install. `should_stop()` is called before each servo's install, never during one: when it returns true the run stops there, reports `cancelled` and the IDs in `not_started`, and still runs the final census;
- `experimental.uninstall_prepare(wire, servo_id=...)`;
- `experimental.uninstall_restore(wire, record=..., baud=...)`;
- `experimental.plan(censuses)`, which shows what flash-all would do with a census.

`confirm` gets the plan before anything is installed. Failures raise `InstallError` with `.step` and `.recovery`, as for the [installer](install.md). The phases are listed in [troubleshooting](troubleshooting.md).
