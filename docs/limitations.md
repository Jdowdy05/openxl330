# Known limitations

These are known gaps in openxl330. The bundled release 19 (fast19) was qualified on two pendulum-loaded servos with the project's bench tools (that build differs from the bundled one only in its source-ID bytes: see [firmware/README.md](../firmware/README.md)). It has not yet run on the six-servo arm or through openxl330's own commands. Its predecessor, fast18, ran on that arm both through the bench tools and with openxl330's own commands; see the README for what was covered. Reports and pull requests are welcome; see [CONTRIBUTING](../CONTRIBUTING.md).

## IDs change over the bus only on release 17 and later

Installing keeps the ID the servo had on its stock firmware, so set a unique ID in ROBOTIS Dynamixel Wizard *before* installing, while the servo still runs stock firmware. Dynamixel Wizard cannot change the ID of a servo running openxl330.

- **Release 17 and later:** `openxl330 set-id` changes the ID over the bus; see [installing](install.md#change-an-id-after-installing).
- **Releases before 17, and the logging images** (no settings log), cannot. `openxl330 update --allow-id-change` only moves a servo back to its stock ID after another tool gave it another one.

## A power cut while saving a setting can lose both settings

The logged ID (`set-id`) and the saved start-up rate (`save-baud`, `set-baud --save`) share one settings page. About once every 250 writes the firmware re-formats it: it erases the page, writes the header, writes the other setting back, then the new record. A power cut in that window, about 35 ms, loses both: the servo then comes up at its stock ID at 1 Mbaud. Keep the power on while you save. If a servo goes missing, `openxl330 scan --all-bauds` finds it.

Related: `update` clears a saved start-up rate before it starts the loader and saves it again at the end. If the update fails in between and `recover` finishes it, the rate is not saved again. `recover` then prints a warning that names the rate and the `set-baud --save` command that saves it again (a logging image cannot save a rate). If the update fails after the new firmware has started and you run `update` again, that second run does not know about the rate and prints no warning. The failed run's receipt records it (`saved_baud`).

An ID from `set-id` can be lost the same way when you run `update` again after such a failure: if the failed install erased the settings page, the servo answers at its stock ID, and the second run prints no warning. Give it its ID back with `openxl330 set-id --port PORT --id STOCK_ID --new-id ID`. The failed run's receipt records the ID (`id_log` in its `device_block` step). `recover` gives the ID back itself, unless another servo uses it by now or the image is a logging one; then it prints a warning with the commands to run.

## Sensor reacquire is not yet checked on hardware

The firmware rejects implausible encoder samples and coasts on its estimator while samples are bad. It latches the `sensor` fault (torque OFF) when more than 5 % of samples in 1 s are bad.

Earlier releases also faulted after a long dropout at high speed, because the position had moved more than the tracker accepted in one update. fast17 reacquires instead: the jump gate and the tracker share a limit, a candidate position needs two agreeing samples, and the estimators restart at the confirmed position. This is verified in the firmware's native tests only, not yet on a servo. If a `sensor` fault still latches, clear it with `clear` once the joint is safe, and please report it.

## A stuck encoder bus needs a power cycle

The magnetic encoder is read over I2C. If a transfer is aborted while the sensor is driving the bus, the sensor can hold the bus low. Every later read then fails and the `sensor` fault latches. Clearing it does not help, because the reads keep failing: only a power cycle recovers.

A bus-clear sequence (clocking SCL until the sensor releases the bus) is designed, but it did not fit in the flash budget (fast19 has about 310 B left on the performance images), and it changes pin handling on the failure path that has not been verified on this board.

Related: a sensor transfer that completes after its time budget counts as a bad sample, because its reading no longer belongs to that control tick. It counts toward the 5 % budget; one such sample on its own never faults.

## The graphical tool is a separate package

openxl330 is a Python library and a command-line tool. The graphical tool is a separate package, openxl-studio. Once it is on PyPI, `pip install "openxl330[studio]"` installs it together with openxl330; plain `pip install openxl330` stays without Qt. Everything in this guide works without it: use the CLI (`openxl330 --help`) and the [examples](../examples/).

## The driver fault check has not seen a real fault

Release 19's driver-fault check (`set_driver_options(fault_check=True)`, fault `driver`) watches the driver's fault line for 51 lows in a row. On the bench the line never stayed low and no driver cut-out was ever triggered, so the fault path has not been exercised on hardware. The brake (`brake=True`) shortens run-on on the bench, but braking current is not seen by the current reading or the I²t shutoff. See [driver options](api.md#driver-options-release-19).

## Hardware coverage

- **Supply voltage:** ROBOTIS rates the XL330 to about 6 V. Release 17 lets the upper limit go to 8.0 V and has no duty cap, so above 6 V the motor sees the full supply at full duty.
- **Model:** the XL330-M288 is supported; the XL330-M077 is a beta with assumed constants. See [servo models](models.md).
- **Qualified so far:** macOS with BusLinker and U2D2 adapters. Release 17 has run on a six-servo XL330-M288 arm: 100 Hz motion, grouped reads and writes, the raw torque command, an over-the-bus ID change, and flash-all and back to stock. Release 18 has run on the same arm over the U2D2, through the project's bench tools (group traffic at 1, 3 and 4 Mbaud, saved start-up rates across a power cycle, the rescue window and the seven-rate scan) and with openxl330 0.3.0's own commands (scan, update, set-id, saved and runtime rates, and one servo's round trip to stock and back with flash-all). Release 19, the bundled one, has run on two pendulum-loaded XL330-M288 servos with the project's bench tools, and not yet on the six-servo arm or through openxl330's own commands. Linux and Windows are expected to work but are not yet hardware-tested.
- **Not yet done:** a physical check of the 65 °C shutoff, sensor reacquire, armed operation between 7 and 8 V, and a bus mixing stock and openxl330 servos with torque on. See the README for the current status.
- **Voltage check on a single reading:** the supply-voltage trip (outside 3.5–8.0 V) acts on one supply reading. On a long daisy chain with thin power cables, fast current reversals can briefly push the supply at the far servos outside that window (a dip or a spike), and they turn OFF with a `voltage` fault. On our arm the firmware did not record which bound tripped. Keep the power wiring short and thick, or feed power closer to the far end of the chain.
- **Experimental:** `flash-all` and the route back to stock firmware. See [experimental commands](experimental.md) and [returning to stock firmware](returning-to-stock.md).
- **Torque estimates:** these are model-based estimates, not measurements. See the [torque guide](torque.md) for their accuracy.
