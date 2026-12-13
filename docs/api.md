# Python API

## Bus and discovery

| Call | Result |
| --- | --- |
| `Bus(port, baud=1000000, calibration=None, log=False)` | Opens a named half-duplex adapter or uses a serial-like object. |
| `Bus.simulated(n=3, calibration=None, latency=None)` | In-memory bus with IDs 1 through `n`. `latency="u2d2"` (about 16 ms per exchange, the macOS FTDI latency timer), `"buslinker"` (about 1.5 ms) or a number of seconds makes every exchange that gets a reply take that long in wall time, plus the wire time at the current baud. The default answers at once. `variant="logging"` runs the bundled logging image, with the DAQ ring. IDs listed in `stock=[...]` run ROBOTIS stock firmware instead (XL330-M288 V53 at 57,600 baud), for trying `install.from_stock` and `experimental.flash_all`. `bus.port.servo(id).inject(voltage=..., temperature=..., current=...)` simulates a supply voltage, a temperature or a motor current, and the firmware's protections then trip as on hardware (the current through the I²t filter: 1.5 A against the 1.0 A limit trips after about 1.2 s). |
| `Bus.ports()` | Available serial device names. |
| `bus.scan(all_bauds=False)` | A list of `ServoInfo` records. `all_bauds=True` also probes the other rates openxl330 runs at (2, 3 and 4 Mbaud, 57,600, 115,200 and 9,600 baud) and restores the host rate. A rate the adapter refuses is skipped with an `AdapterWarning`. |
| `bus.servo_info(id)` | Identity, baud and supported features (`set_id` on release 17+; `seven_rates` on release 18+; `saved_baud` on the release 18+ performance images; `driver_options` on release 19+), including identity for unsupported firmware without decoding its telemetry. `beta` is `True` for a beta model; see [servo models](models.md). |
| `bus.servo(id)` / `bus.group(ids, off_on_exit=False)` | A supported servo or an ordered group of supported servos. |
| `bus.set_baud(bps, ids=None, *, save=False)` | A fleet rate change report with `baud`, `previous`, `confirmed`, `missing`, `saved` and `unsaved`. All supported source servos hear the broadcast. `ids` selects the confirmations to report (and, with `save=True`, the servos that save the rate). See [baud rates and the start-up rate](#baud-rates-and-the-start-up-rate). |

A `Bus` context manager closes the connection on exit. Torque state remains as it was. Use `Group` with `off_on_exit=True` when you want it to attempt torque OFF. If the block also raised, any failure to turn torque off is available as `exc.off_on_exit_error`. Support the load and verify the result after a communication failure.

If closing a bus also fails while handling an error, the original error is raised with the close failure in `exc.close_error`.

Serialize requests on each `Bus`. Independent adapters can use separate `Bus` instances.

Existing `Servo` and `Group` handles recheck advertised device identity after a reset, rescan, or baud change. Obtain fresh handles if an identity has changed. Probes cannot distinguish a replacement that reports the same ID and identical metadata.

A clean missing reply raises `NoReply`. For group reads, `.partial` and `.missing` describe what came back. A Fast Sync Read with a missing segment also drops later segments. Unexpected or corrupt traffic raises `BusUncertain` and blocks further transmissions. Inspect the wiring and IDs before reopening or calling `bus.reset()` on the quiet line. When an installer may have left a servo in the loader, use the printed recovery instructions. See [troubleshooting](troubleshooting.md).

## Servo control and telemetry

| Call | Use |
| --- | --- |
| `servo.configure(kp=None, kd=None)` | Load PD gains while torque is OFF, once after each boot. Omitted gains are chosen according to whether compensation is loaded. Returns `kp`, `kd` and `comp`. |
| `servo.enable()` | Arm the configured servo with a hold target sampled during the operation. Keep the shaft still until arming finishes. |
| `servo.move(position, duration=0, profile="quintic", units="rad", verify=True)` | Position target in radians by default. Use `units="deg"` for degrees. Time is in seconds. A zero duration is a step. Profiles are `"quintic"` and `"linear"`. |
| `servo.set_gains(kp, kd)` | Update live proportional and derivative gains on a configured servo. |
| `servo.pd_config()` | The PD configuration as the servo holds it, as a `PDConfig`: `configured` (since power-up), the live `kp` and `kd`, `torque_constant` (N·m/V), `torque_limit` (N·m), `compensation` (whether the gear-train compensation is active), and the config `token` and `epoch`. |
| `servo.configured()` | `True` once `configure()` has run since this power-up (one read; `pd_config().configured` reads one register more). The firmware forgets its PD configuration at every power-up and reboot. |
| `servo.compensation()` / `servo.set_compensation(c)` / `servo.default_compensation()` | Read or write the gear-train compensation as a `Compensation` in SI units; see [gear-train compensation](#gear-train-compensation). |
| `servo.set_duty(duty)` / `servo.release_duty()` | Set open-loop duty from −1 to 1 while enabled. Release duty before requesting position tracking. |
| `servo.set_torque(nm, compensate=True, verify=True)` / `servo.release_torque()` | Command output torque in N·m directly, instead of a position, while enabled (release 16+). `release_torque()` returns to position control, holding where the joint is. See [torque command](#torque-command). |
| `servo.control_mode()` | What drives the motor now (`"position"`, `"duty"`, `"torque"` or `"raw_torque"`), the requested torque in N·m after the configured limit, the applied duty, and the controller's `saturated` (more than full duty asked for) and `limited` (the configured limit clipped the request) flags. |
| `servo.disable()` | Turn torque OFF. A loaded joint may fall. |
| `servo.state()` / `servo.position` | Motion state or position alone. |
| `servo.status()` | Enabled and ready flags, named and raw fault bits, warnings (release 17: `'supply_high'`, `'voltage_protection_off'`), voltage, temperature, position and worst tick time. |
| `servo.diagnostics()` | Bus counters, release, reply timing and last reset when available. Use `reply_timing()` or `last_reset()` for one item. |
| `servo.led = True` / `servo.clear_faults()` / `servo.reboot()` | Set the LED, clear faults while torque is OFF, or restart the application with torque OFF. |
| `servo.set_id(new_id, *, records=None)` | Change the servo's ID over the bus (release 17+), and return a `Servo` for the new ID. See [changing an ID](#changing-an-id). |
| `servo.save_baud()` / `servo.clear_saved_baud()` / `servo.baud_settings()` | Keep the rate the servo runs at now as its start-up rate, drop it, or read it (release 18 performance images). See [baud rates and the start-up rate](#baud-rates-and-the-start-up-rate). |
| `servo.settings_log()` | The settings-log page (release 17+): logged ID, records used and free, and from release 18 whether the page is write-protected (`log_writable`, `wrp_areas`). |

`servo.reboot()` verifies that the application returns and brings it back to the bus rate. Release 18 comes back at its start-up rate (saved, else its device block's, else 1 Mbaud) once its 200 ms window at 1 Mbaud closes, and is met there; older releases are met at 1 Mbaud. It checks first that the servo's ID is free at the rate where it comes back.

Proportional gain is in N·m/rad and derivative gain in N·m·s/rad. Supported gain inputs are `0 <= kp <= 100` and `0 <= kd <= 4`. Supplying a value in range does not establish stability on a particular load.

The bundled image loads gear-train compensation at every boot, and `configure()` then reports `comp` as true. On top of the PD torque, it adds:

- **gear friction:** a constant term plus one proportional to the transmitted torque, `c0 + c1·|τ|` (about 8 mN·m and 0.31), faded in below 0.05 rad/s;
- **viscous loss and back-EMF:** about 0.043 N·m·s/rad, reduced at high duty;
- **rotor inertia:** feedforward from the planned acceleration, plus feedback that switches off below 0.3 rad/s.

The image loads these settings at power-up, and register 324 reads them back ([register map](registers.md)).

### Gear-train compensation

`servo.compensation()` returns a `Compensation` with the register 324 settings in SI units:

| Field | Unit | Range | What it adds |
| --- | --- | --- | --- |
| `friction` | N·m | 0–0.2 | Coulomb friction, signed by the velocity |
| `friction_load` | — | 0–1 | extra friction per N·m of load torque |
| `friction_speed` | rad/s | 0.01–5 when either friction term is used | the velocity over which friction fades in |
| `damping` | N·m·s/rad | 0–0.1 | viscous loss and back-EMF |
| `inertia_ff` | kg·m² | 0–0.02 | × the planned acceleration of a move |
| `inertia_fb` | kg·m² | 0–0.01 | rotor-inertia cancellation × the estimated acceleration |
| `boost`, `boost_s` | N·m, s | 0–0.6, 0–0.02 | a torque kick after a direction change |
| `accel_filter_shift`, `fast_accel` | —, bool | 0–7 | how that acceleration is filtered, and whether it comes from the fast tracker |

`torque` is the compensation torque added at the last control tick (N·m). It is read only: `set_compensation()` and `==` ignore it. `active` is true when any term adds torque; the filter settings alone add nothing.

```python
from dataclasses import replace
from openxl330 import Compensation

c = servo.compensation()
servo.set_compensation(replace(c, inertia_fb=0.0))      # one term off, applied from the next control tick
servo.set_compensation(Compensation.off())              # all off
servo.set_compensation(servo.default_compensation())    # the power-up table for this servo's model again
```

`set_compensation()` checks every field against the firmware's bounds before anything is sent (`InvalidArgument`). It works while torque is on and lasts until the next boot. `configure()` picks its default gains by whether compensation is active, so configure again (while OFF) after switching it. The default 7.0 / 0.20 gains are tuned with compensation on. On the bench, those gains buzzed at hold (about 30 Hz) on a servo with its compensation zeroed. With compensation off, use the plain defaults (`configure()` picks them) or your own.

The comp images also load a duty-dependent back-EMF reduction and a near-stop gate for the inertia feedback. The released images can't read or change those two.

`State` reports calibrated position (rad), velocity (rad/s), estimated `torque_motor` and `torque_out` (N·m), current (A) and duty (fraction). `State.raw` retains fields in firmware units and uses the hardware coordinate direction. [Torque estimation guidance](torque.md)

## Protections

The firmware turns torque OFF and latches a fault for three protections. The other faults are integrity checks, mainly: `sensor` when more than 5 % of encoder or ADC samples in 1 s are bad, `timing` when more than 5 % of control ticks in 1 s miss their deadline, and, only if you turn on the [driver fault check](#driver-options-release-19) (off by default), `driver` when the motor driver holds its fault line low for 25.5 ms ([fault names](troubleshooting.md#fault-names)). The limits below are the defaults after every boot; you can change the upper voltage, temperature and current limits until the next boot (see below), and a current limit of 0 turns the overload protection off. There are no travel or speed trips, and no communication timeout unless you enable the opt-in [command lease](#command-lease).

| Condition | Default | Fault name |
| --- | --- | --- |
| Supply voltage below 3.5 V or above the upper limit | upper limit 8.0 V (also its maximum) | `voltage` |
| Temperature at or above the limit | 65 °C | `temperature` |
| Current overload: RMS current above the limit (I²t, first-order filter with a time constant of about 2 s, so short bursts do not trip) | 1.0 A | `current` |

The defaults apply after every boot. `servo.protections()` returns them as a `Protections`: `current_a` (`None` when the current protection is off), `temperature_c`, `voltage_max_v`, and the live filtered RMS current `current_rms_a`.

```python
from openxl330 import Bus

with Bus.simulated(1) as bus:
    p = bus.servo(1).protections()
    print(f"{p.current_a} A RMS, {p.temperature_c} °C, {p.voltage_max_v} V, now {p.current_rms_a} A RMS")
```

`servo.set_protections(current_a=..., temperature_c=..., voltage_max_v=...)` changes the limits you name until the next boot, and leaves the others as they are. `current_a=None` turns the current protection off. Temperatures are whole degrees from 20 to 100 °C. The upper voltage is 5.0–8.0 V in 0.1 V steps (7.0 V at most before release 17). It is accepted only while torque is OFF. The lower voltage limit of 3.5 V is fixed.

Raw access is register 848: four little-endian 32-bit words, the current limit (mA, 0 = off), the temperature limit (°C), the upper voltage limit (0.1 V units) and the live RMS current (mA). A 12-byte write of the first three changes the limits. A tripped protection shows in `status()` faults; see [troubleshooting](troubleshooting.md#fault-names).

### Upper-voltage protection switch (release 17)

The upper limit can be set up to 8.0 V, and that is also its default. While the supply is above 7.0 V the servo also raises a warning. The warning is not a fault: torque stays on and nothing latches. It appears in `status().warnings` as `'supply_high'`, and clears once the supply is back at or below 6.8 V.

One switch turns off both the warning and the upper-voltage trip:

```python
servo.voltage_protection = False           # no upper trip, no warning; status().warnings shows 'voltage_protection_off'
group.set_voltage_protection(True)         # back on (also after every boot)
```

- **What stays on:** the 3.5 V lower limit, temperature and current protections.
- **When it applies:** it can be set at any time, also while torque is on, and it is back on after every boot. Raw access is register 1152 (1 byte: 1 on, 0 off).
- **Hardware rating:** ROBOTIS rates the XL330 to about 6 V, and openxl330 has no duty cap. Above that, the motor sees the full supply at full duty.

After a current trip, wait about 2 s, or reduce the load, before arming again. Clearing the fault does not reset the I²t filter, which decays with its own time constant of about 2 s. A servo armed straight away under the same load trips again almost at once.

## Groups

- `group.read(fast=True)` returns a dictionary keyed by ID using one Fast Sync Read. Use `fast=False` for standard Sync Read. `group.status()` is one Sync Read of the status blocks. `group.diagnostics()` gathers the diagnostic records by ID.
- `group.protections()`, `group.compensation()` and `group.pd_config()` return the typed records by ID, each from one Sync Read (two for `pd_config()`). `group.set_protections({id: {"temperature_c": 60}, ...})` checks every value and that every named member is OFF before writing any of them. `group.set_compensation({id: Compensation, ...})` checks every value first. Both write each member with an acknowledged write.
- `group.configure(kp=None, kd=None)` requires every member to be OFF. `group.enable()` checks readiness and configuration before arming members in order. A runtime error can leave only part of the group enabled. Inspect `enabled_ids`, `already_enabled_ids` and `unconfirmed_ids` on errors from the arming loop.
- `group.move({id: position, ...}, duration=..., profile=..., units=...)` sends all named targets in one Sync Write. By default it checks enabled state and reads back stored position and duration. Position readback alone does not confirm tracking. The readback has no profile identifier or sequence for distinguishing identical writes.
- `group.set_torque({id: nm, ...} or nm, compensate=True, verify=True)` commands torque on the named members, or on every member for a single number, in one Sync Write. With `verify=True`, every named member must be enabled, and each member's mode is read back. `verify=False` sends the Sync Write alone, for torque loops. `group.release_torque()` returns them all to position control, and `group.control_modes()` reads every member's mode in one Sync Read.
- `group.set_gains({id: (kp, kd), ...}, verify=True)` writes gains together and checks readback. For high-rate applications, explicit `verify=False` skips readback for moves and gain commands. Unverified moves can also set `settle_s` to adjust the default 2 ms wait in addition to the estimated transmission time. Qualify shorter waits on the adapter and fleet before using them for control.
- **Control loops on a busy bus:** a group read can occasionally miss one reply (`NoReply`) or see a corrupted one (`BusUncertain`). Skip that sample and carry on. After `BusUncertain`, call `bus.reset()` before the next request. Stop, or release torque, after several misses in a row rather than on the first one. In a torque loop, release to position hold (`release_torque()`) rather than turning torque OFF, so a loaded arm does not drop.
- `group.disable()` attempts every reachable member after clean missing replies and refusals. If the wire state becomes uncertain, every member not yet confirmed still gets one OFF write (its reply is drained, not checked) and `BusUncertain` is raised with `emergency_off_ids`; that OFF is unconfirmed, so support the joints and check them on a new connection. Failures carry `confirmed_off_ids`, `unconfirmed_ids` and `off_failures`. `group.identify(id)` lights only the selected member.

## Torque command

From release 16 (register map ABI 4), `set_torque(nm)` commands torque directly instead of a position. `nm` is output torque at the horn in N·m, signed in the joint's calibrated direction.

- **`compensate=True` (default):** the torque goes through the [gear-train compensation](#servo-control-and-telemetry) (friction, back-EMF, rotor inertia), like the PD's own output.
- **`compensate=False`:** commands motor torque referred to the output, with no compensation: duty = torque / (K × supply voltage).

It takes effect at the next 2 kHz control tick, so within 0.5 ms.

- **What leaves torque mode:** `release_torque()`, `set_duty()`, `disable()` and any fault. After `release_torque()`, the PD holds where the joint is.
- **Limits:** the 4 N·m torque limit that `configure()` writes and full duty bound the command. The voltage, temperature and current protections and an opt-in [command lease](#command-lease) apply as always.
- **While torque mode is active:**
  - `move()` is refused with error 7;
  - an accepted torque command renews a running lease;
  - an expired `"hold"` lease leaves torque mode and refuses further torque commands until `enable()`.
- **Only while enabled:** by default (`verify=True`) this library refuses `set_torque()` while the servo is OFF, as it does for `set_duty()`. The firmware keeps a torque written to its register while OFF (by `verify=False`, raw register access or another program) and would apply it at the next ARM. `enable()` clears any such command, and any open-loop duty, before arming.
- **Torque loops:** `verify=False` skips the enabled check and sends the write alone, one bus transaction per update, like `move(verify=False)`. On a group it also skips the mode readback. Use `control_mode()` or `control_modes()` now and then to confirm.

The commanded torque is a request passed through the actuator model, not a measurement at the horn. The model's friction, back-EMF and inertia constants were fitted on a bench servo, so expect differences on yours (see [torque estimates](torque.md)).

**Gravity compensation:** with `compensate=False`, a command of each joint's gravity torque lets the arm carry its own weight, and gear friction holds it wherever it is released. The [teach-mode example](../examples/gravity_teach.py) computes the gravity torque from a robot model at 100 Hz and calibrates a per-joint scale. Real and model gravity torques differ (0.80–1.38 of the URDF's on our arm), so calibrate before using the full model torque.

**A light joint in compensated torque mode is almost frictionless.** The compensation adds friction torque in the direction of motion (about 8 mN·m plus 0.31 × the command), and cancels part of the rotor's inertia. So even a small torque keeps accelerating a light joint, and an opposing command smaller than that friction share barely brakes it. On hardware, an XL330 gripper reached 5–6 rad/s within 0.15 s at 0.04 N·m (0.02 in the units before 0.4.0). With 0.02 N·m, a following −0.02 N·m pulse did not stop it before it had travelled 30°. Start with short pulses. To stop a joint, use `release_torque()` (position hold); use `compensate=False` when you want friction to damp the motion.

The default limit of 4 N·m is far above what the motor can deliver at full duty: a few tenths of a N·m at 5 V. In practice, duty saturation bounds the torque, so a request beyond the stall torque delivers about the stall torque. `control_mode()` reports `saturated` when a request needs more than full duty, and `limited` when the configured limit clipped it. `configure()` always writes this 4 N·m limit; clip the request in your own code if you need a lower one.

```python
servo.set_torque(0.04)      # 40 mN·m at the horn, in the joint's + direction
servo.set_torque(-0.04)     # reverse
servo.release_torque()      # back to position control, holding here
```

## Data acquisition (logging images)

The logging images (`--variant logging`, see [performance and logging images](install.md#performance-and-logging-images)) keep a 32-record ring of control-loop samples. It records whether torque is on or off. `servo.info.features` contains `"daq"` on them, and the calls below raise `NotSupported`, with the update command, on a performance image.

- `servo.daq(decimation=None)` returns `decimation`, `rate_hz`, `ring_records` (32) and `records_per_read` (12). With a `decimation` of 1 to 4, it first sets a record every 1–4 control ticks (2000, 1000, 667 or 500 Hz; 4 after every boot) and empties the ring. That write needs torque OFF.
- `servo.daq_drain(max_records=12, *, counters=True)` drains up to `max_records`, oldest first, in reads of up to 12 records, and returns a `DAQBatch`:
  - `columns`: one list per field, with SI units, signed in the joint's calibrated direction:

    | Column | Unit | Meaning |
    | --- | --- | --- |
    | `t` | s | the tick's microsecond clock; wraps every 4294.97 s |
    | `position` | rad | calibrated position |
    | `reference`, `reference_velocity` | rad, rad/s | what the PD tracks (the position while OFF or in duty or torque mode) |
    | `velocity`, `acceleration` | rad/s, rad/s² | the firmware's estimates |
    | `torque` | N·m | the requested output torque, after the configured limit |
    | `duty_command`, `duty` | −1..1 | the planned and the applied duty |
    | `flags` | bits | 2 saturated, 8 limited, 0x4000 encoder coast, 0x8000 a fault was latched ([`registers.decode_daq_record`](registers.md)) |

  - `drops`: records the full ring could not take since the last arming or boot. Arming zeroes it; a decimation write does not.
  - `queued`: records still waiting after this drain.

  `counters=False` skips the read that fetches `drops` and `queued`, so a default drain is one bus transaction.

A full ring drops new records and counts them; it never faults the servo. Drain at least every 64 ms at 500 Hz, or every 16 ms at 2 kHz. Over a U2D2 on macOS (about 16 ms per exchange), 2 kHz drops records.

```python
with Bus.simulated(1, variant="logging") as bus:   # the simulated ring overflows like the firmware's
    servo = bus.servo(1)
    servo.daq(2)                                   # 1 kHz, while OFF
    batch = servo.daq_drain(32)
    print(len(batch), batch.drops, batch.queued)
```

## Command lease

The command lease is off after boot. Enable it with `servo.lease(timeout, action="off")` or `group.lease(timeout, action="off")`. Timeout is in seconds, up to 60. Send `heartbeat()` well within the timeout. Reads and plain broadcast writes do not renew the lease. Use `lease_status()` to inspect state and expirations.

On expiry, `action="off"` releases torque. With `action="hold"` the servo holds and refuses new motion commands until `enable()` re-arms it. Set `timeout=0` to disable the lease.

## Joint calibration

With default calibration, zero radians is encoder count 2048 and one turn is 4096 counts. Positions are continuous across turns within the servo’s target range. Calibrate with torque OFF and the mechanism supported.

```python
from openxl330 import Bus

with Bus.simulated(3) as bus:
    servo = bus.servo(1)
    joint = servo.calibrate(zero="here", direction=-1)
    print(joint.zero_counts, joint.direction)
```

`servo.calibrate` accepts `zero="here"` or a count. A direction of `-1` reverses the sign of position changes and the motion quantities reported by the host. Omit fields you want to keep. For a group, use `group.calibrate(zeros="here", directions={1: -1})` or pass a dictionary of individual zero values.

`Calibration.move(old, new)` moves an entry after an ID change; `Servo.set_id` does it for you.

A physical `Bus` reads `~/.openxl330/calibration.json` by default, or uses the directory from `OPENXL330_HOME`. Pass a path or a `Calibration` instance explicitly for separate host profiles. The simulated bus uses in-memory calibration by default. Joint calibration never writes the servo’s own calibration region.

## Changing an ID

Servos running an openxl330 release 17+ performance image can change their ID over the bus (the logging images have no settings log). The servo keeps the new ID in its settings log, so it survives power cycles. The loader and the servo's calibration are never written.

```python
new = bus.servo(2).set_id(6)    # the servo must be OFF, and ID 6 free on the bus
```

- **Checks first.** Nothing is sent until these pass:
  - the servo runs release 17+ (`NotSupported`, with the `update` command);
  - it is OFF (`Refused`);
  - the new ID is 0..252 and differs (`InvalidArgument`);
  - no servo answers at the new ID, at the bus rate or any of the seven rates (`Refused`, naming it and the rate);
  - the settings-log page is not write-protected (`Refused`, release 18 reports it);
  - the host calibration has no entry for the new ID (`Refused`: reset it first).
- **Recorded run.** The change is recorded like an install: a receipt and a history line under the records folder. `openxl330.install.set_id(wire, servo_id=..., new_id=...)` is the same run without the host calibration step.
- **Calibration and handles.** The host calibration entry moves to the new ID. Every `Servo` or `Group` handle made before the change, for either ID, refuses further use: get new handles.
- **Lost reply.** If the reply is lost, the error names both IDs and the scan command. The servo answers at one of them. `install.finished_set_id(wire, servo_id=OLD, new_id=NEW)` returns the failed run's receipt when the servo now at NEW is provably the same servo (old ID silent, NEW logged, same calibration fingerprint); then `bus.calibration.move(OLD, NEW)` finishes the host side. The CLI's re-run does both.
- **Updates.** A reinstall may erase the ID log. `install.update()` puts the ID back when the new release has an ID log. A release without one is refused unless `allow_id_change=True`, because the servo would move to its stock ID.
- **Keep the power on.** Each change appends a record to the settings-log page. About once every 250 writes the page is full, and the firmware re-formats it: erase, header, the other saved setting written back, then the new record (about 35 ms). A power cut in that window loses both the logged ID and any saved start-up rate: the servo then answers at its stock ID, at 1 Mbaud. Do not cut power during `set_id`, `save_baud` or `set_baud(save=True)`.

## Driver options (release 19)

Release 19 (ABI 7, feature `'driver_options'`) adds two options for the motor driver, both off by default and RAM only (off again after every boot):

```python
status = servo.set_driver_options(brake=True, fault_check=True)   # torque OFF only; returns a DriverStatus
print(status.brake, status.fault_check, status.checked, status.lows, status.run, status.run_max)
servo.driver_status()                                              # read the options and counters again
```

- **Brake.** With `brake=True`, `set_duty(0)` (register 260) and `set_torque(0, compensate=False)` (268) brake: the driver shorts the motor through both low sides. The PD brakes only when its output rounds to zero duty. `set_torque(0)` with compensation (264) does **not** brake: a loaded joint falls faster than with torque OFF. Torque OFF and every fault still coast. Braking current bypasses the current sense, so the current reading and the I²t shutoff do not see it.
- **Fault check.** With `fault_check=True`, 51 lows in a row (25.5 ms) on the driver's fault line latch the fault `driver` and turn the servo OFF; `clear_faults()` clears it. A real driver cut-out has not been seen on hardware, so this path is untested against a real fault.
- **Rules.** `set_driver_options` sets both options (an argument left out is off), zeroes the counters, needs the servo OFF (`Refused`, nothing written) and accepts only `bool` values. Before release 19 it and `driver_status()` raise `NotSupported`, naming the `update` command. Raw access is register 1156: a 1-byte write (bit 0 brake, bit 1 fault check) and a 16-byte read; see the [register map](registers.md).
- **Simulator.** `Bus.simulated()` stores and reports the options but models no run-on, so the brake changes no simulated motion.

## Baud rates and the start-up rate

Release 18 runs at seven rates: 9,600, 57,600, 115,200 baud and 1, 2, 3 and 4 Mbaud (the stock XL330 rates up to 4 Mbaud). `openxl330.BAUD_RATES` lists them in code order, and `openxl330.SCAN_BAUDS` in the order `scan(all_bauds=True)` tries them. Older releases switch between 1, 2 and 3 Mbaud only, and `set_baud` refuses another rate with `NotSupported` (naming the `update` command) while one of them is on the bus.

```python
report = bus.set_baud(115_200, save=True)   # switch every openxl330 servo, then keep 115200 as their start-up rate
bus.servo(3).clear_saved_baud()            # servo 3 starts at 1 Mbaud again after its next power cycle
```

- **The switch.** `set_baud` pings the bus first, identifies every servo that answers, and checks that each one's ID is free at the new rate. Then it broadcasts the change, follows at the host, and confirms each servo by a ping at the new rate. A servo that misses the confirmation goes back to the old rate after 2 s.
- **Saving.** With `save=True`, every servo in `ids` must be OFF and run a release 18 performance image with a writable settings log; this is checked before anything is written (`NotSupported` / `Refused`). After the switch each confirmed servo saves the rate (register 1148) and reads it back. `saved` lists those that did; `unsaved` maps any that did not to the reason, and their switch stands. `servo.save_baud()` saves the rate the servo runs at now; `servo.clear_saved_baud()` drops it.
- **Power-up.** A servo starts at its saved rate, else the rate its device block names, else 1 Mbaud. When that is not 1 Mbaud, it first listens at 1 Mbaud for 200 ms. A ping to it (or to the broadcast ID) inside those 200 ms, or an accepted baud write, keeps it under the host's control: after a ping it stays at 1 Mbaud for that power cycle, and its saved rate is kept. `servo.baud_settings()` returns `saved`, `startup` (the rate this power cycle started at), its `source` and the window's `boot_state` (`'none'`, `'waiting'`, `'switched'` or `'rescued'`). A device block that names 1 Mbaud reads `source` `'default'`, like no device block.
- **Finding a servo.** `bus.scan(all_bauds=True)` and `openxl330 scan --all-bauds` look at all seven rates. At 9,600 baud a status reply outlasts its broadcast ping slot, so close IDs collide; the scan then pings each ID in turn, which takes about 15 s.
- **Mixed buses.** A stock servo can share the bus with openxl330 servos when every ID is unique. The firmware never sees servos at other rates, so `set_baud` and `set_id` check the IDs at the other rates themselves and refuse a collision. `set_baud` refuses while a stock servo answers at the current rate, because it would not follow the switch; a stock servo already at the new rate may stay when its ID is free. Tested on hardware at 1 Mbaud with torque off only (one stock servo next to five openxl330 servos).
- **Updates and reboots.** `install.update()` keeps a saved rate: it clears it before the install (the settings log survives an install, and the new image must come up at 1 Mbaud) and saves it again after the verification. A logging image has no settings log, so updating to one drops the rate and the receipt's warnings say so. `servo.reboot()` meets a release 18 servo at its start-up rate and moves it back to the bus rate.

## Installer, raw protocol and diagnostics

Use `install.from_stock(bus.wire, stock_id=..., stock_baud=...)`, `install.update(bus.wire, servo_id=...)`, `install.recover(bus.wire, servo_id=...)` and `install.set_id(bus.wire, servo_id=..., new_id=...)` as the Python counterparts to the CLI. `from_stock` and `update` take `allow_beta=True` for a beta model (the XL330-M077); see [servo models](models.md). For a progress display, each of the four takes `on_phase(servo_id, phase)`, called as the run enters each phase (`'census'`, `'enter_loader'`, `'upload'`, `'launch'`, `'verify'` and so on) and with `'done'` once it succeeded. `on_progress(done_bytes, total_bytes)` reports the upload itself. An exception raised by `on_phase` is kept in the receipt's warnings and never stops an install, because stopping between the loader entry and the launch would leave the servo in the loader. A Python caller opening a connection to a retained loader should use 57,600 baud and `check_adapter=False` to avoid the application probe. While a servo may be in the loader, the `Wire` refuses every request other than the loader session's, and `Wire.flash_read` never reads the loader region 0x08000000..0x08003FFF. Follow the instructions in the install error or receipt for choosing the recovery options. [Firmware installation](install.md)

`Bus` also exposes `ping`, `read`, `write`, `sync_read`, `fast_sync_read`, `sync_write`, `bulk_read` and `reboot`. Use the openxl330 [register map](registers.md) for raw access. A Protocol 2.0 client such as the optional DYNAMIXEL SDK can use the same packet framing with the openxl330 register map. For that client, run `python -m pip install dynamixel-sdk` separately. Use one client on a port at a time. [DYNAMIXEL SDK Python source](https://github.com/ROBOTIS-GIT/DynamixelSDK/tree/master/python)

`openxl330.experimental` holds the experimental `flash_all`, `uninstall_prepare` and `uninstall_restore`. See [experimental commands](experimental.md) for what they do and the evidence behind them.

The maintainer self-test exercises identity, torque-OFF soak, motion, group telemetry and the optional same-release installer round trip. Choose a fresh output directory for each run so earlier JSON reports are preserved. Try it with in-memory servos first.

```sh
python -m openxl330.selftest --sim 3 --ids 1,2,3 --roundtrip-id 2 --out selftest-report
```

With a real port, the self-test is an active bench procedure and moves each selected joint. Run it only with clear travel, stable power and the ability to stop the bench. Supplying `--roundtrip-id` also requests an installation.
