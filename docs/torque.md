# Torque estimates

`Servo.state()` and `Group.read()` return two model estimates in N·m, signed in the calibrated joint direction. They also report velocity, duty and current.

- **`torque_motor`** is electromagnetic motor torque referred to the output, estimated from duty, supply voltage and velocity using fixed actuator coefficients.
- **`torque_out`** estimates the load torque at the horn. The model subtracts estimated gear losses and reflected rotor inertia times the planned acceleration. The acceleration term uses the quintic reference. It is zero for a linear profile, a step, hold, open-loop duty, torque OFF or a built-in trajectory.
- **`set_torque()`** (release 16+) commands torque through the same actuator model, so a commanded torque is set, not measured. `control_mode()` reports the commanded value after the configured limit. In torque mode, `torque_out` uses no planned acceleration, so during speed changes it includes the rotor's inertia torque.
- **`current`** is an approximate signed current. The firmware assigns duty’s sign to current magnitude. Actual current can reverse during regeneration. Both torque estimates read zero while torque is OFF.

## Units

Since release 0.4.0 the torque constant is K 0.1008 N·m/V, twice the 0.0504 of earlier versions. The firmware words are unchanged, so a servo behaves as before; only the numbers in N·m, N·m/rad, N·m·s/rad and kg·m² are twice as large, including the torques `state()` reports. Torques and gains you typed in earlier versions give half the effect now: double them to keep the behaviour.

## Braking at zero duty (release 19)

By default zero duty and zero raw torque coast. On release 19, `servo.set_driver_options(brake=True)` (torque OFF only) makes the driver short the motor at zero duty:

- **Brake.** With `brake=True`, `set_duty(0)` (register 260) and `set_torque(0, compensate=False)` (268) brake: the driver shorts the motor through both low sides. The PD brakes only when its output rounds to zero duty. `set_torque(0)` with compensation (264) does **not** brake: a loaded joint falls faster than with torque OFF. Torque OFF and every fault still coast. Braking current bypasses the current sense, so the current reading and the I²t shutoff do not see it.

See [driver options](api.md#driver-options-release-19).

## When to use `torque_out`

Use it to inspect loads during a hold, at slow or steady speed, or on a timed quintic move the servo can follow. Near zero speed, stiction and backlash make the sign and magnitude uncertain. Treat the result as an estimate alongside position and velocity.

In bench measurements, constant-speed torque was within a few mN·m at 35% duty. Error at 85% duty was between −48 and +28 mN·m in that test. Quintic moves lasting 450 ms showed 44–54 mN·m RMS error (these N·m values were half as large in the units before 0.4.0). The measured values depend on the setup and trajectory.

## When to avoid `torque_out`

Avoid using it as a load measurement during position steps, open-loop transients, saturated moves or fast external pushes. In those conditions the rotor’s actual acceleration can dominate the output while the model subtracts only the planned term. Tracking error means the two terms differ. Saturated 150 ms quintic moves showed 288–330 mN·m RMS error in the bench measurements. Fast transients included peaks of 0.8–1.6 N·m from rotor inertia (144–165 mN·m and 0.4–0.8 N·m in the units before 0.4.0). The load-dependent friction correction amplifies braking torque opposite to velocity by about 1.56 times.

Use a calibrated sensor when you need measured load torque. The estimates are intended for telemetry and tuning. See [motion state](api.md#servo-control-and-telemetry) and the [register map](registers.md).
