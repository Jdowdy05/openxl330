# XL330 actuator model

A simulation model of an XL330-M288 servo running openxl330's firmware (fw231-comp2). It covers:

- the firmware's PD controller with its gear-train compensation;
- the command delay;
- the motor (back-EMF, supply-voltage clamp, warm winding);
- the load-dependent gear friction.

It was fitted to bench recordings of four servos, with and without pendulum loads. This folder is meant to be
copied: openxl330 does not import it, and nothing here needs MuJoCo except the files in `mujoco/`.

## Units (openxl330 0.4.0)

- Torque constant K = 0.1008 N*m/V.
- Booted firmware gains: Kp 7.0 N*m/rad and Kd 0.20 N*m*s/rad.
- Wherever a firmware word is named, 1 firmware torque unit (TU) = 2 N*m.
- Everything else is SI at the output shaft.

## Files

- `MODEL.md`: the equations, simulator-independent.
- `params.json`: the values for the nominal servo, the four fitted servos and the randomization ranges.
- `reference/xl330_tick.py`: one 0.5 ms tick, and one coarser physics step of several ticks, in Python, standard
  library only.
- `reference/vectors.json` and `reference/check.py`: test vectors and their check.
- `mujoco/`: MuJoCo 4.0.1 includes and bench examples.

## Use it in MuJoCo

Use `mujoco/xl330_fw231_custom.xml`, the default, with `mujoco/custom_step.py`, which runs before every 0.5 ms step:

```xml
<include file="xl330_fw231_custom.xml"/>
<option timestep="0.0005" integrator="implicitfast"/>
...
<joint name="shoulder" class="xl330_fw231_custom" type="hinge" axis="0 1 0"/>
...
<actuator><dcmotor name="shoulder" class="xl330_fw231_custom" joint="shoulder"/></actuator>
```

```python
from custom_step import XL330
xl = XL330(m, d, {"shoulder": "nominal"}, supply_v=5.0)
xl.command("shoulder", pos=0.3)      # rad
xl.step()                            # instead of mujoco.mj_step(m, d)
```

- **Benches:** `bench_horn_custom.xml` and `bench_pendulum_custom_servo_a.xml` / `_servo_b.xml` are one-joint examples.
- **Fallback:** without the per-step code, use `mujoco/xl330_fw231.xml`. It is plain MJCF with no load-dependent
  friction and no heating; see MODEL.md, "MuJoCo without the per-step kernel".

## Rebuild it in another simulator

1. Implement the tick in MODEL.md, or port `reference/xl330_tick.py`.
2. Check the port against the vectors: `python3 reference/check.py`, with your functions in the four places marked
   PORT. The tolerance is stated in `vectors.json`: |error| <= 1e-12 + 1e-9 |expected|.
3. Run it at a 0.5 ms tick.

Steps of 2 to 5 ms (200-500 Hz) were checked in simulation, on models of legged robots that stand and shift their
weight. Walking was not tested, nor were landing impacts or closed linkages, and a hand holding an object was not
accurate enough at these steps.
Keep the 0.5 ms tick and run several ticks per physics step; see MODEL.md, "Coarser physics steps".

## Scope

- XL330-M288 at 5-6 V, on fw231-comp2 fast14 to fast19 (the same controller).
- Position control (the PD with the booted compensation) and bridge off.
- fast19's driver options must be off. The bridge coasts when it is off (no current), so the brake at zero command
  is not modelled.
- The XL330-M077 is not fitted.

MIT licence, as openxl330.
