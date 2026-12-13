# XL330 actuator model: the equations

This file has everything needed to rebuild the model in any simulator. `reference/xl330_tick.py` is the same model as
code, and `reference/vectors.json` checks a port against it. Parameter values are in `params.json`. The names below are
its keys, and the values quoted are the `nominal` unit's.

## Units and symbols

- **Output shaft, SI.** Gear ratio 1. Units are rad, rad/s, N*m and kg*m^2. The joint angle q is openxl330's
  calibrated position.
- **Firmware law, labelled units.** It uses openxl330 0.4.0's labelled units:
  - k_nm_per_v = 0.1008 N*m/V;
  - gains Kp 7.0 N*m/rad and Kd 0.20 N*m*s/rad.

  1 firmware torque unit (TU) = 2 labelled N*m.
- **rho = KR / 0.1008 (1.116).** Below the voltage clamp, one labelled N*m delivers rho physical N*m.
- **Motor:**
  - K: the motor constant at the output, N*m/A = V*s/rad (0.4137).
  - KR = K/R (0.1125).
  - R = K/KR: the winding resistance at T_ref = 22 C (3.678 ohm).
- **Tick:** h = 0.5 ms. The firmware runs at 2 kHz, and the model steps once per firmware tick.

## One tick, in order

Each tick uses the joint's q and v at the tick start, its effective inertia J_e, and the sum tau_ext of every other
torque on it (gravity, contacts, other joints). J_e is the rotor `armature` plus the link inertia about the axis, or
1/(M^-1)_ii in a chain.

The state carried from the previous tick is:

- the previous command (pos_d, vel_d, ff_d);
- the previous motor torque tm and drag dmp;
- the previous friction force f;
- the acceleration a, and the acceleration without friction a_sm;
- the previous duty;
- the winding temperature above the housing dT, and the housing temperature Th.

### 1. Gear friction bound (from the previous tick)

```
L    = tm + dmp - armature * a + f            the torque the gear train carries
s    = sign(v)            if |v| > v_eps      v_eps = 3277 / 2^16 = 0.0500 rad/s
       sign(a_sm)         otherwise           (a stopped joint: the way it is being pushed)
drive = s * L > 0                             the motor drives the load; otherwise the load back-drives the motor
cs   = cs_drive_p / cs_drive_n   when drive (s > 0 / s < 0)
       cs_back_p  / cs_back_n    otherwise
Fk   = c0  + c * (c_drive_mult if drive else 1) * |L|     (+ d_off when the bridge is off)   kinetic
Fs   = c0s + cs * |L|                                     (+ d_off when the bridge is off)   static
F    = max(1e-6, Fk + (Fs - Fk) * exp(-(v / ws)^2))                                          Stribeck blend
```

### 2. Firmware law (labelled units)

These are the booted values. openxl330's `set_gains` and `set_compensation` change them.

```
u    = Kp (pos - q) + Kd (vel - v)
ain  = inertia_fb * a          if |v| > inertia_gate_speed, else 0
sm   = clip(v / v_eps, -1, 1)
bb   = max(0, damping - damping_drop * |duty_prev|)
comp = ain + (friction + friction_load * |u + ain|) * sm + bb * v
duty = clip((u + comp) / (k_nm_per_v * V_supply), -1, 1)
ff   = uff + rho * comp - (K * KR) * v        the motor controller's feed-forward (physical N*m)
```

- **Booted values (firmware block of params.json):**
  - Kp 7.0, Kd 0.20.
  - friction 0.00816, friction_load 0.306.
  - damping 0.04276, damping_drop 0.01236.
  - inertia_fb 1.078e-3, inertia_gate_speed 0.300.
  - inertia_ff 7.60e-4.
- **Command:**
  - pos, vel: the position and velocity references.
  - uff = rho * inertia_ff * a_ref: the acceleration feed-forward of a timed move.
  - For a goal-position command (openxl330 `move(duration=0)`), vel = 0 and uff = 0.
- **Velocity and acceleration:** the law uses the joint's true velocity v and the previous tick's acceleration a.
  The firmware's encoder and estimator are not modelled; the fit absorbs them.

### 3. Motor and H-bridge (one-tick command delay)

The motor sees the previous tick's command (pos_d, vel_d, ff_d), then this tick's command is stored.

```
V0   = (R/K) * (rho Kp (pos_d - q) + rho Kd (vel_d - v) + ff_d) + K v
V    = clip(V0, -V_supply, V_supply)          clamped = |V0| > V_supply
R(T) = R * (1 + alpha * (Th + dT - T_ref))    alpha 0.0039, T_ref 22 C
tm   = (K / R(T)) * (V - K v)                 motor torque at the output
dmp  = -(b1 v + b2 v |v|)                     viscous drag
```

- **Below the clamp:** V0 is about (u + comp) / 0.1008 + uff / KR, i.e. the firmware's duty * V_supply, applied to
  the delayed command.
- **Warm winding:** the controller voltage uses R and the current uses R(T), so a warm winding gives less torque for
  the same command.
- **Bridge off:** the firmware output and ff are 0, and the controller gains are 0 with no clamp. On the first tick
  the motor still gets the delayed ff_d; after that tm = 0. No current flows at any speed. A real bridge's diodes
  would conduct above |K v| > V_supply; that is not modelled. Friction gets d_off.

### 4. Joint dynamics

The joint is a soft dry-friction row solved in closed form, then a semi-implicit velocity step, as in MuJoCo's
`implicitfast` integrator:

```
a_sm = (tm + dmp + tau_ext) / J_e
f    = clip(-J_e (a_sm + beta v) / (1 + r), -F, F)
       beta = 2 / (d * t_c),  t_c = max(0.001, 2h),  d = 0.99,  r = (1 - d) / d
a    = (tm + dmp + tau_ext + f) / J_e
c_D  = (K^2 / R(T) if clamped else rho Kd R / R(T)) + b1 + 2 b2 |v|      (bridge off: rho Kd = 0)
v'   = v + h (tm + dmp + tau_ext + f) / (J_e + h c_D)
q'   = q + h v'
```

- **MuJoCo equivalents:** t_c and d are MuJoCo's `solreffriction="0.001 1"` and `solimpfriction="0.99 0.99 0.001"`.
  c_D is the motor's and the drag's velocity dependence, which MuJoCo treats implicitly.
- **Torque to hand the engine:** an engine that integrates the joint itself can apply
  tau_app = J_e (v' - v) / h - tau_ext, which gives the same v' in one explicit step.

### 5. Temperatures

```
housing:  dTh = h * (dT / RT_w - (Th - T_amb) / R_h) / C_h;   Th += dTh;   dT -= dTh
winding:  I = tm / K;   dT += h * (I^2 R(T) RT_m - dT) / (RT_m C_m)
```

- **Housing:** RT_w 37.68, R_h 23.10, C_h 10.77 (`thermal`).
- **Winding:** RT_m 44.66, C_m 0.3105 (per unit). This is MuJoCo's dcmotor thermal state.
- **Start:** dT = T_winding - T_housing (both 25 C in the vectors). T_amb is 22 C.
- **The step before the motor:** the housing step leaves Th + dT unchanged, so it can come before or after the motor
  in step 3.

## Parameters

- **params.json `units`:** five parameter sets.
  - `nominal`: the middle of four fitted servos. Use it unless you model a specific one. Its K, KR, b1, b2 and c0 are
    the midrange of the `native_fallback` plants.
  - `servo_a`, `servo_b`, `servo_c`, `servo_d`: the four fitted servos. Static friction (c0s, cs_*, ws, d_off) was fitted
    on `servo_a` and `servo_b` only; the other two use the nominal values.
- **Supply:** valid at 4.8-6.2 V. The model was fitted at 5 V and checked at 6 V.
- **Randomization** (params.json `randomization`, per episode and joint):
  - `motor`: the four units' spread.
  - `torque_scale`: one common factor on the torque-scaled fields.
  - `kr_scale`: winding warm-up.
  - `supply_v`: the supply at the servo.
  - `friction`: factors on the gear friction above.
- **Scope:** XL330-M288 at 5-6 V on fw231-comp2. fast14 to fast19 run the same controller. fast19's driver options
  must be off: the brake is not modelled. The XL330-M077 is not fitted.
- **Not modelled:**
  - the I2t overload trip and the voltage and temperature shutoffs;
  - encoder quantization and the estimator;
  - supply sag along a bus;
  - diode braking with the bridge off.

## In MuJoCo (4.0.1)

- **Default:** `mujoco/xl330_fw231_custom.xml` + `mujoco/custom_step.py` (CPU, Python bindings).
  - MuJoCo does steps 3-5 natively: the dcmotor with input `pos vel ff`, `delay` 0.5 ms with `nsample` 1, the
    friction row, implicitfast and the winding thermal state.
  - Before each `mj_step`, `custom_step.py` runs `kernel()` (steps 1-2 and the housing node) from the last step's
    data. It then writes `dof_frictionloss` = F, ctrl[2] = ff and `actuator_dynprm[4]` = Th, and moves the housing
    heat out of `act`.
  - Timestep: 0.5 ms.
  - The include rounds the parameters to 9 significant digits. Its trajectories match `tick()` to < 1e-7 deg.
- **MuJoCo without the per-step kernel:** `mujoco/xl330_fw231.xml`, the fallback. A plain dcmotor with effective
  parameters, a constant `frictionloss`, no load-dependent or static friction and no heating. The class values are
  for a heavy, gravity-loaded link. For another link (inertia J_L about the axis), set per joint:

  ```
  rk  = KR / 0.1008                     (native_fallback units: plant = K, KR, b1, b2, j_rotor;
  f   = (j_rotor + J_L) / (j_eff + J_L)  effective = j_eff, fl_eff, b1_eff, sat_loss)    (1 for a heavy link)
  shift = b1_eff - b1 / f
  share = 1 for a gravity-loaded joint, J_L / (j_rotor + J_L) for an inertia-only (horizontal or light) link
  resistance = K / KR * f * (1 + sat_loss * share);   armature = j_eff;   frictionloss = fl_eff
  damping    = (b1 / f, b2 / f, 0);   controller = (rk * 7.0, 0, rk * 0.20 + shift, 0, 0, V_supply)
  timed moves: input "pos vel ff", ctrl = [pos, vel, rk * inertia_ff * a_ref - shift * vel]
  ```

## Coarser physics steps

Steps of 2 to 5 ms (200-500 Hz) were checked in simulation, on models of legged robots that stand and shift their weight.

**Hands holding an object did not pass:** a 16-joint hand gripping a block was not accurate enough at any step from
2 to 5 ms. Keep a 0.5 ms physics step for such models. Walking, landing impacts and closed linkages are untested at
these coarser steps.

- **The parameters do not change with the step.** Keep the 0.5 ms tick.
- **The step must be a whole number of ticks:** 2, 2.5, 3, 4 or 5 ms. 333 Hz means a 3 ms step, not 1/333 s.
- **Per physics step h**, run the tick N = h / 0.5 ms times, starting from the engine's q_0 and from v_0 plus the
  carried velocity (below; 0 at first). Take J_e and tau_ext from the step start and hold them. Hold the command over
  the step, or give each tick its own command if your reference is that fast.
- **Hand the engine one torque per joint**, the one that lands the joint on the tick loop's end position:
  - tau = J_e (q_N - q_0 - h v_0) / h^2 - tau_ext;
  - carry v_N - (q_N - q_0) / h into the next step's starting velocity.
- **In the engine,** the joint has only the rotor inertia (`armature`), no friction loss and no damping. The actuator
  is a plain torque.
- **Code and vectors:** `physics_step()` in `reference/xl330_tick.py` is this loop for one joint. The `physics_step`
  records in `reference/vectors.json` check it at 2, 2.5, 3, 4 and 5 ms.
- **Chains and legged robots** add:
  - **Coupled ticks:** all actuated joints tick together through W, the actuated block of M^-1, so each joint feels
    the others' motors within the tick, and all gear friction is solved together. Steps 1-3 and 5 stay per joint. Step
    4 becomes, for the vectors over the joints (a_other: their acceleration from every other force; h: the tick):

    ```
    a_sm = W (tm + dmp) + a_other
    f    : |f_i| <= F_i, solving  W f + r w f = -(a_sm + beta v)     w = MuJoCo's dof_invweight0
           (a joint at its bound keeps the sign that opposes its motion)  (diag(M^-1) at the model's zero pose)
    a    = a_sm + W f
    v'   = v + h (I + h W diag(c_D))^-1 a;    q' = q + h v'
    ```
  - **One torque vector** for the engine: tau solves W tau = (q_N - q_0 - h v_0) / h^2 - a_other (h: the physics step),
    with W and a_other from the step start.
  - **Pose extrapolation:** for the ticks, M^-1 and the gravity, velocity and passive forces are extrapolated to the
    step's midpoint from this step's and the last step's values.
  - **Load slope:** inside the step, each joint's load from gravity, velocity and passive forces changes by its slope
    d tau_ext / dq times the joint's distance from its predicted midpoint q_0 + h v / 2 (v with the carried velocity).
    - It enters a_other as W_ii times that change.
    - The slope comes from the joint's last two steps. It is kept while the joint moves less than 1e-4 rad per step.
    - The change is limited to twice the load's last step-to-step change.
  - **Contacts and joint limits:** plan the step, let the engine solve its contacts against that torque, then plan
    the step once more with those contact forces.
  - **Friction branch:** step 1's a_sm is the one without contact and limit forces (MuJoCo's `qacc_smooth`).
