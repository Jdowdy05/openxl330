"""XL330-M288 servo on fw231-comp2: one 0.5 ms tick of the actuator model, and one coarser physics step of several ticks
(standard library only).

This is the reference for ports to other simulators. MODEL.md gives the same equations in prose. Units: SI at the
output shaft (rad, rad/s, N*m, kg*m^2), except the firmware law, which uses openxl330 0.4.0's labelled units
(K = 0.1008 N*m/V, Kp 7.0 N*m/rad, Kd 0.20 N*m*s/rad). One labelled N*m delivers `rho` physical N*m below the
voltage clamp (rho = KR / 0.1008, about 1.12).

    from xl330_tick import load_params, init_state, tick
    p = load_params("nominal", supply_v=5.0)
    s = init_state(p, pos0=0.0, Tw0=25.0, Th0=25.0)
    for k in range(n):
        tau_ext = ...                                   # every other torque on the joint now (gravity, contacts)
        s, out = tick(p, s, dict(pos=q_ref, vel=0.0, uff=0.0, off=False), q, v, Je, tau_ext)
        q, v = out["q"], out["v"]

tick() integrates one joint over one 0.5 ms tick against its effective inertia Je (rotor + link) and a frozen external
torque, with the gear friction solved in closed form. kernel() is the same law split the way the MuJoCo glue uses
it (mujoco/custom_step.py): the engine does the dynamics and the friction, the kernel writes the friction bound and
the controller's feed-forward before each step. physics_step() runs several ticks for an engine that steps at 2 to 5 ms
and returns the one torque to apply over that step (MODEL.md, "Coarser physics steps").
"""
from __future__ import annotations

import json
import math
import os

TICK = 0.0005                   # firmware control tick, s (2 kHz)
VEPS = 3277 / 2 ** 16           # friction-direction threshold, rad/s (also the firmware's friction_speed)
F_MIN = 1e-6                    # smallest friction bound, N*m
PARAMS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, "params.json")


def load_params(unit: str = "nominal", supply_v: float | None = None, path: str | None = None) -> dict:
    """One flat parameter dict for a unit of params.json ("nominal", "servo_a", "servo_b", "servo_c", "servo_d").
    supply_v: the supply voltage at the servo (V); default params.json's supply_v_default."""
    with open(path or PARAMS_FILE) as fh:
        doc = json.load(fh)
    fw = doc["firmware"]
    c = fw["compensation"]
    u = doc["units"][unit]
    p = dict(kp=fw["kp"], kd=fw["kd"], A=fw["k_nm_per_v"], cf=c["friction"], cl=c["friction_load"],
             bd=c["damping"], bdr=c["damping_drop"], jf=c["inertia_fb"], vg=c["inertia_gate_speed"], comp_on=1.0)
    p.update({k: float(v) for k, v in u.items()})
    p.update({k: float(v) for k, v in doc["thermal"].items()})
    p.update(tc0=doc["joint_friction"]["timeconst"], d_imp=doc["joint_friction"]["impedance"])
    p["vmax"] = float(doc["supply_v_default"] if supply_v is None else supply_v)
    derive(p)
    return p


def derive(p: dict) -> dict:
    """The derived constants (from K, KR and the labelled gains), in the order the fitted model computes them."""
    p["R"] = p["K"] / p["KR"]                    # winding resistance at T_ref, ohm
    p["rho"] = p["KR"] / p["A"]                  # physical N*m per labelled N*m below the clamp
    p["kemf"] = p["KR"] * p["K"]                 # back-EMF drag K^2 / R, N*m*s/rad
    p["kp_n"] = p["rho"] * p["kp"]               # the motor controller's gains, physical
    p["kd_n"] = p["rho"] * p["kd"]
    return p


def init_state(p: dict, pos0: float, Tw0: float = 25.0, Th0: float = 25.0) -> dict:
    """At rest, holding pos0: winding Tw0 and housing Th0 in deg C. The one-tick command delay starts at (pos0, 0, 0).
    The previous tick's a, a_sm, f, tm and dmp start at 0. MuJoCo's first step reads its own initial forward pass
    instead (e.g. gravity's acceleration on a released link); to match it, copy those into the state."""
    return dict(dl_pos=pos0, dl_vel=0.0, dl_ff=0.0, a=0.0, a_sm=0.0, f=0.0, tm=0.0, dmp=0.0, d_prev=0.0,
                dT=Tw0 - Th0, Th=Th0)


def _clip(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def _sign(x: float) -> float:
    return 1.0 if x > 0 else (-1.0 if x < 0 else 0.0)


def friction_bound(p: dict, v: float, L: float, a_sm: float, off: bool) -> float:
    """The gear train's dry-friction bound F (N*m) from the load L the gears carry (previous tick), the velocity v and,
    near standstill, the direction the joint would move (a_sm, the acceleration without friction)."""
    s = _sign(v) if abs(v) > VEPS else _sign(a_sm)
    drive = s * L > 0                            # the motor drives the load (else the load back-drives the motor)
    if drive:
        cs = p["cs_drive_p"] if s > 0 else p["cs_drive_n"]
    else:
        cs = p["cs_back_p"] if s > 0 else p["cs_back_n"]
    aL = abs(L)
    o = p["d_off"] if off else 0.0
    Fk = p["c0"] + p["c"] * (p["c_drive_mult"] if drive else 1.0) * aL + o          # kinetic
    Fs = p["c0s"] + cs * aL + o                                                      # static
    r = v / p["ws"]
    F = Fk + (Fs - Fk) * math.exp(-r * r)                                            # Stribeck blend
    return F if F > F_MIN else F_MIN


def firmware(p: dict, pos: float, vel: float, q: float, v: float, a: float, d_prev: float) -> tuple:
    """The firmware's PD with its booted gear-train compensation (labelled N*m). a: the previous tick's acceleration;
    d_prev: the previous tick's duty. Returns (u, comp, duty)."""
    u = p["kp"] * (pos - q) + p["kd"] * (vel - v)
    ain = p["jf"] * a if abs(v) > p["vg"] else 0.0                   # rotor-inertia feedback above the gate speed
    sm = _clip(v / VEPS, -1.0, 1.0)
    bb = p["bd"] - p["bdr"] * abs(d_prev)                            # damping, reduced at high duty
    bb = bb if bb > 0 else 0.0
    comp = p["comp_on"] * (ain + (p["cf"] + p["cl"] * abs(u + ain)) * sm + bb * v)
    duty = _clip((u + comp) / (p["A"] * p["vmax"]), -1.0, 1.0)
    return u, comp, duty


def dcmotor(p: dict, pos_d: float, vel_d: float, ff_d: float, q: float, v: float, dT: float, Th: float) -> tuple:
    """The H-bridge and motor (MuJoCo's dcmotor with a PD controller, input "pos vel ff"), fed the command of one tick
    ago. vmax = 0 means no voltage clamp. Returns (V, tm, dmp, Rt, clamped): terminal voltage, motor torque, viscous
    drag (both N*m at the output), the winding resistance at its temperature, and whether the voltage clamp is active."""
    V0 = (p["R"] / p["K"]) * (p["kp_n"] * (pos_d - q) + p["kd_n"] * (vel_d - v) + ff_d) + p["K"] * v
    clamped = p["vmax"] > 0 and abs(V0) > p["vmax"]
    V = _clip(V0, -p["vmax"], p["vmax"]) if clamped else V0
    Rt = p["R"] * (1.0 + p["alpha"] * (Th + dT - p["T_ref"]))
    tm = (p["K"] / Rt) * (V - p["K"] * v)
    dmp = -(p["b1"] * v + p["b2"] * v * abs(v))
    return V, tm, dmp, Rt, clamped


def tick(p: dict, s: dict, cmd: dict, q: float, v: float, Je: float, tau_ext: float, h: float = TICK) -> tuple:
    """One tick of one joint. s: the state (init_state); cmd: pos (rad), vel (rad/s), uff (physical N*m, the move's
    acceleration feed-forward rho * inertia_ff * a_ref, else 0) and off (True = the bridge is off: no motor current,
    the joint coasts); q, v: the joint now; Je: its effective inertia about the axis, rotor included (kg*m^2);
    tau_ext: every other torque on it, frozen over the tick (N*m). Off acts at once on the firmware and the motor
    controller; the motor still sees the delayed ff of the last tick before it (zero after one tick). Returns
    (state, out); out["tau_app"] is the torque that gives the joint the tick's velocity change in an engine that
    integrates Je dv/dt = tau_app + tau_ext."""
    off = bool(cmd.get("off", False))
    pos_c, vel_c, uff = float(cmd["pos"]), float(cmd.get("vel", 0.0)), float(cmd.get("uff", 0.0))
    # 1. the friction bound from the previous tick's load
    L = s["tm"] + s["dmp"] - p["armature"] * s["a"] + s["f"]
    F = friction_bound(p, v, L, s["a_sm"], off)
    # 2. the firmware law and the motor controller's feed-forward (it replaces the controller's own back-EMF term)
    if off:
        u = comp = duty = ff = 0.0
    else:
        u, comp, duty = firmware(p, pos_c, vel_c, q, v, s["a"], s["d_prev"])
        ff = uff + p["rho"] * comp - p["kemf"] * v
    # 3. the one-tick command delay
    pos_d, vel_d, ff_d = s["dl_pos"], s["dl_vel"], s["dl_ff"]
    # 4. the motor (bridge off: controller gains zero and no clamp, so with ff_d = 0 the current is zero)
    pm = dict(p, kp_n=0.0, kd_n=0.0, vmax=0.0) if off else p
    V, tm, dmp, Rt, clamped = dcmotor(pm, pos_d, vel_d, ff_d, q, v, s["dT"], s["Th"])
    # 5. the joint: soft dry-friction row in closed form, then a semi-implicit velocity step (as MuJoCo implicitfast)
    tc = max(p["tc0"], 2.0 * h)
    bf = 2.0 / (p["d_imp"] * tc)
    rf = (1.0 - p["d_imp"]) / p["d_imp"]
    a_sm = (tm + dmp + tau_ext) / Je
    f = _clip(-Je * (a_sm + bf * v) / (1.0 + rf), -F, F)
    # minus the velocity derivative of tm + dmp
    cD = (p["K"] * p["K"] / Rt if clamped else pm["kd_n"] * p["R"] / Rt) + p["b1"] + 2.0 * p["b2"] * abs(v)
    a = (tm + dmp + tau_ext + f) / Je
    v1 = v + h * (tm + dmp + tau_ext + f) / (Je + h * cD)
    q1 = q + h * v1
    # 6. temperatures: housing node, then the winding (the copper loss of this tick's current)
    dT, Th = s["dT"], s["Th"]
    if p["RT_w"] > 0:
        dTh = h * (dT / p["RT_w"] - (Th - p["T_amb"]) / p["R_h"]) / p["C_h"]
        Th = Th + dTh
        dT = dT - dTh
    I = tm / p["K"]
    dT = dT + h * (I * I * Rt * p["RT_m"] - dT) / (p["RT_m"] * p["C_m"])
    s1 = dict(dl_pos=pos_c, dl_vel=vel_c, dl_ff=ff, a=a, a_sm=a_sm, f=f, tm=tm, dmp=dmp, d_prev=duty, dT=dT, Th=Th)
    out = dict(q=q1, v=v1, F=F, duty=duty, V=V, tm=tm, dmp=dmp, f=f, a=a, tau_app=Je * (v1 - v) / h - tau_ext)
    return s1, out


def physics_step(p: dict, s: dict, cmd, q0: float, v0: float, carry: float, Je: float, tau_ext: float,
                 ticks: int) -> tuple:
    """One physics step of h = ticks * 0.5 ms for one joint (MODEL.md, "Coarser physics steps"). s: the tick state;
    cmd: one tick() command held over the step, or a list with one command per tick; q0, v0: the engine's joint angle
    and velocity at the step start; carry: the velocity carried from the last step (0 at first); Je, tau_ext: taken at
    the step start and held. Returns (state, out): out["tau"] is the torque to apply over the step (the engine's joint
    then lands on out["q"] with the step's average velocity) and out["carry"] goes into the next step; out["v"] is the
    last tick's velocity."""
    h = ticks * TICK
    q, v = q0, v0 + carry
    for i in range(ticks):
        s, o = tick(p, s, cmd[i] if isinstance(cmd, (list, tuple)) else cmd, q, v, Je, tau_ext)
        q, v = o["q"], o["v"]
    return s, dict(q=q, v=v, tau=Je * (q - q0 - h * v0) / (h * h) - tau_ext, carry=v - (q - q0) / h)


def kernel(p: dict, x: dict, dt: float = TICK) -> dict:
    """The MuJoCo split of the same law (mujoco/custom_step.py), run before every engine step from the last step's
    data: x holds q, v, qacc, qacc_smooth (MuJoCo's acceleration without constraint forces), act_force (the dcmotor's
    torque), damper (its drag), f_fric (the friction row's force), pos, vel, uff, T (the winding's temperature above
    the housing), Th, d_prev and off. Returns the friction bound to write as the joint's frictionloss, the ff control,
    the duty and the temperatures."""
    v = x["v"]
    off = bool(x.get("off", False))
    L = x["act_force"] + x["damper"] - p["armature"] * x["qacc"] + x["f_fric"]
    F = friction_bound(p, v, L, x["qacc_smooth"], off)
    if off:
        duty, ff = 0.0, 0.0
    else:
        u, comp, duty = firmware(p, x["pos"], x["vel"], x["q"], v, x["qacc"], x["d_prev"])
        ff = x["uff"] + p["rho"] * comp - p["kemf"] * v
    T, Th = x["T"], x["Th"]
    if p["RT_w"] > 0:
        dTh = dt * (T / p["RT_w"] - (Th - p["T_amb"]) / p["R_h"]) / p["C_h"]
        Th, T = Th + dTh, T - dTh
    return dict(frictionloss=F, ff=ff, duty=duty, Th=Th, T=T)
