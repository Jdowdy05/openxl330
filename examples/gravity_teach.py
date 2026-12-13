"""Gravity-compensated teach mode: the arm carries its own weight while you move it by hand.

At 100 Hz the loop reads every joint, computes each joint's gravity torque from YOUR robot model, and commands
`scale * gravity` as raw motor torque (`group.set_torque(..., compensate=False)`, firmware release 16+). Gear friction
then holds the arm wherever you let go. Servos you do not list (a gripper, say) keep holding in their PD.

    pip install mujoco
    python gravity_teach.py --port /dev/ttyUSB0 --model my_arm.xml --ids 2,3,4 --joints shoulder,elbow,wrist \
        calibrate --joint 2                 # bracket one joint's scale (the others hold in their PD)
    python gravity_teach.py --port /dev/ttyUSB0 --model my_arm.xml --ids 1,2,3,4,5 \
        --joints base,shoulder,elbow,wrist,roll --scales 0,1.38,0.88,0.80,0.80 teach --seconds 30
    python gravity_teach.py --sim 6         # simulated servos and a toy gravity model

Before you run it on hardware:
- The servo angles must match the model's joint angles (zero and direction). Set them with openxl330's calibration
  (`openxl330 calibrate`) first; the sign of every commanded torque depends on it.
- Arm every servo first (configure() and enable(), holding a safe pose). Support the arm and keep the power switch
  in reach. Start with one joint at a small scale.
- The real gravity torque differs from the model's: on our arm it was 0.80-1.38 of the URDF's (0.40-0.69 in the torque
  units before 0.4.0, when the library's N·m was half the physical value). `calibrate` finds the
  scale at which a joint starts to rise and the scale at which it starts to fall; gravity sits between the two.
- Any error, Ctrl-C, a joint beyond --qlim or faster than --vmax sends every servo back to its PD, holding where it
  is (`release_torque()`), so the arm does not drop.
"""
from __future__ import annotations

import argparse
import math
import time

from openxl330 import Bus

RATE_HZ = 100.0


class ToyGravity:
    """--sim without a model: a planar chain with 0.1 kg at 0.1 m per link (illustration only)."""

    def __init__(self, n):
        self.n = n

    def torques(self, q):
        out, angle = [0.0] * self.n, 0.0
        for k in range(self.n):
            angle += q[k]
            for j in range(k + 1):
                out[j] += 0.1 * 9.81 * 0.1 * math.cos(angle)
        return out


class MujocoGravity:
    """Gravity torque per joint from a MuJoCo-readable model (MJCF or URDF): qfrc_bias with zero velocity."""

    def __init__(self, path, joints):
        import mujoco
        self.mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(path)
        self.data = mujoco.MjData(self.model)
        self.qadr = [self.model.jnt_qposadr[self.model.joint(name).id] for name in joints]
        self.dadr = [self.model.jnt_dofadr[self.model.joint(name).id] for name in joints]

    def torques(self, q):
        self.data.qpos[self.qadr] = q
        self.data.qvel[:] = 0
        self.mj.mj_forward(self.model, self.data)
        return [float(self.data.qfrc_bias[d]) for d in self.dadr]


class Stop(Exception):
    pass


def loop(group, ids, gravity, scales, seconds, args, active=None, on_cycle=None):
    """Torque loop at RATE_HZ for `seconds`. Every ID is read and its gravity computed at the real pose; only the
    `active` IDs (default: all) get torque, the others keep holding in their PD. `scales` is read every cycle, so a
    caller may change it. Returns why the loop ended, and always releases every servo back to its PD."""
    active = ids if active is None else active
    t0 = time.perf_counter()
    try:
        for k in range(int(seconds * RATE_HZ)):
            state = group.read()
            q = [state[i].position for i in ids]
            v = [state[i].velocity for i in ids]
            if any(abs(x) > args.qlim for x in q):
                raise Stop(f"a joint passed +-{args.qlim} rad")
            if any(abs(x) > args.vmax for x in v):
                raise Stop(f"a joint moved faster than {args.vmax} rad/s")
            tau_g = gravity.torques(q)
            group.set_torque({i: s * t for i, s, t in zip(ids, scales, tau_g) if i in active},
                             compensate=False, verify=False)
            if on_cycle and on_cycle(k, q, tau_g):
                return "done"
            while time.perf_counter() < t0 + (k + 1) / RATE_HZ:
                pass
        return "completed"
    except Stop as stop:
        return f"released to a hold: {stop}"
    except KeyboardInterrupt:
        return "stopped (Ctrl-C)"
    finally:
        group.release_torque(verify=False)


def calibrate(group, ids, gravity, args):
    """Bracket one joint's scale: step it up until the joint rises, then down from --high until it falls.
    Only that joint gets torque; the others hold in their PD."""
    k = ids.index(args.joint)
    found = {}
    for name, start, step in (("rises", args.low, +args.step), ("falls", args.high, -args.step)):
        scales, first = [0.0] * len(ids), {}
        scales[k] = start

        def watch(n, q, tau_g):
            first.setdefault("q", q[k])
            moved = math.degrees(q[k] - first["q"]) * math.copysign(1.0, tau_g[k] or 1.0)   # + = against gravity
            if abs(moved) > args.move:
                found[name] = scales[k] if (moved > 0) == (step > 0) else None   # None: it moved the other way
                return True
            if n and n % int(args.dwell * RATE_HZ) == 0:
                scales[k] = round(scales[k] + step, 3)
            return not 0.0 <= scales[k] <= 4.0

        print(name, loop(group, ids, gravity, scales, 60.0, args, active=[args.joint], on_cycle=watch))
        time.sleep(0.5)
    up, down = found.get("rises"), found.get("falls")
    print(f"ID {args.joint}: rises at {up}, falls at {down}" +
          (f", gravity scale ~{(up + down) / 2:.2f}" if up is not None and down is not None else ""))
    return up, down


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--port")
    parser.add_argument("--sim", type=int, metavar="N", help="use N simulated servos (toy gravity model)")
    parser.add_argument("--model", help="MuJoCo-readable model (MJCF or URDF)")
    parser.add_argument("--ids", default="1,2,3", help="servo IDs driven by torque, in model-joint order")
    parser.add_argument("--joints", help="model joint names, one per ID")
    parser.add_argument("--scales", help="gravity scale per ID (default 1.0 each)")
    parser.add_argument("--qlim", type=float, default=1.5, help="release beyond +-QLIM rad")
    parser.add_argument("--vmax", type=float, default=3.0, help="release above VMAX rad/s")
    sub = parser.add_subparsers(dest="mode")
    teach = sub.add_parser("teach")
    teach.add_argument("--seconds", type=float, default=30.0)
    cal = sub.add_parser("calibrate")
    cal.add_argument("--joint", type=int, required=True, help="servo ID to bracket")
    cal.add_argument("--low", type=float, default=0.9)
    cal.add_argument("--high", type=float, default=1.9)
    cal.add_argument("--step", type=float, default=0.06)
    cal.add_argument("--dwell", type=float, default=1.2)
    cal.add_argument("--move", type=float, default=2.0, help="degrees of motion that count as breakaway")
    args = parser.parse_args(argv)
    args.mode = args.mode or "teach"
    ids = [int(x) for x in args.ids.split(",")]
    scales = [float(x) for x in args.scales.split(",")] if args.scales else [1.0] * len(ids)
    if len(scales) != len(ids) or (args.joints and len(args.joints.split(",")) != len(ids)):
        parser.error("give one --scales value and one --joints name per ID")
    if args.mode == "calibrate" and args.joint not in ids:
        parser.error("--joint must be one of --ids")
    if args.sim:
        bus, gravity = Bus.simulated(args.sim), ToyGravity(len(ids))
        seconds = 0.3                      # a short demonstration: simulated servos have no gravity
    else:
        if not (args.port and args.model and args.joints):
            parser.error("hardware runs need --port, --model and --joints")
        bus, gravity = Bus(args.port), MujocoGravity(args.model, args.joints.split(","))
        seconds = getattr(args, "seconds", 30.0)
    with bus:
        group = bus.group(ids)
        if args.sim:                       # simulated servos start OFF: hold where they are
            group.configure()
            group.enable()
            print("simulated servos have no gravity: the torque spins them up until the speed limit releases them")
        off = [i for i, st in group.status().items() if not st.enabled]
        if off:
            parser.error(f"arm the servos first (configure() and enable(), holding a safe pose); OFF: {off}")
        if args.mode == "calibrate":
            calibrate(group, ids, gravity, args)
        else:
            print(loop(group, ids, gravity, scales, seconds, args))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
