"""Check xl330_tick.py (or your port) against vectors.json. Standard library only.

    python3 check.py            exit status 0 = every number within the tolerance

Tolerance (stated in vectors.json): |got - expected| <= 1e-12 + 1e-9 * |expected| for every number of every record.
The vectors come from MuJoCo 4.0.1 running mujoco/xl330_fw231_custom.xml at 0.5 ms (constraint solver run to
convergence); xl330_tick.py meets the tolerance with a margin of more than 100. Four groups:
  tick          one 0.5 ms tick
  kernel        the same law as mujoco/custom_step.py splits it
  dcmotor       the motor and H-bridge alone
  physics_step  one physics step of 2, 2.5, 3, 4 or 5 ms made of 0.5 ms ticks (MODEL.md, "Coarser physics steps")
To check a port, replace the four calls marked PORT with yours.
"""
from __future__ import annotations

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import xl330_tick as ref  # noqa: E402

STATE = ("dl_pos", "dl_vel", "dl_ff", "a", "a_sm", "f", "tm", "dmp", "d_prev", "dT", "Th")
OUTS = ("q", "v", "F", "duty", "tm", "dmp", "f", "a", "tau_app")


def main() -> int:
    with open(os.path.join(HERE, "vectors.json")) as fh:
        vec = json.load(fh)
    tol = vec["tolerance"]
    worst = [0.0, ""]
    fails = []

    def cmp(where: str, got: float, exp: float) -> None:
        lim = tol["abs"] + tol["rel"] * abs(exp)
        err = abs(got - exp)
        if err / lim > worst[0]:
            worst[0], worst[1] = err / lim, where
        if not err <= lim:
            fails.append(f"{where}: got {got!r}, expected {exp!r}")

    n = 0
    for sc in vec["tick"]:
        p = ref.load_params(sc["unit"], sc["supply_v"])
        for r in sc["records"]:
            s1, o = ref.tick(p, dict(r["state"]), r["cmd"], r["q"], r["v"], r["Je"], r["tau_ext"])     # PORT
            for k in OUTS:
                cmp(f"tick {sc['name']} k={r['k']} {k}", o[k], r["expect"][k])
            for k in STATE:
                cmp(f"tick {sc['name']} k={r['k']} state.{k}", s1[k], r["expect"]["state"][k])
            n += 1
    for sc in vec["kernel"]:
        p = ref.load_params(sc["unit"], sc["supply_v"])
        for r in sc["records"]:
            o = ref.kernel(p, r["inp"])                                                                 # PORT
            for k, e in r["expect"].items():
                cmp(f"kernel {sc['name']} k={r['k']} {k}", o[k], e)
            n += 1
    for sc in vec["dcmotor"]:
        for r in sc["records"]:
            V, tm, dmp, Rt, clamped = ref.dcmotor(r["params"], r["pos_d"], r["vel_d"], r["ff_d"], r["q"], r["v"],
                                                  r["dT"], r["Th"])                                     # PORT
            cmp(f"dcmotor {sc['name']} k={r['k']} force", tm, r["force"])
            cmp(f"dcmotor {sc['name']} k={r['k']} damper", dmp, r["damper"])
            n += 1
    for sc in vec["physics_step"]:
        p = ref.load_params(sc["unit"], sc["supply_v"])
        for r in sc["records"]:
            s1, o = ref.physics_step(p, dict(r["state"]), r["cmd"], r["q0"], r["v0"], r["carry"], r["Je"],
                                     r["tau_ext"], sc["ticks"])                                         # PORT
            where = f"physics_step {sc['name']} {1000 * sc['step_s']:g} ms k={r['k']}"
            for k in ("q", "v", "tau", "carry"):
                cmp(f"{where} {k}", o[k], r["expect"][k])
            for k in STATE:
                cmp(f"{where} state.{k}", s1[k], r["expect"]["state"][k])
            n += 1
    print(f"{n} records; worst error {worst[0]:.3g} x tolerance ({worst[1]})")
    if fails:
        print(f"FAIL: {len(fails)} numbers outside the tolerance, e.g.")
        for f in fails[:10]:
            print("  ", f)
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
