"""Step a MuJoCo model that uses the default XL330 class (xl330_fw231_custom.xml) on the CPU (Python bindings).

The default class is a plain dcmotor plus a gear-friction joint; before every engine step this code writes what
MuJoCo cannot compute itself, from the last step's data: the load-dependent friction bound (dof_frictionloss), the
firmware's compensation as the controller's ff input, and the housing temperature. The law is
reference/xl330_tick.py's kernel(); MODEL.md describes it.

    m = mujoco.MjModel.from_xml_path("my_robot.xml")      # includes xl330_fw231_custom.xml, timestep 0.0005
    d = mujoco.MjData(m)
    xl = XL330(m, d, {"shoulder": "nominal", "elbow": "nominal"}, supply_v=5.0)   # actuator name -> unit
    for k in range(n):
        xl.command("shoulder", pos=0.3)                   # rad; vel (rad/s) and uff (N*m) for profiled moves
        xl.step()                                         # instead of mujoco.mj_step(m, d)

Requires the mujoco Python package (4.0.1 was used to fit and check the model). The physics timestep must be
0.5 ms: at coarser steps see MODEL.md, "Coarser physics steps".
"""
from __future__ import annotations

import os
import sys

import mujoco

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, "reference"))
from xl330_tick import kernel, load_params  # noqa: E402


class XL330:
    def __init__(self, m: mujoco.MjModel, d: mujoco.MjData, actuators: dict, supply_v: float = 5.0,
                 Tw0: float = 25.0, Th0: float = 25.0, T_amb: float = 22.0, params_path: str | None = None):
        """actuators: actuator name -> unit in params.json ("nominal", ...). Sets each actuator's supply voltage and
        temperatures (winding Tw0, housing Th0, ambient T_amb, deg C), and starts every joint holding where it is."""
        if abs(m.opt.timestep - 0.0005) > 1e-12:
            raise ValueError("the default XL330 model needs a 0.5 ms timestep (MODEL.md: coarser physics steps)")
        self.m, self.d = m, d
        self.j = {}
        for name, unit in actuators.items():
            a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            if a < 0:
                raise ValueError(f"no actuator {name!r}")
            if int(m.actuator_ctrlnum[a]) != 3:
                raise ValueError(f"actuator {name!r} is not the default class (input pos vel ff)")
            p = load_params(unit, supply_v, params_path)
            p["T_amb"] = T_amb
            jnt = int(m.actuator_trnid[a, 0])
            dof = int(m.jnt_dofadr[jnt])
            p["armature"] = float(m.actuator_armature[a] + m.dof_armature[dof])
            j = dict(p=p, act=a, dof=dof, qadr=int(m.jnt_qposadr[jnt]), ca=int(m.actuator_ctrladr[a]),
                     T=int(m.actuator_actadr[a]) if m.actuator_actnum[a] > 0 else -1, Th=Th0, d_prev=0.0,
                     pos=0.0, vel=0.0, uff=0.0, off=False, vmax=float(supply_v),
                     gains=(float(m.actuator_gainprm[a, 4]), float(m.actuator_gainprm[a, 6])))
            m.actuator_gainprm[a, 7] = supply_v
            if j["T"] >= 0:
                d.act[j["T"]] = Tw0 - Th0
                m.actuator_dynprm[a, 4] = Th0
            else:
                p["RT_w"] = 0.0
            self.j[name] = j
        mujoco.mj_forward(m, d)
        for name, j in self.j.items():                    # hold the current position; fill the command delay
            j["pos"] = float(d.qpos[j["qadr"]])
            d.ctrl[j["ca"]:j["ca"] + 3] = (j["pos"], 0.0, 0.0)
            hist = int(m.actuator_history[j["act"], 0])
            if hist > 0:
                mujoco.mj_initCtrlHistory(m, d, j["act"], None, [[j["pos"], 0.0, 0.0]] * hist)
        mujoco.mj_forward(m, d)

    def command(self, name: str, pos: float, vel: float = 0.0, uff: float = 0.0, off: bool = False) -> None:
        """pos rad, vel rad/s, uff physical N*m (a profiled move: rho * inertia_ff * a_ref). off=True turns the bridge
        off (no current, the joint coasts: controller gains and clamp zero) until a command with off=False."""
        j = self.j[name]
        j.update(pos=float(pos), vel=float(vel), uff=float(uff))
        if bool(off) != j["off"]:
            g = self.m.actuator_gainprm[j["act"]]
            g[4], g[6] = (0.0, 0.0) if off else j["gains"]
            g[7] = 0.0 if off else j["vmax"]
            j["off"] = bool(off)

    def set_gains(self, name: str, kp: float, kd: float) -> None:
        """The firmware's PD gains in labelled units (booted 7.0 N*m/rad, 0.20 N*m*s/rad)."""
        j = self.j[name]
        p = j["p"]
        p["kp"], p["kd"] = float(kp), float(kd)
        j["gains"] = (p["rho"] * p["kp"], p["rho"] * p["kd"])
        if not j["off"]:
            self.m.actuator_gainprm[j["act"], 4], self.m.actuator_gainprm[j["act"], 6] = j["gains"]

    def _friction_force(self, dof: int) -> float:
        d = self.d
        for i in range(d.nefc):
            if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF and d.efc_id[i] == dof:
                return float(d.efc_force[i])
        return 0.0

    def step(self) -> None:
        """One physics step: apply(), then mujoco.mj_step."""
        self.apply()
        mujoco.mj_step(self.m, self.d)

    def apply(self) -> dict:
        """Run the kernel for every XL330 joint from the last step's data and write its outputs (call before mj_step).
        Returns {actuator name: kernel output}."""
        m, d = self.m, self.d
        outs = {}
        for name, j in self.j.items():
            dof, a = j["dof"], j["act"]
            x = dict(q=float(d.qpos[j["qadr"]]), v=float(d.qvel[dof]), qacc=float(d.qacc[dof]),
                     qacc_smooth=float(d.qacc_smooth[dof]), act_force=float(d.actuator_force[a]),
                     damper=float(d.qfrc_damper[dof]), f_fric=self._friction_force(dof), pos=j["pos"], vel=j["vel"],
                     uff=j["uff"], T=float(d.act[j["T"]]) if j["T"] >= 0 else 0.0, Th=j["Th"], d_prev=j["d_prev"],
                     off=j["off"])
            o = kernel(j["p"], x, float(m.opt.timestep))
            m.dof_frictionloss[dof] = o["frictionloss"]
            d.ctrl[j["ca"]] = j["pos"]
            d.ctrl[j["ca"] + 1] = j["vel"]
            d.ctrl[j["ca"] + 2] = o["ff"]
            if j["T"] >= 0:
                d.act[j["T"]] = o["T"]
                m.actuator_dynprm[a, 4] = o["Th"]
            j["Th"], j["d_prev"] = o["Th"], o["duty"]
            outs[name] = o
        return outs

    def winding(self, name: str) -> float:
        """The winding temperature, deg C."""
        j = self.j[name]
        return float(self.d.act[j["T"]] + j["Th"]) if j["T"] >= 0 else float("nan")
