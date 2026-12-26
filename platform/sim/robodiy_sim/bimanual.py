"""Two-arm extension (opt-in: a scene module sets BIMANUAL = {"left": {...}}).

A second Franka ("left" arm, /World/Franka2) stands beside the first ("right" arm, /World/Franka). Both arms use the
same model, tool library, printer and controller gains. The single-arm runtime (env.Env / api.RobotAPI) is
unchanged: BimanualEnv keeps one bundle of per-arm state (articulation, controller, IK, joint command, tool, vacuum,
tool groups, station, base) and `use_arm(name)` swaps the active bundle in. The inactive arm holds its last joint
command (its drive targets stay set in PhysX, velocity feed-forward zeroed), so its grip keeps squeezing.

Names in contact keys: right arm "robot:<link>" / "tool:<tid>" (as single-arm tasks), left arm "robot:L.<link>" /
"tool:L.<tid>". Guarded moves (stop_on_contact_N) and the tool-service hand-clear check count only the active arm's
contacts. Each arm has its own tool station. A design mounted on both arms is printed twice (one copy per arm; both
count toward the print limit).
"""
from __future__ import annotations
import math
import numpy as np

from robodiy_sim import env as E
from robodiy_sim import api as API
from robodiy_sim import author as S
from robodiy_sim import franka_kin as K

def _is_robot(name):
    return name.startswith("tool:") or name.startswith("robot:")


PER_ARM = ("robot", "ctrl", "ik", "cmd", "cmd_vel", "tool", "vacuum", "suction_joint", "attached", "attach_rel", "groups",
           "base_z", "base_xy", "robot_root", "station_key", "prints_done", "_yaw", "_tilt", "_blocked", "_pressed", "_loose", "_cup_way", "_cup_free", "_cup_load", "_cup_side")
GAINS = (np.array([4000.] * 4 + [1800.] * 3 + [6000.] * 2), np.array([180.] * 4 + [100.] * 3 + [80.] * 2))


def add_second_arm(H, spec, task):
    """Called from the task's post_build: add /World/Franka2 (same asset, gravity-compensated) + its tool library."""
    from isaacsim.robot.manipulators.examples.franka import Franka
    from pxr import Usd, UsdPhysics, PhysxSchema
    from robodiy_sim import build as B
    world, stage, A = H["world"], H["stage"], H["author"]
    cfg = spec["arms"]["left"]
    robot2 = world.scene.add(Franka(prim_path="/World/Franka2", name="franka2", usd_path=str(B.robodojo_assets() / "Robots/franka/Franka.usd"),
                                    position=np.array(cfg["base"]), end_effector_prim_name="panda_hand",
                                    gripper_open_position=np.array([.04, .04])))
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Franka2")):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
    groups2 = S.add_tools(A, "/World/Franka2")
    S.set_tool_state(stage, groups2, "T00")
    H["robot2"] = robot2; H["groups2"] = groups2
    return {"left_arm": "/World/Franka2", "base": cfg["base"]}


class BimanualEnv(E.Env):
    def __init__(self, H, spec, out_dir, task, render=None, log=print):
        from isaacsim.robot.manipulators.examples.franka import KinematicsSolver
        super().__init__(H, spec, out_dir, task, render=render, log=log)
        self.arm = "right"
        self.base_xy = np.asarray(spec["robot_base"][:2], float); self.robot_root = "/World/Franka"; self.station_key = "station"
        self.prints_done = []; self._wr_other = []
        self.arms = {"right": {}, "left": {}}
        r2 = H["robot2"]; c2 = r2.get_articulation_controller(); c2.set_gains(kps=GAINS[0], kds=GAINS[1])
        ik2 = KinematicsSolver(r2, end_effector_frame_name="panda_hand")
        bp, bq = r2.get_world_pose(); ik2.get_kinematics_solver().set_robot_base_pose(bp, bq)
        cmd2 = np.asarray(r2.get_joint_positions(), float).copy()
        cfg = spec["arms"]["left"]
        self.arms["left"] = {"robot": r2, "ctrl": c2, "ik": ik2, "cmd": cmd2, "cmd_vel": np.zeros_like(cmd2), "tool": "T00", "vacuum": False,
                             "suction_joint": None, "attached": None, "attach_rel": None, "_pressed": False, "_loose": 0, "_cup_way": [], "_cup_free": False, "_cup_load": None, "_cup_side": [], "groups": H["groups2"], "base_z": float(cfg["base"][2]),
                             "base_xy": np.asarray(cfg["base"][:2], float), "robot_root": "/World/Franka2", "station_key": cfg["station_key"],
                             "prints_done": [], "_yaw": 0.0, "_tilt": 0.0, "_blocked": None}
        self._max_total = self.max_prints
        self.use_arm("left"); self.apply_tool_drive("T00"); self.use_arm("right")

    # ------------------------------------------------------------------ arm switching
    def use_arm(self, name):
        from isaacsim.core.utils.types import ArticulationAction
        if name not in self.arms:
            return {"ok": False, "reason": f"unknown arm {name!r} (use 'right' or 'left')"}
        if name == self.arm:
            return {"ok": True, "arm": name}
        cur = self.arms[self.arm]
        for k in PER_ARM:
            cur[k] = getattr(self, k, None)
        # the outgoing arm holds its last joint command (drive targets persist), no velocity feed-forward
        cur["cmd_vel"][:] = 0.0
        cur["ctrl"].apply_action(ArticulationAction(joint_positions=cur["cmd"], joint_velocities=cur["cmd_vel"]))
        nxt = self.arms[name]
        for k in PER_ARM:
            setattr(self, k, nxt[k])
        self.arm = name; self._forget_pairs()                           # whose wrist a contact counts for has changed
        self._wr_hist, self._wr_other = self._wr_other, self._wr_hist   # the wrist sensor of the arm now active
        self.max_prints = self._max_total - len(cur["prints_done"])     # print limit counts both arms' copies
        self.sync_yaw()
        return {"ok": True, "arm": name}

    def _read_contacts(self):
        super()._read_contacts()
        self._wr_other.append(self._other_wrench())                     # the other arm's sensor goes on reading
        if len(self._wr_other) > E.LOG_EVERY: del self._wr_other[0]

    def _watch_other_cup(self):
        """The arm that is not active may lose the part on its cup, too: the same check as env.Env._suction_update."""
        from pxr import UsdPhysics
        o = "left" if self.arm == "right" else "right"; b = self.arms[o]
        if not b.get("attached"): return
        p, q = b["robot"].end_effector.get_world_pose()
        rel = E.quat_to_mat(np.asarray(q, float)).T @ (np.asarray(self.parts[b["attached"]].get_world_pose()[0], float) - np.asarray(p, float))
        off = float(np.linalg.norm(rel - b["attach_rel"]))
        if off > 0.004:
            self.event("vacuum_seal_lost", part=b["attached"], drift_mm=round(off * 1000, 2), arm=o)
            if b["suction_joint"]: UsdPhysics.Joint(self.stage.GetPrimAtPath(b["suction_joint"])).CreateJointEnabledAttr().Set(False)
            b["suction_joint"] = b["attached"] = b["attach_rel"] = None

    def _other_wrench(self):
        """The step's contact wrench on the arm that is not active (see env.Env._read_contacts_fast)."""
        from pxr import PhysicsSchemaTools
        if self._arrays is not None:                                    # the sums of this step are there already
            return np.zeros(6) if self._last is None else (self._last[1][:, 1:] * self._last[0][:, 3:4]).sum(0)
        cn = self._cname; w = np.zeros(6); mine = self._other_side
        rep = self.sim_if.get_full_contact_report() if self._friction_anchors else self.sim_if.get_contact_report()
        headers, data = rep[0], rep[1]
        for h in headers:
            if h.num_contact_data == 0: continue
            nm = []
            for i in (h.collider0, h.collider1):
                n = cn.get(i)
                if n is None: n = cn[i] = self.name_of(str(PhysicsSchemaTools.intToSdfPath(i)))
                nm.append(n)
            r0, r1 = mine(nm[0]), mine(nm[1])
            if r0 == r1: continue
            sg = -1.0 if r1 else 1.0
            for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                im = data[i].impulse; ps = data[i].position
                fx = sg * float(im[0]) / E.DT; fy = sg * float(im[1]) / E.DT; fz = sg * float(im[2]) / E.DT
                px = float(ps[0]); py = float(ps[1]); pz = float(ps[2])
                w += (fx, fy, fz, py * fz - pz * fy, pz * fx - px * fz, px * fy - py * fx)
        return w

    def _other_side(self, name):
        return _is_robot(name) and name.startswith(("tool:L.", "robot:L.")) == (self.arm != "left")

    def _wrench_side(self, name):
        """The wrist sensor reads the ACTIVE arm's links, fingers and tool (the other arm counts as the outside world)."""
        if not (name.startswith("tool:") or name.startswith("robot:")):
            return False
        left = name.startswith("tool:L.") or name.startswith("robot:L.")
        return left if self.arm == "left" else not left

    def other(self, k):
        """Per-arm attribute of the inactive arm."""
        o = "left" if self.arm == "right" else "right"
        return self.arms[o][k]

    def prints_total(self):
        return len(self.prints_done) + len(self.other("prints_done"))

    # ------------------------------------------------------------------ naming: left-arm bodies get an "L." prefix
    def _build_name_map(self):
        super()._build_name_map()
        base = self.name_of

        def name_of(path):
            p = str(path)
            if "/World/Franka2/" in p:
                n = base(p.replace("/World/Franka2/", "/World/Franka/", 1))
                return n.replace("tool:", "tool:L.", 1) if n.startswith("tool:") else n.replace("robot:", "robot:L.", 1)
            return base(p)
        self.name_of = name_of

    def _mine(self, key):
        """Does contact key `key` involve the ACTIVE arm (its links or tool)?"""
        if self.arm == "left":
            return "tool:L." in key or "robot:L." in key
        k = key.replace("tool:L.", "").replace("robot:L.", "")
        return "tool:" in k or "robot:" in k

    def _clear_of_arm(self, points):
        """At least 12 cm between these points of the active arm and the other arm (its joints, hand and tool tip, and the middle between neighbours)."""
        o = self.other; p, q = o("robot").get_world_pose(); Rb = E.quat_to_mat(np.asarray(q, float)); T, _, P = K.fk(np.asarray(o("cmd"), float)[:7])
        tip = T[:3, 3] + T[:3, 2] * S.TOOLS_PUBLIC_TCP[o("tool")]; A = np.vstack([P[1:], T[:3, 3], tip]); A = np.vstack([A, (A[1:] + A[:-1]) / 2]) @ Rb.T + np.asarray(p, float)
        return float(np.linalg.norm(points[:, None] - A[None], axis=2).min()) >= 0.12

    def _my_tool(self, key):
        """Does contact key `key` involve the ACTIVE arm's tool (fingers or mounted tool)?"""
        return ("tool:L." in key) if self.arm == "left" else ("tool:" in key.replace("tool:L.", ""))

    def held_now(self):
        held = {self.attached} if self.attached else set()
        for k, v in self.contact_tick_prev.items():
            if self._my_tool(k) and v["force_max_N"] > 0.5:
                held |= {p for p in E.PARTS if self._names(p, k)}
        return held

    def tool_contact_force(self, exclude=(), group=()):
        """As env.Env.tool_contact_force, counting only the active arm's contacts (the other arm may be squeezing a
        part at its full grip force the whole time)."""
        f = 0.0
        for k, v in self.contact_tick_prev.items():
            robot_side = self._mine(k)
            other_side = ("tool:" in k or "robot:" in k) and not robot_side
            held_side = any(self._names(p, k) for p in exclude)
            if (robot_side and not held_side) or (held_side and not robot_side and not other_side and not self._within(k, group or exclude)):
                f = max(f, v["force_max_N"])
        return f

    # ------------------------------------------------------------------ geometry relative to the active arm's base
    def tool_service(self, tid, speed=0.25):
        """env.Env.tool_service at the active arm's station, with bearings measured from the active arm's base."""
        saved = self.spec["station"]
        self.spec["station"] = self.spec[self.station_key]
        bx, by = float(self.base_xy[0]), float(self.base_xy[1])
        ret = None
        try:
            if bx == 0.0 and by == 0.0:
                ret = super().tool_service(tid, speed)
            else:
                ret = self._tool_service_offset(tid, speed, bx, by)
        finally:
            self.spec["station"] = saved
        return ret

    def _tool_service_offset(self, tid, speed, bx, by):
        # same trip as env.Env.tool_service; the station-yaw choice uses bearings about this arm's base
        if tid not in S.TOOLS_PUBLIC_TCP:
            return {"ok": False, "reason": "unknown tool id"}
        if tid in self.printed and tid not in self.prints_done and self.prints_total() >= self._max_total:
            return {"ok": False, "reason": f"print limit reached ({self._max_total} prints per episode, both arms)"}
        if self.attached or self.held_now(): return self._still_holds()
        if self.vacuum: self.set_vacuum(False)                         # as in env.Env.tool_service
        st = self.spec["station"]; cx, cy = st["center_xy"]; top = st["top_z"]
        self.in_service = True; old = self.tool
        prev_phase = self.phase; self.phase = "tool_service"
        self.event("service_start", from_tool=old, to_tool=tid, arm=self.arm)
        if E.TOOL_KIND[old] == "fingers": self.set_jaw(min(0.08, 0.08 + E.JAW_OFFSET[old]) if old != "T78" else 0.009, 0.4)
        p, _ = self.hand_pose()
        safe = max(self.base_z + 0.42, self.spec['clear_top_z'] + 0.12 + self._tip(old))
        above = top + 0.06 + max(self._tip(old), 0.11)
        cur, _t = self.measured_yaw_tilt()
        wrap = lambda a: (a + 180.0) % 360.0 - 180.0
        dB = math.degrees(math.atan2(cy - by, cx - bx) - math.atan2(p[1] - by, p[0] - bx)); dB = wrap(dB)
        arrive = cur + dB
        q7 = float(np.asarray(self.robot.get_joint_positions(), float)[6])
        cands = []
        for sy0 in (90.0, -90.0):
            dq = wrap(sy0 - arrive)
            cands.append((abs(q7 - math.radians(dq)) > 2.75, abs(dq), sy0, dq))
        cands.sort()
        sy = arrive + cands[0][3]
        bad = self._over(p, cur, _t, safe, (cx, cy), above, arrive, sy, speed)
        if bad: self.in_service = False; self.phase = prev_phase; return self._not_over(bad, old)
        ins = max(top - 0.03, top - st["depth"] + 0.015 + max(self._tip(old), self._tip(tid)) + 0.012)
        self._move_hand_abs([cx, cy, ins], sy, 0.08)
        hp = self.hand_pose()[0]
        if abs(hp[0] - cx) > 0.03 or abs(hp[1] - cy) > 0.03 or hp[2] > ins + 0.02:
            self.event("service_abort", reason="hand did not reach the station opening", hand=hp.round(4).tolist(), arm=self.arm)
            self.in_service = False; self.phase = prev_phase
            return {"ok": False, "reason": "the hand could not be driven into the tool station (motion failed); tool unchanged", "tool": old}
        self.event("service_inside_box", station=[cx, cy, top], arm=self.arm)
        self.hold(1.0)
        if tid in self.printed and tid not in self.prints_done:
            self.prints_done.append(tid); self.time_penalty += self.print_time_s
            par = self.printed[tid]
            self.event("print_job", tool=tid, name=par.get("name"), mount=par["mount"], material=par["material"], render=par["render"], arm=self.arm,
                       charged_s=self.print_time_s, label="3D print · assumed service (time charged to the episode clock, not simulated)")
        S.set_tool_state(self.stage, self.groups, tid)
        self.tool = tid; self.apply_tool_drive(tid)
        self.cmd[7:] = (0.03 if tid != "T78" else 0.0) if E.TOOL_KIND[tid] == "fingers" else 0.0
        self.event("service_swap_assumed", from_tool=old, to_tool=tid, arm=self.arm, label="assumed tool service (black box)")
        self.hold(1.2)
        out = self._leave(cx, cy, top, tid, sy)
        self._yaw = sy
        self.event("service_done", tool=tid, arm=self.arm)
        self.in_service = False; self.phase = prev_phase
        return {"ok": True, "tool": tid, "previous_tool": old, "arm": self.arm, **self._came_out(out)}

    # ------------------------------------------------------------------ suction joint on the active arm's hand
    def _hand_path(self): return self.robot_root + "/panda_hand"

    def _which_arm(self): return {"arm": self.arm}

    # ------------------------------------------------------------------ audit: task-declared pose writes (T14 cap swap)
    def integrity_audit(self):
        a = super().integrity_audit()
        f = getattr(self.task, "audit_extra", None)
        if f is not None:
            ex = f(self); a.update(ex)
            dw = ex.get("declared_pose_writes") or {}
            a["pose_writes_to_parts_after_reset"] = int(dw.get("follower_writes_before_release", 0)) + (1 if dw.get("swap") else 0)
            a["note"] += " Declared pose writes of the task mechanism are listed under declared_pose_writes."
        return a

    # ------------------------------------------------------------------ state log: both arms
    def snapshot_state(self):
        r = super().snapshot_state()
        self._watch_other_cup()
        o = "left" if self.arm == "right" else "right"; b = self.arms[o]
        p, q = b["robot"].end_effector.get_world_pose()
        r["arm"] = self.arm
        r["other_arm"] = {"arm": o, "tool": b["tool"], "q": np.asarray(b["robot"].get_joint_positions(), float).round(6).tolist(),
                          "hand_pos": np.asarray(p, float).round(6).tolist(), "hand_quat": np.asarray(q, float).round(6).tolist(),
                          "vacuum": bool(b.get("vacuum")), "attached": b.get("attached")}
        return r

    def arm_state(self, name):
        """Public per-arm state for observe()."""
        b = self.arms[name] if name != self.arm else {k: getattr(self, k) for k in PER_ARM}
        p, q = b["robot"].end_effector.get_world_pose(); p = np.asarray(p, float); q = np.asarray(q, float)
        tcp = p + E.quat_to_mat(q) @ self.tcp_vec(b["tool"])
        qj = np.asarray(b["robot"].get_joint_positions(), float)
        jaw = float(qj[7] + qj[8] + E.JAW_OFFSET[b["tool"]]) if E.TOOL_KIND[b["tool"]] == "fingers" else None
        return {"tool": b["tool"], "tcp_xyz": tcp.round(5).tolist(), "hand_flange_xyz": p.round(5).tolist(), "hand_quat_wxyz": q.round(5).tolist(),
                "joints_rad": qj[:7].round(5).tolist(), "jaw_opening_m": jaw, "vacuum_on": b["vacuum"], "vacuum_holding": b["attached"] if not self._v050 or b["suction_joint"] and b["suction_joint"] not in self._gone or b["_pressed"] and b["_loose"] <= 3 else None,
                "base_xyz": [float(b["base_xy"][0]), float(b["base_xy"][1]), float(b["base_z"])]}


class BimanualAPI(API.RobotAPI):
    """RobotAPI + use_arm(). Every motion/tool call acts on the ACTIVE arm (default "right"); the other arm holds
    its pose and its grip. observe() reports the active arm in the usual top-level fields and both arms under "arms"."""

    def use_arm(self, arm):
        """Select which arm the following requests drive: "right" (the default) or "left". The other arm keeps holding its
        last pose and grip. observe() reports the active arm in its usual fields ("arm" names it) and both arms under
        "arms"; request_tool mounts a tool on the active arm, at that arm's tool station (a design used on both arms is
        printed twice: both copies count toward the print limit); the wrist force/torque is the active arm's."""
        self._check()
        return self._log("use_arm", {"arm": arm}, self._env.use_arm(str(arm)))

    def observe(self):
        o = super().observe()
        env = self._env
        o["arm"] = env.arm
        o["arms"] = {a: env.arm_state(a) for a in ("right", "left")}
        o["prints_used"] = env.prints_total(); o["prints_max"] = env._max_total
        return o

    def inspect_tools(self):
        r = super().inspect_tools()
        r["prints_used"] = self._env.prints_total(); r["prints_max"] = self._env._max_total; r["arm"] = self._env.arm
        r["note"] = "tools are per arm: request_tool() mounts on the ACTIVE arm; a design used on both arms is printed twice"
        return r
