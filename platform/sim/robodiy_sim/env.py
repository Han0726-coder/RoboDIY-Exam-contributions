"""Episode runtime for any task scene module: physics stepping,
contact/state logging, declared suction, black-box tool service, IK motion, optional frame capture. All object motion comes from robot joint actions and PhysX contacts;
the only joint that may reference a workpiece is the declared, logged suction (modeled vacuum) joint.
"""
from __future__ import annotations
import ctypes, json, math, sys, time
from pathlib import Path
import numpy as np

from robodiy_sim import author as S
from robodiy_sim import build as B
from robodiy_sim import franka_kin as K

DT = 1 / 240
LOG_EVERY = 8          # 30 Hz state log
FRAME_EVERY = 16       # 15 fps video frames
PARTS = {}      # set by Env from the task module (name -> rigid-body prim path)
SEALABLE = {}   # declared surface property per part (for the suction seal check)
TOOL_KIND = {"T00": "fingers", "T42": "fingers", "T64": "fingers", "T17": "fingers", "T78": "fingers",
             "T31": "suction", "T23": "rigid", "T56": "rigid", "T85": "rigid"}
JAW_OFFSET = {"T00": 0.0, "T42": 0.0, "T64": 0.080, "T17": 0.080, "T78": 0.009}   # opening = 2q + offset
JAW_FORCE = {"T00": 70.0, "T42": 20.0, "T64": 70.0, "T17": 70.0, "T78": 50.0}   # N per jaw (drive cap)
SUCTION = {"cup_radius": 0.020, "rim_rays": 8, "max_gap": 0.0015, "max_normal_deg": 10.0, "break_force": 60.0, "break_torque": 1.2}


def quat_mul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def hand_quat(yaw_deg=0.0, tilt_deg=0.0):
    """Tool axis (hand +z) pointing down, rotated by yaw about world z; optional tilt about the yawed x axis."""
    down = np.array([0., 1., 0., 0.])                       # 180 deg about x
    t = math.radians(tilt_deg)
    tilt = np.array([math.cos(t / 2), 0., math.sin(t / 2), 0.])  # about hand-local y (after flip)
    y = math.radians(yaw_deg)
    yaw = np.array([math.cos(y / 2), 0., 0., math.sin(y / 2)])
    return quat_mul(yaw, quat_mul(down, tilt))


def rot_vec(w):
    """3x3 matrix of a rotation vector (rad)"""
    a = float(np.linalg.norm(w))
    if a < 1e-9: return np.eye(3)
    x, y, z = np.asarray(w, float) / a; S = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(a) * S + (1 - math.cos(a)) * S @ S


def _robot(name):
    return name.startswith("tool:") or name.startswith("robot:")


def _vector_bytes(vec, size):
    """A copy of the memory of a std::vector of plain C structs (`size` bytes each) that the simulator hands to Python.
    pybind11 keeps the address of the C++ object behind the two words of the Python header; a vector starts with the
    addresses of its first element and of its end."""
    b, e = (ctypes.c_uint64 * 2).from_address(ctypes.c_uint64.from_address(id(vec) + 16).value)
    if e - b != size * len(vec):
        raise ValueError("a contact report with an unexpected layout")
    return ctypes.string_at(b, e - b) if e > b else b""


class Env:
    def __init__(self, H, spec, out_dir, task, render=None, log=print):
        from isaacsim.robot.manipulators.examples.franka import KinematicsSolver
        from isaacsim.core.prims import SingleRigidPrim
        from omni.physx import get_physx_simulation_interface, get_physx_scene_query_interface
        for k in ("robot_base", "clear_top_z", "station"):
            if k not in spec: raise ValueError(f"make_spec does not give {k!r}, which the platform needs (docs/scene-api.md, make_spec)")
        self.H, self.spec, self.out, self.task = H, spec, Path(out_dir), task
        PARTS.clear(); PARTS.update(task.PARTS); SEALABLE.clear(); SEALABLE.update(task.SEALABLE)
        ver = S.synced_for(task)
        self._whole_names = ver >= (0, 4, 1)
        self._v050 = ver >= (0, 5, 0)                                  # the corrected robot service (docs/protocol.md); earlier tasks keep theirs
        self._smooth = bool(getattr(task, "IK_SMOOTH", self._v050))    # no jumps of the arm within a straight move
        if self._v050 and B.BEFORE_RENDER is None:                     # an Isaac scene: twice as fast
            B.poses_only_for_pictures()
        self.base_z = float(spec['robot_base'][2])
        self.base_xy = np.asarray(spec['robot_base'][:2], float)       # (0, 0) in every Isaac task; a house puts it elsewhere
        qb = spec.get('robot_base_quat_wxyz', [1.0, 0.0, 0.0, 0.0])
        self.base_yaw = math.degrees(2.0 * math.atan2(float(qb[3]), float(qb[0])))   # the robot's heading (deg; 0 = facing +x)
        self._contact_hook = getattr(task, 'on_contact', None)      # optional per-task contact-point hook
        self._friction_anchors = bool(getattr(task, 'FRICTION_ANCHORS', False))   # opt-in: pass friction impulses to the hook
        self._fast_contacts = bool(getattr(task, 'FAST_CONTACTS', False)) or self._v050   # no per-point numpy/tuple() (pybind sequence protocol is slow)
        self._hook_wants = getattr(task, 'on_contact_wants', None); self._cname = {}
        self._forget_pairs()
        self._arrays = 40 if self._v050 and sys.implementation.name == "cpython" else None   # so many reports are still compared with the accessors; None: never use arrays
        self.world, self.stage, self.robot, self.groups = H["world"], H["stage"], H["robot"], H["groups"]
        self.log_fn = log
        self.sim_if = get_physx_simulation_interface(); self.sq = get_physx_scene_query_interface()
        self.parts = {k: self.world.scene.add(SingleRigidPrim(prim_path=p, name=k)) for k, p in PARTS.items()}
        self.ctrl = self.robot.get_articulation_controller()
        self.ctrl.set_gains(kps=np.array([4000.] * 4 + [1800.] * 3 + [6000.] * 2), kds=np.array([180.] * 4 + [100.] * 3 + [80.] * 2))
        self.ik = KinematicsSolver(self.robot, end_effector_frame_name="panda_hand")
        bp, bq = self.robot.get_world_pose(); self.ik.get_kinematics_solver().set_robot_base_pose(bp, bq)
        self.cmd = np.asarray(self.robot.get_joint_positions(), float).copy()
        self.cmd_vel = np.zeros_like(self.cmd)
        self.tool = "T00"; self.vacuum = False; self.suction_joint = None; self.attached = None; self.attach_rel = None
        self._pressed = False; self._loose = 0; self._step_pairs = {}      # a part on the cup without a joint: has the lip been pressed on it since, and for how many steps not (_no_joint)
        self._cup_n = 0; self._cup_way = []; self._cup_free = False; self._cup_load = None; self._cup_side = []
        self.phase = "init"; self.events = []; self.trace = []; self._speeds = {}; self.contact_acc = {}; self.contact_tick = {}; self.contact_tick_prev = {}
        self.render = render  # callable(env) -> None capturing one frame, or None
        self.frame_count = 0; self.in_service = False
        self.path_name = {}
        self._build_name_map()
        self.focus = None; self.t_wall0 = time.time(); self._part_box = {}; self._blocked = None; self._rim = False; self._speed = 0.25; self._off_line = (0.0, 0.0, 0.0)
        self.cups = {"T31": {"lip_hand_z": S.TOOLS_PUBLIC_TCP["T31"], "center_xy": [0.0, 0.0], "radius": SUCTION["cup_radius"], "holding_force_N": SUCTION["break_force"]}}
        self.printed = {}; self.prints_done = []; self.max_prints = 3; self.print_time_s = 60.0; self.time_penalty = 0.0
        self._wr_step = np.zeros(6); self._wr_hist = []          # wrist wrench: [F (N), moment about the world origin (N m)] per step
        self._gone = set()                                       # joints that have broken
        if self._v050: self._hear_breaks()
        self.apply_tool_drive("T00")

    def _hear_breaks(self):
        """PhysX breaks a joint (breakForce, breakTorque) without a word in the stage: jointEnabled stays. It tells its listeners."""
        from omni.physx import get_physx_interface
        from omni.physx.bindings._physx import SimulationEvent
        from pxr import PhysicsSchemaTools

        def heard(e):
            if e.type == int(SimulationEvent.JOINT_BREAK):
                a = e.payload["jointPath"]; path = str(PhysicsSchemaTools.decodeSdfPath(a[0], a[1]))
                if path not in self._gone:
                    self._gone.add(path); self.event("joint_broke", joint=path)
        self._break_sub = get_physx_interface().get_simulation_event_stream_v2().create_subscription_to_pop(heard)

    def clock(self):
        """Episode clock = simulated time + time charged for 3D prints (assumed service)."""
        return float(self.world.current_time) + self.time_penalty

    def register_printed(self, par):
        tid = par["tid"]; self.printed[tid] = par
        if par["mount"] == "finger_pair":
            TOOL_KIND[tid] = "fingers"; JAW_OFFSET[tid] = 0.0; JAW_FORCE[tid] = float(par["grip_force_N"] or 70.0)
        else:
            TOOL_KIND[tid] = "suction" if par.get("vacuum") else "rigid"
            if par.get("vacuum"):
                v = par["vacuum"]; self.cups[tid] = {"lip_hand_z": v["lip_hand_z"], "center_xy": v["center_xy"], "radius": v["radius"], "holding_force_N": v["holding_force_N"]}

    # ------------------------------------------------------------------ naming / contacts
    def _build_name_map(self):
        st = self.stage
        def name_of(path):
            p = str(path)
            for k, v in PARTS.items():
                if p.startswith(v) and (not self._v050 or p == v or p[len(v):len(v) + 1] == "/"): return k   # /Egg is not /Eggs/E0
            if "/Franka/panda_hand/Tool_" in p or "/Franka/panda_leftfinger/Tool_" in p or "/Franka/panda_rightfinger/Tool_" in p:
                return "tool:" + p.split("/Tool_")[1].split("/")[0]
            if "/Franka/panda_leftfinger" in p or "/Franka/panda_rightfinger" in p: return "tool:T00"
            if "/Franka/" in p: return "robot:" + p.split("/Franka/")[1].split("/")[0]
            tn = self.task.name_of(p)
            if tn: return tn
            if "/ToolStation" in p: return "station"
            if "/Ground" in p: return "floor"
            return p
        self.name_of = name_of

    def _read_contacts(self):
        self._step_pairs = {}
        if self._arrays is not None:
            rep = self._contact_arrays()
            if rep is not None: return self._read_contacts_arrays(*rep)
        if self._fast_contacts:
            return self._read_contacts_fast()
        from pxr import PhysicsSchemaTools
        if self._friction_anchors:
            headers, data, anchors = self.sim_if.get_full_contact_report()
        else:
            headers, data = self.sim_if.get_contact_report(); anchors = None
        self._wr_step = np.zeros(6)
        for h in headers:
            c0 = str(PhysicsSchemaTools.intToSdfPath(h.collider0)); c1 = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
            n0, n1 = self.name_of(c0), self.name_of(c1)
            self._wrist_add(n0, n1, ((tuple(data[i].position), tuple(data[i].impulse)) for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)))
            if n0 > n1: n0, n1 = n1, n0
            key = n0 + "|" + n1
            imp = 0.0; zmin = 1e9; zmax = -1e9
            for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                d = data[i]
                imp += float(np.linalg.norm(np.asarray(d.impulse)))
                zmin = min(zmin, float(d.position[2])); zmax = max(zmax, float(d.position[2]))
            if h.num_contact_data == 0:
                continue
            if self._contact_hook is not None:
                pts = [(tuple(data[i].position), tuple(data[i].impulse)) for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)]
                if anchors is None:
                    self._contact_hook(self, n0, n1, pts)
                else:
                    self._contact_hook(self, n0, n1, pts, friction=[(tuple(anchors[i].position), tuple(anchors[i].impulse))
                                                                   for i in range(h.friction_anchors_offset, h.friction_anchors_offset + h.num_friction_anchors_data)])
            a = self.contact_acc.setdefault(key, {"force_max_N": 0.0, "z_min": 1e9, "z_max": -1e9, "steps": 0})
            a["force_max_N"] = max(a["force_max_N"], imp / DT); a["z_min"] = min(a["z_min"], zmin); a["z_max"] = max(a["z_max"], zmax); a["steps"] += 1
            t = self.contact_tick.setdefault(key, {"force_max_N": 0.0, "z_min": 1e9})
            t["force_max_N"] = max(t["force_max_N"], imp / DT); t["z_min"] = min(t["z_min"], zmin)

    def _contact_arrays(self):
        """The contact report of the last physics step as arrays: (pairs, points, anchors). Row of `pairs`: collider 0,
        collider 1, first point, points, first friction anchor, anchors. Row of `points` and `anchors`: position,
        impulse. Read from the simulator's own vectors: one Python object per contact point, 240 times a second, took
        more than half of an episode's wall time. The first reports are compared with the official accessors; if one
        ever differs, the episode goes on with those (returns None)."""
        rep = self.sim_if.get_full_contact_report() if self._friction_anchors else self.sim_if.get_contact_report()
        try:
            h = np.frombuffer(_vector_bytes(rep[0], 72), "<u8").reshape(-1, 9)
            d = np.frombuffer(_vector_bytes(rep[1], 64), "<f4").reshape(-1, 16)
            a = np.frombuffer(_vector_bytes(rep[2], 24), "<f4").reshape(-1, 6).astype(float) if self._friction_anchors else None
            pairs = np.column_stack((h[:, 4:6], h[:, 6] & 0xffffffff, h[:, 6] >> 32, h[:, 7] & 0xffffffff, h[:, 7] >> 32))
            pts = np.column_stack((d[:, 0:3], d[:, 6:9])).astype(float)
            if self._arrays and len(h):
                self._arrays -= 1
                want = [[x.collider0, x.collider1, x.contact_data_offset, x.num_contact_data, x.friction_anchors_offset, x.num_friction_anchors_data] for x in rep[0]]
                six = lambda v: [[float(c) for c in (x.position[0], x.position[1], x.position[2], x.impulse[0], x.impulse[1], x.impulse[2])] for x in v]
                if pairs.tolist() != want or pts.tolist() != six(rep[1]) or (a is not None and a.tolist() != six(rep[2])):
                    raise ValueError("the arrays differ from the accessors")
        except Exception as e:
            self._arrays = None; self.log_fn(f"CONTACTS read one by one: {e}", flush=True)
            return None
        return pairs, pts, a

    def _forget_pairs(self):
        """No pair of shapes is known (yet, or any more: the wrist sensor read is that of another arm now)."""
        self._pairs = {}; self._keys = {}; self._bodies = []; self._facts = []; self._table = None; self._last = None

    def _new_pair(self, c0, c1):
        """A pair of touching shapes seen for the first time; returns its number. Its facts: the number of its record key,
        the sign that turns the reported impulse (it acts on collider 0) into the push on the key's first body, the
        factor that turns it into the force on the robot whose wrist sensor this is (0: the pair does not count for it)
        and on the other arm's, and whether the task's hook wants it (asked once per pair)."""
        from pxr import PhysicsSchemaTools
        nm = []
        for c in (c0, c1):
            n = self._cname.get(c)
            if n is None: n = self._cname[c] = self.name_of(str(PhysicsSchemaTools.intToSdfPath(c)))
            nm.append(n)
        f = []
        for mine in (self._wrench_side, self._other_side):
            r0, r1 = mine(nm[0]), mine(nm[1])
            f.append(0.0 if r0 == r1 else (-1.0 if r1 else 1.0) / DT)
        side = -1.0 if nm[0] > nm[1] else 1.0; n0, n1 = sorted(nm)
        hook, wants = self._contact_hook, self._hook_wants
        self._bodies.append((n0, n1)); self._facts.append((self._keys.setdefault(n0 + "|" + n1, len(self._keys)), side, *f, float(hook is not None and (wants is None or bool(wants(n0, n1))))))
        self._table = None
        self._pairs[(c0, c1)] = len(self._facts) - 1
        return len(self._facts) - 1

    def _other_side(self, name):
        """Is contact body `name` part of the arm that is not active? (There is none; see bimanual.BimanualEnv.)"""
        return False

    def _read_contacts_arrays(self, pairs, pts, anchors):
        """_read_contacts_fast on arrays: the same sums without a loop over the contact points and the pairs of shapes."""
        pairs = pairs[pairs[:, 3] > 0]; self._last = None
        if not len(pairs):
            self._wr_step = np.zeros(6)
            return
        first, n = pairs[:, 2].astype(int), pairs[:, 3].astype(int); cut = np.cumsum(n) - n
        if n.sum() != len(pts) or (first != cut).any():      # points that belong to no pair, or in another order
            pts = pts[np.repeat(first - cut, n) + np.arange(n.sum())]
        known = self._pairs; ids = []
        for c in zip(pairs[:, 0].tolist(), pairs[:, 1].tolist()):
            j = known.get(c); ids.append(self._new_pair(*c) if j is None else j)
        if self._table is None: self._table = np.array(self._facts)
        t = self._table[ids]; key = t[:, 0].astype(int)
        px, py, pz, ix, iy, iz = pts.T
        s = np.add.reduceat(np.column_stack((np.sqrt(ix * ix + iy * iy + iz * iz), ix, iy, iz, py * iz - pz * iy, pz * ix - px * iz, px * iy - py * ix)), cut, axis=0)
        low, high = np.full(len(self._keys), 1e9), np.full(len(self._keys), -1e9)
        np.minimum.at(low, key, np.minimum.reduceat(pz, cut)); np.maximum.at(high, key, np.maximum.reduceat(pz, cut))
        self._wr_step = (s[:, 1:] * t[:, 2:3]).sum(0); self._last = (t, s)
        for k in np.flatnonzero(t[:, 4]).tolist():           # the pairs the task's hook wants, point by point
            n0, n1 = self._bodies[ids[k]]; a, b = int(cut[k]), int(cut[k] + n[k])
            points = [((x, y, z), (u, v, w)) for x, y, z, u, v, w in pts[a:b].tolist()]
            if anchors is None:
                self._contact_hook(self, n0, n1, points)
            else:
                a, b = int(pairs[k, 4]), int(pairs[k, 4] + pairs[k, 5])
                self._contact_hook(self, n0, n1, points, friction=[((x, y, z), (u, v, w)) for x, y, z, u, v, w in anchors[a:b].tolist()])
        names = list(self._keys)
        sums = [np.bincount(key, s[:, 0]).tolist(), low.tolist(), high.tolist()] + [np.bincount(key, t[:, 1] * s[:, i]).tolist() for i in (1, 2, 3)]
        self._count_step({names[j]: [v[j] for v in sums] for j in dict.fromkeys(key.tolist())})

    def _read_contacts_fast(self):
        """Like _read_contacts, but (1) the pair force of two named bodies is the TOTAL over all their shape pairs in the
        step (the default path takes the largest single shape pair, which under-reads multi-hull printed tools on
        multi-hull parts, so guarded stops pushed several times harder than stop_on_contact_N), (2) explicit component
        indexing instead of numpy/tuple() on carb.Float3, (3) a collider-id -> name cache, and (4) point lists only for
        the pairs the task hook wants."""
        from pxr import PhysicsSchemaTools
        if self._friction_anchors:
            headers, data, anchors = self.sim_if.get_full_contact_report()
        else:
            headers, data = self.sim_if.get_contact_report(); anchors = None
        cn = self._cname; hook = self._contact_hook; wants = self._hook_wants; sqrt = math.sqrt
        stp = {}; self._wr_step = np.zeros(6)
        for h in headers:
            n = h.num_contact_data
            if n == 0:
                continue
            i0 = h.collider0; i1 = h.collider1
            n0 = cn.get(i0)
            if n0 is None: n0 = cn[i0] = self.name_of(str(PhysicsSchemaTools.intToSdfPath(i0)))
            n1 = cn.get(i1)
            if n1 is None: n1 = cn[i1] = self.name_of(str(PhysicsSchemaTools.intToSdfPath(i1)))
            side = -1.0 if n0 > n1 else 1.0                  # the reported impulse acts on collider0; per pair we keep the force on the first name
            r0, r1 = self._wrench_side(n0), self._wrench_side(n1)
            if r0 != r1:                                     # one side is the robot: its share of the wrist wrench
                sg = -1.0 if r1 else 1.0                     # the reported impulse acts on collider0 (measured: pressing down reads +z)
                off = h.contact_data_offset; w = self._wr_step
                for i in range(off, off + n):
                    d = data[i]; im = d.impulse; ps = d.position
                    fx = sg * float(im[0]) / DT; fy = sg * float(im[1]) / DT; fz = sg * float(im[2]) / DT
                    px = float(ps[0]); py = float(ps[1]); pz = float(ps[2])
                    w[0] += fx; w[1] += fy; w[2] += fz
                    w[3] += py * fz - pz * fy; w[4] += pz * fx - px * fz; w[5] += px * fy - py * fx
            if n0 > n1: n0, n1 = n1, n0
            key = n0 + "|" + n1
            want = hook is not None and (wants is None or wants(n0, n1))
            imp = 0.0; zmin = 1e9; zmax = -1e9; pts = [] if want else None; vx = vy = vz = 0.0
            off = h.contact_data_offset
            for i in range(off, off + n):
                d = data[i]; im = d.impulse; ps = d.position
                ix = float(im[0]); iy = float(im[1]); iz = float(im[2]); pz = float(ps[2])
                imp += sqrt(ix * ix + iy * iy + iz * iz); vx += ix; vy += iy; vz += iz
                if pz < zmin: zmin = pz
                if pz > zmax: zmax = pz
                if want: pts.append(((float(ps[0]), float(ps[1]), pz), (ix, iy, iz)))
            if want:
                if anchors is None:
                    hook(self, n0, n1, pts)
                else:
                    fr = []
                    fo = h.friction_anchors_offset
                    for i in range(fo, fo + h.num_friction_anchors_data):
                        fa = anchors[i]; im = fa.impulse; ps = fa.position
                        fr.append(((float(ps[0]), float(ps[1]), float(ps[2])), (float(im[0]), float(im[1]), float(im[2]))))
                    hook(self, n0, n1, pts, friction=fr)
            g = stp.get(key)
            if g is None: g = stp[key] = [imp, zmin, zmax, side * vx, side * vy, side * vz]
            else:
                g[0] += imp; g[3] += side * vx; g[4] += side * vy; g[5] += side * vz
                if zmin < g[1]: g[1] = zmin
                if zmax > g[2]: g[2] = zmax
        self._count_step(stp)

    def _count_step(self, stp):
        self._step_pairs = stp
        for key, (imp, zmin, zmax, vx, vy, vz) in stp.items():      # pair force = total over all shape pairs of the two bodies in this step
            a = self.contact_acc.get(key)
            if a is None: a = self.contact_acc[key] = {"force_max_N": 0.0, "z_min": 1e9, "z_max": -1e9, "steps": 0}
            f = imp / DT
            if f > a["force_max_N"]: a["force_max_N"] = f
            if zmin < a["z_min"]: a["z_min"] = zmin
            if zmax > a["z_max"]: a["z_max"] = zmax
            a["steps"] += 1
            t = self.contact_tick.get(key)
            if t is None: t = self.contact_tick[key] = {"force_max_N": 0.0, "z_min": 1e9, "net": [0.0, 0.0, 0.0]}
            if f > t["force_max_N"]: t["force_max_N"] = f
            w = t["net"]; w[0] += vx / DT; w[1] += vy / DT; w[2] += vz / DT
            if zmin < t["z_min"]: t["z_min"] = zmin

    def contacts_window_reset(self):
        self.contact_acc = {}

    def _wrist_add(self, n0, n1, points):
        r0, r1 = self._wrench_side(n0), self._wrench_side(n1)
        if r0 == r1:
            return
        sg = -1.0 if r1 else 1.0                             # the reported impulse acts on collider0 (as in the fast path)
        w = self._wr_step
        for (px, py, pz), (ix, iy, iz) in points:
            fx, fy, fz = sg * ix / DT, sg * iy / DT, sg * iz / DT
            w[0] += fx; w[1] += fy; w[2] += fz
            w[3] += py * fz - pz * fy; w[4] += pz * fx - px * fz; w[5] += px * fy - py * fx

    def _wrench_side(self, name):
        """Is contact body `name` part of the robot whose wrist sensor this is (its links, fingers or tool)?"""
        return _robot(name)

    def wrist_wrench(self):
        """Contact force on the hand, fingers and tool (N, world frame) and its torque about the wrist flange (N m),
        averaged over the last 1/30 s: what a wrist force/torque sensor reads, without the tool's own weight."""
        if not self._wr_hist:
            return np.zeros(3), np.zeros(3)
        w = np.mean(np.asarray(self._wr_hist), axis=0)
        f, m0 = w[:3], w[3:]
        p = self.hand_pose()[0]
        return f, m0 - np.cross(p, f)

    # ------------------------------------------------------------------ state
    def part_state(self, k):
        p, q = self.parts[k].get_world_pose()
        s = {"pos": np.asarray(p, float).tolist(), "quat_wxyz": np.asarray(q, float).tolist()}
        if self._v050:
            s["linvel"], s["angvel"] = self._speeds.get(k, ([0.0] * 3, [0.0] * 3))
        else:
            s["linvel"] = np.asarray(self.parts[k].get_linear_velocity(), float).tolist()
            s["angvel"] = np.asarray(self.parts[k].get_angular_velocity(), float).tolist()
        return s

    def _measure_speeds(self, t, parts):
        """Speeds of the workpieces (tasks synced for 0.5.0): how far each one moved and turned since the last sample of
        the record, 1/30 s earlier. The solver's own velocity of a part at rest can read up to 20 mm/s when a joint or
        two contacts hold it, and a limit on it then fails a part that does not move at all."""
        last = self.trace[-1] if self.trace else None
        dt = t - last["t"] if last else 0.0
        for k, s in parts.items():
            v, w = np.zeros(3), np.zeros(3)
            a = last["parts"].get(k) if last and 0 < dt < 0.05 else None
            if a:
                v = (np.asarray(s["pos"]) - np.asarray(a["pos"])) / dt
                w1, u1 = s["quat_wxyz"][0], np.asarray(s["quat_wxyz"][1:])
                w0, u0 = a["quat_wxyz"][0], -np.asarray(a["quat_wxyz"][1:])
                c, u = w1 * w0 - float(u1 @ u0), w1 * u0 + w0 * u1 + np.cross(u1, u0)   # the turn since then
                if c < 0: c, u = -c, -u
                n = float(np.linalg.norm(u))
                w = u * ((2 * math.atan2(n, c) / n if n > 1e-9 else 2.0) / dt)
            self._speeds[k] = (v.tolist(), w.tolist())
            s["linvel"], s["angvel"] = self._speeds[k]

    def hand_pose(self):
        p, q = self.robot.end_effector.get_world_pose()
        return np.asarray(p, float), np.asarray(q, float)

    def tcp_z(self, tool=None):
        return S.TOOLS_PUBLIC_TCP[tool or self.tool]

    def tcp_vec(self, tool=None):
        """The tool's working point in the hand frame: a printed flange tool's full tcp_mm (x, y, z); for every other
        tool a point on the hand's axis."""
        t = tool or self.tool
        x, y = S.TOOLS_TCP_XY.get(t, (0.0, 0.0))
        return np.array([x, y, S.TOOLS_PUBLIC_TCP[t]])

    def tcp(self):
        p, q = self.hand_pose()
        return p + quat_to_mat(q) @ self.tcp_vec()

    def jaw_opening(self):
        q = np.asarray(self.robot.get_joint_positions(), float)
        if TOOL_KIND[self.tool] != "fingers": return None
        return float(q[7] + q[8] + JAW_OFFSET[self.tool])

    def snapshot_state(self):
        p, q = self.hand_pose(); t = round(float(self.world.current_time), 5)
        parts = {k: self.part_state(k) for k in self.parts}
        if self._v050: self._measure_speeds(t, parts)
        return {"t": t, "phase": self.phase, "tool": self.tool,
                "q": np.asarray(self.robot.get_joint_positions(), float).round(6).tolist(), "q_cmd": self.cmd.round(6).tolist(),
                "hand_pos": p.round(6).tolist(), "hand_quat": q.round(6).tolist(), "tcp": self.tcp().round(6).tolist(),
                "jaw": self.jaw_opening(), "vacuum": self.vacuum, "attached": self.attached,
                "parts": parts, **self.task.extra_state(self),
                "contacts": {k: self._contact_row(v) for k, v in self.contact_tick.items()}}

    def _contact_row(self, v):
        """A contact pair in the 30 Hz record. F: the sizes of all contact forces between the two bodies added up, in the
        worst of the row's 8 physics steps. N (tasks synced for 0.5.0): the push of one body on the other, the size of the
        vector sum averaged over the 8 steps; a jammed or squeezed contact reads a high F and a small N."""
        r = {"F": round(v["force_max_N"], 3), "z": round(v["z_min"], 5)}
        if self._v050 and "net" in v:
            r["N"] = round(math.sqrt(sum(c * c for c in v["net"])) / LOG_EVERY, 3)
        return r

    def event(self, kind, **kw):
        e = {"t": round(float(self.world.current_time), 5), "frame": self.frame_count, "kind": kind, "phase": self.phase, **kw}
        self.events.append(e)
        self.log_fn("EVENT " + json.dumps(e, default=str), flush=True)
        return e

    # ------------------------------------------------------------------ stepping
    def step(self, n=1):
        from isaacsim.core.utils.types import ArticulationAction
        for _ in range(int(n)):
            self.ctrl.apply_action(ArticulationAction(joint_positions=self.cmd, joint_velocities=self.cmd_vel))
            self.world.step(render=False)
            self._read_contacts()
            self._wr_hist.append(self._wr_step)
            if len(self._wr_hist) > LOG_EVERY: del self._wr_hist[0]
            k = self.world.current_time_step_index
            if self.vacuum: self._suction_update(k % LOG_EVERY == 0)
            if k % LOG_EVERY == 0:
                self.trace.append(self.snapshot_state()); self.contact_tick_prev = self.contact_tick; self.contact_tick = {}
            if self.render is not None and k % FRAME_EVERY == 0:
                self.render(self); self.frame_count += 1

    def hold(self, seconds):
        self.cmd_vel[:] = 0.0
        self.step(int(round(seconds / DT)))
        if self.phase == "settle" and "settled" in self.H: self.H.pop("settled")()      # the scene has come to rest, before the program begins

    def chunk_to(self, q_new, steps=8, max_dq=1.0):
        """Advance one interpolation chunk toward joint target q_new with velocity feed-forward. A large joint
        change (e.g. the IK moved along the arm's null space) is time-scaled into sub-chunks of <= max_dq rad."""
        q_new = np.asarray(q_new, float)
        n = max(1, int(np.ceil(float(np.max(np.abs(q_new[:7] - self.cmd[:7]))) / max_dq)))
        q_from = self.cmd[:7].copy()
        for k in range(n):
            qk = q_from + (q_new[:7] - q_from) * (k + 1) / n; q0 = self.cmd[:7].copy()
            self.cmd_vel[:7] = (qk - q0) / (steps * DT)
            if not self._v050: self.cmd[:7] = qk; self.step(steps); continue      # the command at once at the end of the chunk: the hand trembled 30 times a second (3 m/s2 at 0.1 m/s), and what lay loose on a tool crept
            for i in range(steps):
                self.cmd[:7] = qk if i + 1 == steps else q0 + (qk - q0) * (i + 1) / steps; self.step(1)

    def settle(self, max_s=1.2, v_tol=0.002, stop=None):
        """Hold until the hand is (nearly) still: |v| < v_tol m/s, at most max_s. stop(): a guard, asked 30 times a second;
        True ends the settling at once (returns None)."""
        self.cmd_vel[:] = 0.0
        p_prev = self.hand_pose()[0]
        if stop is not None:
            for _ in range(int(max_s / (16 * DT))):
                for _ in range(2):
                    self.step(8)
                    if stop(): return None
                p = self.hand_pose()[0]
                if np.linalg.norm(p - p_prev) / (16 * DT) < v_tol:
                    return True
                p_prev = p
            return False
        for _ in range(int(max_s / (12 * DT))):
            self.step(12)
            p = self.hand_pose()[0]
            if np.linalg.norm(p - p_prev) / (12 * DT) < v_tol:
                return True
            p_prev = p
        return False

    # ------------------------------------------------------------------ kinematics
    def fk(self, q7):
        p, Rm = self.ik.get_kinematics_solver().compute_forward_kinematics("panda_hand", np.asarray(q7, float))
        return np.asarray(p, float), np.asarray(Rm, float)

    def ik_dls(self, hand_xyz, quat, q_seed, iters=25, lam=0.01):
        """Damped-least-squares IK from q_seed (minimal joint change: stays on the current null-space branch)."""
        if not hasattr(self, "_qlim"):
            self._qlim = np.asarray(self.robot._articulation_view.get_dof_limits())[0][:7]
        Rt = quat_to_mat(quat); x = np.asarray(hand_xyz, float); q = np.asarray(q_seed, float)[:7].copy()
        def err(qq):
            p, Rm = self.fk(qq); Re = Rt @ Rm.T
            return np.concatenate([x - p, 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])])
        e = err(q)
        for _ in range(iters):
            if np.linalg.norm(e[:3]) < 5e-5 and np.linalg.norm(e[3:]) < 5e-4:
                return q, True
            p0, R0 = self.fk(q); J = np.zeros((6, 7)); h = 1e-6
            for i in range(7):
                qi = q.copy(); qi[i] += h; pi, Ri = self.fk(qi); W = Ri @ R0.T
                J[:3, i] = (pi - p0) / h; J[3:, i] = 0.5 * np.array([W[2, 1] - W[1, 2], W[0, 2] - W[2, 0], W[1, 0] - W[0, 1]]) / h
            dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
            q = np.clip(q + dq, self._qlim[:, 0] + 1e-3, self._qlim[:, 1] - 1e-3)
            e = err(q)
        return q, bool(np.linalg.norm(e[:3]) < 2e-4 and np.linalg.norm(e[3:]) < 2e-3)

    def ik_joints(self, hand_xyz, quat, max_jump=0.5):
        """Lula IK seeded from the COMMANDED joints (then the measured ones; then relaxed tolerance); reject jumps
        > max_jump rad. (A damped-least-squares variant, ik_dls, is kept for reference but not used: on rotated
        instances it let the hand orientation drift.)"""
        ks = self.ik.get_kinematics_solver()
        seeds = [self.cmd[:7].copy(), np.asarray(self.robot.get_joint_positions(), float)[:7]]
        tried = []
        for tol in [(2e-4, 2e-3), (6e-4, 6e-3)]:
            for seed in seeds:
                q7, ok = ks.compute_inverse_kinematics("panda_hand", np.asarray(hand_xyz, float), np.asarray(quat, float), seed, tol[0], tol[1])
                jump = float(np.max(np.abs(np.asarray(q7, float)[:7] - self.cmd[:7]))) if q7 is not None else None
                tried.append((bool(ok), None if jump is None else round(jump, 3)))
                if ok and jump <= max_jump:
                    if jump > 0.08 and self._smooth:
                        # Lula jumped to another null-space branch: prefer a damped-least-squares step from the
                        # commanded joints (stays on the current branch)
                        qd, okd = self.ik_dls(hand_xyz, quat, self.cmd[:7])
                        if okd and float(np.max(np.abs(qd - self.cmd[:7]))) < 0.08:
                            q = self.cmd.copy(); q[:7] = qd
                            return q
                    q = self.cmd.copy(); q[:7] = np.asarray(q7, float)[:7]
                    return q
        self._ik_debug = {"tried": tried, "target": np.asarray(hand_xyz, float).round(4).tolist(), "quat": np.asarray(quat, float).round(4).tolist(),
                          "cmd": self.cmd[:7].round(3).tolist()}
        return None

    def held_now(self):
        held = {self.attached} if self.attached else set()
        for k, v in self.contact_tick_prev.items():
            if ("tool:" in k) and v["force_max_N"] > 0.5:
                held |= {p for p in PARTS if self._names(p, k)}
        return held

    def _jointed(self, parts):
        """Which of these parts does a joint still hold to something (a button, a lever, a screw in its thread)? The tool can
        press on such a part, but it does not carry it."""
        from pxr import UsdPhysics
        out = set()
        if not parts:
            return out
        for prim in self.stage.Traverse():
            if not prim.IsA(UsdPhysics.Joint): continue
            path = str(prim.GetPath())
            if path.startswith("/World/Franka") or path.startswith("/World/SuctionJoint") or path in self._gone: continue
            j = UsdPhysics.Joint(prim)
            if j.GetJointEnabledAttr().Get() is False: continue
            ends = [str(t) for r in (j.GetBody0Rel(), j.GetBody1Rel()) for t in r.GetTargets()]
            out |= {k for k in parts if any(e == PARTS[k] or e.startswith(PARTS[k] + "/") for e in ends)}
        return out

    def _fixed(self, parts):
        """Does a chain of joints tie one of these parts to something that is no part (a fixture, the bench)? A part whose joints lead only to other loose parts (a collar with its own
        captive nut) is carried with them."""
        return bool(parts) and self._tied(parts) is None

    @staticmethod
    def _dynamic(prim):
        from pxr import UsdPhysics
        b = UsdPhysics.RigidBodyAPI(prim); return bool(prim.HasAPI(UsdPhysics.RigidBodyAPI) and b.GetRigidBodyEnabledAttr().Get() is not False and not b.GetKinematicEnabledAttr().Get())

    def _tied(self, parts):
        """These parts and all that joints tie to them, or None if the chain leads to something that is no part, or to a part that cannot move by itself (a static or kinematic one)."""
        from pxr import Usd, UsdPhysics
        near = {}; whose = lambda t: next((k for k, v in PARTS.items() if t == v or t.startswith(v + "/")), None)
        for prim in self.stage.Traverse():
            path = str(prim.GetPath())
            if not prim.IsA(UsdPhysics.Joint) or path.startswith(("/World/Franka", "/World/SuctionJoint")) or path in self._gone: continue
            j = UsdPhysics.Joint(prim)
            if j.GetJointEnabledAttr().Get() is False: continue
            a, b = ([whose(str(t)) for t in r.GetTargets()] or [None] for r in (j.GetBody0Rel(), j.GetBody1Rel()))
            for x in a:
                for y in b: near.setdefault(x, set()).add(y); near.setdefault(y, set()).add(x)
        seen, todo = set(), list(parts)
        while todo:
            k = todo.pop()
            if k is None: return None
            if not any(self._dynamic(p) for p in Usd.PrimRange(self.stage.GetPrimAtPath(PARTS[k]))): return None
            if k not in seen: seen.add(k); todo += near.get(k, ())
        return seen

    def _guard(self, stop_force):
        """A guarded move's force check: () -> force that counts, and the parts that are held. What counts is the largest contact of the hand
        and tool with anything they do not already hold, and of a held part with everything else. A part the tool touches at
        the start counts as held. Tasks synced for 0.5.0: also the push on the hand and tool as a whole (the wrist sensor), a
        button or lever that is pressed included, unless the tool carries a loose part: the wrist feels every swing of a load (10 N
        at the start of a move of 0.1 m/s with 2.8 kg), so there the touches of the load count alone. What joints tie to it (the box
        of the lid that the tool holds) may stand on the bench: of its contacts only what is added since the start counts."""
        held = self.held_now(); tied = self._tied(held) if self._v050 and held else None; more = (tied or set()) - held; low = None

        def added():
            nonlocal low
            now = {k: math.sqrt(sum(c * c for c in v["net"])) / LOG_EVERY for k, v in self.contact_tick_prev.items() if "net" in v and any(n in more for n in k.split("|"))
                   and not any(n in tied or n.startswith(("tool:", "robot:")) for n in k.split("|") if n not in more) and not self._within(k, more)}
            low = now if low is None else {k: min(low.get(k, 0.0), f) for k, f in now.items()}
            return max((f - low[k] for k, f in now.items()), default=0.0)

        def check():
            own = held | {self.attached} if self._v050 and self.attached else held      # also what the cup takes on the way
            f = self.tool_contact_force(own, own | more)
            if more: f = max(f, added())
            return max(f, float(np.linalg.norm(self.wrist_wrench()[0]))) if self._v050 and tied is None else f
        if more: added()
        return held, check

    def _names(self, part, key):
        """Does the contact key "a|b" name this part? Before 0.4.1 a tool called after a part (cap_claw) counted as the
        part, and a guarded move that began in contact did not see its forces; tasks of those versions keep that."""
        return part in key.split("|") if self._whole_names else part in key

    def _within(self, key, parts):
        """Is this a contact between two of these parts (a jar and its lid, both held)? Tasks synced for 0.5.0."""
        return self._v050 and all(n in parts for n in key.split("|"))

    def tool_contact_force(self, exclude=(), group=()):
        """Guarded-move force (N) over the last 1/30 s from PhysX contact reports: contacts of the robot/tool
        with anything except the carried parts, plus contacts of the carried parts with anything except
        the robot/tool (e.g. plug touching the socket floor, plate touching the standoffs)."""
        f = 0.0
        for k, v in self.contact_tick_prev.items():
            robot_side = ("tool:" in k or "robot:" in k)
            held_side = any(self._names(p, k) for p in exclude)
            if (robot_side and not held_side) or (held_side and not robot_side and not self._within(k, group or exclude)):
                f = max(f, v["force_max_N"])
        return f

    def measured_yaw_tilt(self):
        """Yaw/tilt (deg) of the current hand orientation in the hand_quat() convention."""
        R = quat_to_mat(self.hand_pose()[1])
        yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        z = R[:, 2]
        if self._v050 and z[2] > -0.2:                                 # move_joints can hold the hand flat, or its tool upwards: there the x axis no longer shows the yaw. The yaw that leaves the least twist
            y = np.radians(np.arange(-180.0, 180.0, 1.0)); c, s_ = np.cos(y), np.sin(y)
            fit = c * R[0, 0] + s_ * R[1, 0] - z[2]; off = c * z[0] + s_ * z[1] + R[2, 0]      # of the rotation about the vertical and the tilt that comes with it: cos and sin of the tilt
            yaw = float(np.degrees(y[int(np.argmax(np.hypot(fit, off) + s_ * R[0, 1] - c * R[1, 1]))]))
        c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        tilt = math.degrees(math.atan2(c * z[0] + s_ * z[1], -z[2]))
        return yaw, tilt

    def _twist(self, yaw, tilt):
        """What the hand is turned by besides this yaw and tilt, as a rotation vector in the hand's frame (rad): a jam can twist it about a third axis."""
        E = quat_to_mat(hand_quat(yaw, tilt)).T @ quat_to_mat(self.hand_pose()[1]); w = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]]) / 2.0; n = float(np.linalg.norm(w))
        return w / n * math.atan2(n, (float(np.trace(E)) - 1.0) / 2.0) if n > 1e-9 else np.zeros(3)

    def sync_yaw(self, target_yaw=None):
        """Start interpolation from the MEASURED orientation (unwrapped toward the target).
        ROBODIY_LEGACY_YAW=1 reproduces the pre-fix harness (interpolate from the last commanded yaw)."""
        import os
        if os.environ.get("ROBODIY_LEGACY_YAW") == "1":
            return
        yaw, tilt = self.measured_yaw_tilt()
        if target_yaw is not None:
            yaw = target_yaw + ((yaw - target_yaw + 180.0) % 360.0 - 180.0)
        self._yaw, self._tilt = yaw, tilt

    def via_point(self, p0, p1, r_min=0.30, r_via=0.46):
        """If the straight hand path passes closer than r_min to the robot base axis, return a via point on
        a circle of radius r_via (between the two bearings, at the higher of the two heights), else None."""
        o = getattr(self, "base_xy", np.zeros(2))                      # about the base, wherever it stands
        a, b = np.asarray(p0[:2], float) - o, np.asarray(p1[:2], float) - o; d = b - a; L2 = float(d @ d)
        if L2 < 1e-6: return None
        t = max(0.0, min(1.0, float(-(a @ d)) / L2)); c = a + t * d
        if np.linalg.norm(c) >= r_min: return None
        a0, a1 = math.atan2(a[1], a[0]), math.atan2(b[1], b[0])
        da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
        am = a0 + da / 2
        return np.array([o[0] + r_via * math.cos(am), o[1] + r_via * math.sin(am), max(p0[2], p1[2], self.base_z + 0.30)])

    def _past_base(self, p0, p1):
        """How near the straight way of the hand from p0 to p1 comes to the axis of the arm's base, and how near the nearer of its ends is (m)."""
        o = np.asarray(self.base_xy, float); a, b = np.asarray(p0[:2], float) - o, np.asarray(p1[:2], float) - o; d = b - a; L2 = float(d @ d)
        t = 0.0 if L2 < 1e-9 else float(np.clip(-(a @ d) / L2, 0.0, 1.0))
        return float(np.linalg.norm(a + t * d)), float(min(np.linalg.norm(a), np.linalg.norm(b)))

    def _round_the_base(self, goal_hand, yaw_deg, tilt_deg, speed, held):
        """The straight way of a plain move leads through the arm's own base, or so close by it that the arm cannot make it: the hand goes round it, by way of a point 46 cm from
        its axis (of two, if the way to that point leads too close by the base as well). Only if the tool touches nothing but what it holds, the whole load is above the fixtures, and it
        passes above the tool station's rim. Returns the places of the TCP there, or None: it stayed where it was."""
        p0, q = self.hand_pose(); via = self.via_point(p0, goal_hand)
        if via is None or self._touching(held, True): return None
        pts, tv = self._tool_points(held), self.tcp_vec()
        if float((p0 + pts @ quat_to_mat(q).T)[:, 2].min()) < float(self.spec["clear_top_z"]) + 0.01: return None
        y, t = self.measured_yaw_tilt(); turn = (yaw_deg - y + 180.0) % 360.0 - 180.0; y1, t1 = y + turn / 2.0, (t + tilt_deg) / 2.0
        low = float(via[2]) + float((pts @ quat_to_mat(hand_quat(y1, t1)).T)[:, 2].min()); via = np.array([via[0], via[1], float(via[2]) + max(0.0, float(self.spec["clear_top_z"]) + 0.01 - low)])
        way = [(p0, y, t), (via, y1, t1), (np.asarray(goal_hand, float), y + turn, tilt_deg)]; more = self.via_point(p0, via)      # _move_hand_abs goes by way of this one
        if more is not None: way.insert(1, (more, y + turn / 4.0, t1))
        rim = lambda p, a, b: self._above(p + pts @ quat_to_mat(hand_quat(a, b)).T, fixtures=False); least = min(0.0, max(-0.01, rim(*way[0])), rim(*way[-1]))      # a goal lower than the rim is the caller's choice
        for (pa, ya, ta), (pb, yb, tb) in zip(way[:-1], way[1:]):
            n = int(math.ceil(float(np.linalg.norm(pb - pa)) / 0.01)) + 1
            if any(rim(pa + (pb - pa) * u, ya + (yb - ya) * u, ta + (tb - ta) * u) < least - 1e-6 for u in np.linspace(0.0, 1.0, n)): self._rim = True; return None
        self._yaw, self._tilt = y, t; self._move_hand_abs(via, y1, speed, tilt_deg=t1)
        if float(np.linalg.norm(self.hand_pose()[0] - via)) >= 0.02: return None
        return [p + quat_to_mat(hand_quat(a, b)) @ tv for p, a, b in way[1:-2]] + [self.tcp()]

    def move_tcp(self, tcp_xyz, yaw_deg=0.0, tilt_deg=0.0, speed=0.10, settle=0.25, servo=True, stop_force=None):
        """Straight-line TCP motion at <= speed (m/s) with IK at 30 Hz; final small Cartesian servo corrections.
        stop_force (N): guarded move -- stop as soon as the tool/hand contact force exceeds it."""
        if self._v050:
            return self._straight_move(np.asarray(tcp_xyz, float), float(yaw_deg), float(tilt_deg), speed, settle, servo, stop_force)
        quat = hand_quat(yaw_deg, tilt_deg)
        R = quat_to_mat(quat)
        goal_hand = np.asarray(tcp_xyz, float) - R @ self.tcp_vec()
        self.sync_yaw(yaw_deg)
        p0, q0 = self.hand_pose()
        via = self.via_point(p0, goal_hand) if stop_force is None else None
        if via is not None:
            cy, ct = getattr(self, "_yaw", 0.0), getattr(self, "_tilt", 0.0)
            vy = cy + ((yaw_deg - cy) / 2.0)
            self._move_hand_abs(via, vy, speed, tilt_deg=ct + (tilt_deg - ct) / 2.0)
            p0, q0 = self.hand_pose()
        # interpolate yaw/tilt via slerp-free small steps: recompute quat along the path
        cur_yaw, cur_tilt = getattr(self, "_yaw", 0.0), getattr(self, "_tilt", 0.0)
        dist = float(np.linalg.norm(goal_hand - p0)); dang = max(abs(yaw_deg - cur_yaw), abs(tilt_deg - cur_tilt))
        T = max(dist / max(speed, 1e-3), dang / 45.0, 0.2)
        n = max(1, int(round(T * 30)))
        q = None
        held = self.held_now() if stop_force is not None else set()
        for j in range(n):
            u = (j + 1) / n; u = u * u * (3 - 2 * u)
            qq = hand_quat(cur_yaw + (yaw_deg - cur_yaw) * u, cur_tilt + (tilt_deg - cur_tilt) * u)
            q = self.ik_joints(p0 + (goal_hand - p0) * u, qq)
            if q is None and stop_force is None:
                # free-space transit with no continuous IK branch: re-plan as a joint-space move to the goal pose
                r = self.joint_space_to(goal_hand, quat)
                if r is not None:
                    self._yaw, self._tilt = yaw_deg, tilt_deg
                    self.settle(1.2)
                    err = goal_hand - self.hand_pose()[0]
                    return {"reached": bool(np.linalg.norm(err) < 0.003), "error_mm": round(float(np.linalg.norm(err)) * 1000, 2), "note": "joint-space re-plan"}
            if q is None:
                self.event("ik_fail", target=(p0 + (goal_hand - p0) * u).tolist(), debug=getattr(self, "_ik_debug", None))
                return {"reached": False, "reason": "IK failed (pose unreachable)", "error_mm": None}
            self.chunk_to(q)
            lag = float(np.linalg.norm(p0 + (goal_hand - p0) * u - self.hand_pose()[0])) if stop_force is not None else 0.0
            f_now = self.tool_contact_force(held) if stop_force is not None else 0.0
            if stop_force is not None and (f_now > stop_force or (lag > 0.025 and j > 2)):
                # guarded stop: freeze at the measured configuration (small back-off of 0.5 mm)
                why = "force" if f_now > stop_force else "tracking_lag"
                qm = np.asarray(self.robot.get_joint_positions(), float)
                qb = self.ik_joints(self.hand_pose()[0] - R @ np.array([0, 0, 0.0005]), quat)
                self.cmd[:7] = (qb if qb is not None else qm)[:7]; self.cmd_vel[:] = 0.0
                self._yaw, self._tilt = cur_yaw + (yaw_deg - cur_yaw) * u, cur_tilt + (tilt_deg - cur_tilt) * u
                self.hold(settle)
                err = goal_hand - self.hand_pose()[0]
                self.event("guarded_stop", force_N=round(f_now, 2), stopped_by=why, lag_mm=round(lag * 1000, 2), held=sorted(held), remaining_mm=round(float(np.linalg.norm(err)) * 1000, 2))
                return {"reached": False, "stopped_on_contact": True, "stopped_by": why, "contact_force_N": round(f_now, 2), "tracking_lag_mm": round(lag * 1000, 2),
                        "remaining_mm": round(float(np.linalg.norm(err)) * 1000, 2)}
        self._yaw, self._tilt = yaw_deg, tilt_deg
        self.settle(max(settle, 0.3) + 0.9)
        err = goal_hand - self.hand_pose()[0]
        if servo:  # joint-encoder FK servo: re-aim (after settling) to cancel the static tracking error
            aim = goal_hand.copy()
            for _ in range(3):
                err = goal_hand - self.hand_pose()[0]
                if np.linalg.norm(err) < 2e-4: break
                aim = aim + 0.9 * err
                q = self.ik_joints(aim, quat)
                if q is None: break
                self.cmd[:7] = q[:7]; self.settle(0.8)
            err = goal_hand - self.hand_pose()[0]
        return {"reached": bool(np.linalg.norm(err) < 0.003), "error_mm": round(float(np.linalg.norm(err)) * 1000, 2)}

    def joint_space_to(self, goal_hand, quat, qdot=0.8):
        """Solve the goal pose with several seeds (any branch) and move there in joint space (free-space only)."""
        ks = self.ik.get_kinematics_solver()
        home = np.array([0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785])
        best = None
        for seed in [self.cmd[:7].copy(), np.asarray(self.robot.get_joint_positions(), float)[:7], home, home + np.array([0, 0, 0, 0, 0, 0, -1.57]), home + np.array([0, 0, 0, 0, 0, 0, 1.57])]:
            q7, ok = ks.compute_inverse_kinematics("panda_hand", np.asarray(goal_hand, float), np.asarray(quat, float), seed, 4e-4, 4e-3)
            if ok:
                d = float(np.max(np.abs(np.asarray(q7, float)[:7] - self.cmd[:7])))
                if best is None or d < best[0]: best = (d, np.asarray(q7, float)[:7])
        if best is None:
            return None
        q0 = self.cmd[:7].copy(); T = max(best[0] / qdot, 0.5); n = max(1, int(round(T * 30)))
        self.event("joint_space_replan", max_joint_change_rad=round(best[0], 3), duration_s=round(T, 2))
        for k in range(n):
            u = (k + 1) / n; u = u * u * (3 - 2 * u)
            self.chunk_to(q0 + (best[1] - q0) * u)
        return True

    # ------------------------------------------------------------------ straight moves of tasks synced for 0.5.0
    def _to_base(self):
        """4x4: from the world into the frame of the active arm's base"""
        p, q = self.robot.get_world_pose(); B = np.eye(4)
        B[:3, :3] = quat_to_mat(np.asarray(q, float)); B[:3, 3] = np.asarray(p, float)
        return np.linalg.inv(B)

    def _tool_points(self, held=()):
        """Points in the hand frame (m) that show how far the hand's load reaches: its flange, the TCP, the corners of a printed
        tool's bounding box and of the loose parts it holds."""
        pts = [np.zeros(3), self.tcp_vec()]; par = self.printed.get(self.tool)
        if par and par.get("bbox_mm"):
            (x0, y0, z0), (x1, y1, z1) = np.asarray(par["bbox_mm"], float) / 1000.0
            pair = par["mount"] == "finger_pair"; dz = 0.0584 if pair else 0.066
            if pair: y1 = y1 + 0.04; y0 = -y1                          # both fingers, open
            pts += [np.array([x, y, z + dz]) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
        ph, qh = self.hand_pose(); Rh = quat_to_mat(qh)
        for k in held:
            if k not in self._part_box:
                from pxr import Usd, UsdGeom
                r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"]).ComputeUntransformedBound(self.stage.GetPrimAtPath(PARTS[k])).ComputeAlignedRange()
                self._part_box[k] = None if r.IsEmpty() else (np.asarray(r.GetMin(), float), np.asarray(r.GetMax(), float))
            if self._part_box[k] is None: continue
            lo, hi = self._part_box[k]; pp, pq = self.parts[k].get_world_pose(); Rp = quat_to_mat(np.asarray(pq, float))
            pts += [Rh.T @ (np.asarray(pp, float) + Rp @ np.array([x, y, z]) - ph) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
        return np.array(pts)

    def _touching(self, held, high=False):
        """Does the hand or its tool touch anything but the loose parts it holds, or one of these anything but what lies on it (a key in its lock, a plug in its socket; not
        the eggs on a tray)? high: the whole load is above the fixtures, so for the held parts only the other arm counts."""
        pairs = [(k.split("|"), self._mine(k)) for k, v in self.contact_tick_prev.items() if v["force_max_N"] > 0.5]
        if any(mine and not any(n in held for n in p) for p, mine in pairs) or self._jointed(held): return True
        rest = [p for p, mine in pairs if not mine]; on = [p for p in rest if any(n in held for n in p) and not all(n in held for n in p)]
        if high: on = [p for p in on if any(n.startswith(("tool:", "robot:")) for n in p)]
        if not on or not any(n in PARTS for p in on for n in p if n not in held): return bool(on)
        load = set(PARTS) - self._jointed(set(PARTS) - set(held))                                    # parts that move along: they touch only one another and the arm
        while True:
            out = {n for p in rest for n in p if n in load and n not in held and any(x not in load for x in p)}
            if not out: return any(n not in load for p in on for n in p)
            load -= out

    def _next_to(self, held):
        """Is the tool, or a part that it holds, within a millimetre or two of anything else, with or without a force (a blade in a slot after a guarded stop, when the arm no
        longer pushes)? PhysX lists such pairs with 0 N."""
        own = lambda n: n in held or n.startswith(("tool:", "robot:"))
        return any((self._mine(k) or any(n in held for n in k.split("|"))) and not all(map(own, k.split("|"))) for k in self.contact_tick_prev)

    def _mine(self, key):
        """Does this contact involve the (active) arm or its tool?"""
        return "tool:" in key or "robot:" in key

    def _clear_of_arm(self, points):
        """With two arms: do these points (world, m; from the elbow to the tool) keep away from the other arm?"""
        return True

    def _above(self, X, fixtures=True):
        """How far the lowest of these points (world, m) is above what may stand below it, 1 cm to spare: the tallest fixture; over the tool station: its rim, too. fixtures False: the rim alone."""
        h = X[:, 2] - (float(self.spec["clear_top_z"]) + 0.01) if fixtures else np.full(len(X), 1e9); st = self.spec.get(getattr(self, "station_key", None) or "station")
        if st: h = np.where((np.abs(X[:, :2] - np.asarray(st["center_xy"], float)) < np.asarray(st["opening"], float) / 2 + 0.04).all(axis=1), np.minimum(h, X[:, 2] - float(st["top_z"]) - 0.01), h)
        return float(h.min())

    def _harmless(self, pts, pose, W):
        """(ua, qa, ub, qb) -> may the arm change its configuration from joints qa (at pose(ua)) to qb (at pose(ub)) in joint space? Only if every point of the hand's load
        (pts) stays within 5 mm of its place on the line, or everything from the elbow to the tool stays above the tallest fixture (over the tool station: above its rim); and never near
        the other arm."""
        def check(ua, qa, ub, qb):
            n = max(2, int(math.ceil(float(np.max(np.abs(qb - qa))) / 0.1))); off, low = 0.0, 1e9
            for i in range(n + 1):
                T, _, P = K.fk(qa + (qb - qa) * i / n); T = W @ T; X = T[:3, 3] + pts @ T[:3, :3].T; p, R_ = pose(ua + (ub - ua) * i / n)
                L = P[3:] @ W[:3, :3].T + W[:3, 3]
                off = max(off, float(np.linalg.norm(X - p - pts @ R_.T, axis=1).max())); low = min(low, self._above(X), self._above(L))
                if (off > 0.005 and low < 0.0) or not self._clear_of_arm(np.vstack([L, X])): return False
            return True
        return check

    def _floor(self):
        """Elbow and wrist are better kept above this height (m above the arm's base): 7 cm over the tallest fixture."""
        return float(self.spec["clear_top_z"]) + 0.07 - self.base_z

    def _steps(self, pose, length, turn, seconds, pts=None, free=None):
        """The joint path for a line of the hand, pose(u) -> (position, matrix) in the world for u from 0 to 1, as [(u, joints)] at 30 Hz: (path, complete?). First
        with the arm as it is bent now; where that ends at a limit, by any way through its configurations that keeps the hand on the line (franka_kin.route). pts (points
        of the hand's load): one change of the arm's configuration off the line is allowed where it does no harm (_harmless). free (the same points; the tool is empty and
        touches nothing): the arm also leaves an awkward posture (franka_kin.avoid), by a change if need be. With a load it does not: a change tilts and swings what the
        hand carries (five containers that hung level on a hook were spread by 42 mm, on a line that could be driven)."""
        B = self._to_base(); W = np.linalg.inv(B); q0 = self.cmd[:7].copy(); floor = self._floor(); self._changed = False

        def base(u):
            p, R_ = pose(u); return B[:3, :3] @ p + B[:3, 3], B[:3, :3] @ R_
        if pts is None:
            n = max(1, int(round(30.0 * seconds))); us = [(j + 1) / n for j in range(n)]; us = [u * u * (3 - 2 * u) for u in us]
            path, done = K.follow(q0, [base(u) for u in us])
            if done and (free is None or K.avoid(path[-1], floor) < 0.5): return list(zip(us, path)), True
        ok = pts if pts is not None else free if free is not None and done else None
        way, change = K.route(q0, base, int(np.clip(math.ceil(max(length / 0.03, turn / 8.0)), 3, 60)), None if ok is None else self._harmless(ok, pose, W), floor, better=pts is None and ok is not None)
        if pts is None and done and (change == -1 or K.avoid(way[-1][1], floor) > K.avoid(path[-1], floor) - 0.3): return list(zip(us, path)), True
        if change == -1 and pts is None and path and us[len(path) - 1] > way[-1][0] + 0.02: way = [(0.0, q0)] + list(zip(us, path))      # a line that cannot be finished: the way that gets further
        if len(way) < 2: return [], False
        steps = K.timed(way, base, seconds, None if change == -1 else change, load=ok, v=self._speed); self._changed = change is not None and change >= 0
        if self._changed:                                              # how far the hand leaves its line, leans and turns (about its own axis) in the change, for the reply
            D = [(T[:3, 3] - p, R_.T @ T[:3, :3]) for T, (p, R_) in ((K.fk(q)[0], base(u)) for u, q in steps[::3] + steps[-1:])]
            self._off_line = (1000 * max(float(np.linalg.norm(d)) for d, _ in D), max(math.degrees(math.acos(max(-1.0, min(1.0, float(E[2, 2]))))) for _, E in D),
                              max(abs(math.degrees(math.atan2(E[1, 0] - E[0, 1], E[0, 0] + E[1, 1]))) for _, E in D))
        if change is None and max(float(np.linalg.norm(K.fk(q)[0][:3, 3] - base(u)[0])) for u, q in steps[::2] + steps[-1:]) > 0.003: return [], False
        return steps, change != -1

    def _from_where_it_is(self):
        """A move that something held back (a stop, a jam) has left the command far ahead of the arm. The next move starts where the arm is, as after a guarded stop."""
        qm = np.asarray(self.robot.get_joint_positions(), float)[:7]
        if float(np.max(np.abs(qm - self.cmd[:7]))) > 0.1:
            self.cmd[:7] = qm; self.cmd_vel[:] = 0.0

    def _eased(self, steps, load=False):
        """(index, u, joints on the path, joints to command) for each step. At the start the command is often ahead of the arm (it still pushes, or holds itself up against its own sag):
        that rest fades within the first 0.3 s. Dropped at once, it let the arm spring back by up to 4 mm at the start of every move out of a contact. load: it is the weight of what the
        hand carries, so it stays (a dome of 2.8 kg sank by 13 mm at the start of a move of 10 mm/s)."""
        d = self.cmd[:7] - steps[0][1] if steps else 0.0; m = min(len(steps), 9)
        for j, (u, q7) in enumerate(steps):
            x = 1.0 if load else max(0.0, 1.0 - (j + 1) / m); yield j, u, q7, q7 + d * x * x * (3 - 2 * x)

    def _paced(self, steps):
        """The steps of _eased, slower where a joint would have to turn faster than three quarters of what the arm can (2.175 rad/s; the three wrist joints 2.61 rad/s): near its limit it falls behind and
        the tool leaves the line (a plain lift, close to a posture with the shoulder's axes in line, went 8 mm sideways and tore a part off a suction cup)."""
        L = list(steps)
        if not L: return
        lim = 0.75 * np.array([2.175] * 4 + [2.61] * 3) / 30.0; P = [(L[0][1], L[0][2], self.cmd[:7].copy())] + [x[1:] for x in L]; N = len(L)

        def at(x):
            i = min(int(x), N); f = x - i
            return P[i] if f < 1e-9 else tuple(a + (b - a) * f for a, b in zip(P[i], P[i + 1]))
        x, j = 0.0, 0
        while x < N - 1e-9:
            d = min(1.0, N - x); here = at(x)[2]
            for _ in range(4):
                r = float(np.max(np.abs(at(x + d)[2] - here) / lim))
                if r <= 1.0 + 1e-6 or d < 0.02: break
                d /= r
            x = x + d if d < 1.0 else round(x + 1.0, 9)
            if abs(x - round(x)) < 1e-7: x = float(round(x))
            yield (j, *at(x)); j += 1

    def _straight_move(self, goal, yaw_deg, tilt_deg, speed, settle, servo, stop_force, went=None):
        """The TCP goes along the straight line to `goal` while the hand turns evenly. The joint path is worked out first (_steps). If the wrist's stop is in the way of
        the shorter turn, the hand turns the other way round, provided that the tool touches nothing and is slim or above the fixtures. If the arm has to change its
        configuration, it does so where that does no harm: at an end of the line that lies above the fixtures if need be a little higher. If all this does not help, the arm
        stays where it is and says why (a goal out of reach: it goes along the line as far as it can). A guard (stop_force, N) holds until the arm has settled. went: where
        the hand has just gone round the robot's base (_round_the_base) for this move."""
        self._from_where_it_is(); self._speed = max(float(speed), 0.10); tv = self.tcp_vec(); quat = hand_quat(yaw_deg, tilt_deg); goal_hand = goal - quat_to_mat(quat) @ tv
        held, force = self._guard(stop_force) if stop_force is not None else (self.held_now(), None)
        near, end = self._past_base(self.hand_pose()[0], goal_hand); self._near = near if near < end - 0.03 else 1.0; self._rim = False      # how close it passes by the base (1: it does not)

        def round_base():
            """The move by way of a point beside the base, if that may be: its reply, which says so."""
            p = self._round_the_base(goal_hand, yaw_deg, tilt_deg, speed, held) if stop_force is None and went is None else None
            if p is None: return None
            ats = ["({:.3f}, {:.3f}, {:.3f})".format(*x) for x in p]; at = ats[-1]; self.event("path_replan", how="round the robot's base", via=np.round(p[-1], 4).tolist())
            r = self._straight_move(goal, yaw_deg, tilt_deg, speed, settle, servo, None, went=at)
            r["note"] = f"the straight way leads through the robot's own base or too close by it: the hand went round it, by way of the TCP at {' and at '.join(ats)}" + ("; " + r["note"] if r.get("note") else "")
            if r.get("reason"): r["reason"] = r["reason"].replace("so it has not moved", f"so it stays on its way round the robot's base, with the TCP at {at}")
            return r
        if self._near < 0.20:
            r = round_base()
            if r is not None: return r
        y0, t0 = self.measured_yaw_tilt(); start, hand0 = self.tcp(), self.hand_pose()[0]; turn = (yaw_deg - y0 + 180.0) % 360.0 - 180.0
        dist = max(float(np.linalg.norm(goal - start)), float(np.linalg.norm(goal_hand - hand0)), 0.001); z_ok = float(self.spec["clear_top_z"]) + 0.01; twist = None

        def line(dy, up=0.0, high=(False, False), lean=None):
            """The hand's pose along the line. up (m): over the ends that are high (start, goal) it goes up by so much and comes down again; from one to the other at that height if both are.
            lean: another tilt at the end."""
            dt = (tilt_deg if lean is None else lean) - t0
            z = np.array([0.0, 0.0, up]); a, b = (start, 0.0), (goal, 1.0); up_a, up_b = (start + z, 0.0), (goal + z, 1.0)
            pts = [a, b] if not up else [a, up_a, up_b, b] if all(high) else [a, up_a, a, b] if high[0] else [a, b, up_b, b]
            d = [dist if p[1] != q[1] else up for p, q in zip(pts[:-1], pts[1:])]; way = sum(d); cut = np.concatenate([[0.0], np.cumsum(d) / way])

            def pose(u):
                k = min(int(np.searchsorted(cut, u, side="right")) - 1, len(d) - 1); f = min(1.0, (u - cut[k]) / (cut[k + 1] - cut[k])); (pa, ga), (pb, gb) = pts[k], pts[k + 1]; g = ga + (gb - ga) * f
                R_ = quat_to_mat(hand_quat(y0 + dy * g, t0 + dt * g))
                if twist is not None: R_ = R_ @ rot_vec(twist * (1.0 - u))
                return pa + (pb - pa) * f - R_ @ tv, R_
            a = max(abs(dy), abs(dt), 0.0 if twist is None else math.degrees(float(np.linalg.norm(twist)))); return pose, way, a, max(way / max(speed, 1e-3), a / 45.0, 0.2)

        note = why = None; ln = line(turn); free = not self._touching(held); pts = self._tool_points(held); empty = not held and not any(self._mine(k) and v["force_max_N"] > 0.02 for k, v in self.contact_tick_prev.items()); W = np.linalg.inv(self._to_base()); C = W @ K.fk(self.cmd[:7])[0]
        load = bool(free and held and np.linalg.norm(C[:3, 3] + C[:3, :3] @ tv - start) > 0.001)      # it touches nothing, so only the weight of what it holds bends the arm
        if np.linalg.norm(self._twist(y0, t0)) > math.radians(2.0):    # a jam has twisted the hand about a third axis: the line starts from where it really is, and the twist fades on the way
            twist = self._twist(y0, t0); ln = line(turn); steps, done = self._steps(*ln, free=pts if free and empty and stop_force is None else None)
            if done and not self._changed: note = f"untwisted: something had twisted the hand by {math.degrees(float(np.linalg.norm(twist))):.0f} deg; it turned back on the way"
            if not done: twist = None; ln = line(turn)
        if twist is None: steps, done = self._steps(*ln, free=pts if free and empty and stop_force is None else None)
        if done and self._changed: note = "joint-space re-plan: the arm changed its configuration on the way; the hand left its line by up to {:.0f} mm, leaned by up to {:.0f} deg and turned by up to {:.0f} deg".format(*self._off_line)
        lows = [float((p + pts @ R_.T)[:, 2].min()) for p, R_ in (ln[0](0.0), ln[0](1.0))]; high = tuple(z > z_ok for z in lows)
        if not done:
            part, slim = steps, float(np.max(np.linalg.norm(pts[:, :2], axis=1))) <= 0.06
            if abs(turn) >= 45.0 and (free and slim and not self._next_to(held) or all(high) and not self._touching(held, True)):
                ln = line(turn - math.copysign(360.0, turn)); steps, done = self._steps(*ln)
                if done: note = "turned the other way round: a wrist joint would have reached its stop on the shorter way"
            for up in [0.0] + ([0.1, 0.2, 0.3] if any(high) else []):
                if done: break
                ln = line(turn, up, high); steps, done = self._steps(*ln, pts=pts)
                if done: note = "joint-space re-plan: the arm changed its configuration on the way; the hand left its line by up to {:.0f} mm, leaned by up to {:.0f} deg and turned by up to {:.0f} deg".format(*self._off_line)
        if not done and self._near < 0.30:
            r = round_base()
            if r is not None: return r
        pose = ln[0]
        if not done:
            ln = line(turn); why, limit, steps = self._why_not(ln, part, turn, yaw_deg, line, tilt_deg)
            self.event("line_refused" if not steps else "line_ends", done_of_line=round(part[-1][0], 3) if part else 0.0, limit=limit); pose = ln[0]
        elif high[1] and self._blocked:
            more = self._make_ready(goal_hand, quat_to_mat(quat), steps[-1][1], pts)
            if more: steps = steps + [(1.0, q) for q in more]; note = (note + "; " if note else "") + "the arm changed its configuration: it can now make the move that it could not make before"

        def stopped(f_now, lag, R_):
            """Guarded stop: freeze where the arm is (small back-off of 0.5 mm along the tool)."""
            why = "force" if f_now > stop_force else "tracking_lag"; B = self._to_base()
            qm = np.asarray(self.robot.get_joint_positions(), float)[:7]
            qb, ok = K.solve(qm, B[:3, :3] @ (self.hand_pose()[0] - R_ @ np.array([0, 0, 0.0005])) + B[:3, 3], B[:3, :3] @ R_)
            self.cmd[:7] = qb if ok and float(np.max(np.abs(qb - qm))) < 0.25 else qm; self.cmd_vel[:] = 0.0
            n = int(round(settle / DT))
            for _ in range(n // 8):
                self.step(8)
                if force() > stop_force: self.cmd[:7] = np.asarray(self.robot.get_joint_positions(), float)[:7]      # something still pushes with more than the limit: give way to it
            self.step(n % 8); self._yaw, self._tilt = self.measured_yaw_tilt()
            rest = float(np.linalg.norm(goal - self.tcp())) * 1000
            self.event("guarded_stop", force_N=round(f_now, 2), stopped_by=why, lag_mm=round(lag * 1000, 2), held=sorted(held), remaining_mm=round(rest, 2))
            return {"reached": False, "stopped_on_contact": True, "stopped_by": why, "contact_force_N": round(f_now, 2), "tracking_lag_mm": round(lag * 1000, 2),
                    "remaining_mm": round(rest, 2), **({"note": note} if note else {})}

        if note: self.event("path_replan", how=note.split(":")[0], seconds=round(len(steps) / 30.0, 2))
        if stop_force is not None and steps and force() > 0.5 * stop_force:      # it still pushes from the move before: it lets go first, softly, and the guard starts with that
            q0 = self.cmd[:7].copy()
            for k in range(4): self.chunk_to(q0 + (steps[0][1] - q0) * (k + 1) / 4, max_dq=0.10)
            held, force = self._guard(stop_force)
        for j, u, q7, q_cmd in self._paced(self._eased(steps, load)):
            self.chunk_to(q_cmd, max_dq=0.10)                          # at most 3 rad/s: a joint that has to move further takes longer
            if stop_force is not None:
                lag = float(np.linalg.norm((W @ K.fk(q7)[0])[:3, 3] - self.hand_pose()[0])); f_now = force()
                if f_now > stop_force or (lag > 0.025 and j > 2):
                    return stopped(f_now, lag, pose(u)[1])
        self._yaw, self._tilt = (yaw_deg, tilt_deg) if done else self.measured_yaw_tilt()
        guard = (lambda: force() > stop_force) if stop_force is not None else None
        if self.settle(max(settle, 0.3) + 0.9, stop=guard) is None:
            return {**stopped(force(), 0.0, quat_to_mat(self.hand_pose()[1])), **({"reason": why} if why else {})}
        if servo and done:                                             # correct the aim (joint encoders), after settling
            aim = goal_hand.copy(); B = self._to_base(); R_ = B[:3, :3] @ quat_to_mat(quat)
            if load: C = K.fk(self.cmd[:7])[0]; aim, R_ = (W @ C)[:3, 3], C[:3, :3]      # the command that holds the load up
            aim0 = aim.copy()
            for _ in range(3):
                err = goal - self.tcp()
                if np.linalg.norm(err) < 2e-4: break
                aim = aim + 0.9 * err
                if self._v050 and np.linalg.norm(aim - aim0) > 0.025: aim = aim0 + (aim - aim0) * 0.025 / float(np.linalg.norm(aim - aim0))      # something holds the hand: when it comes free it must not shoot far past the goal
                q7, ok = K.solve(self.cmd[:7], B[:3, :3] @ aim + B[:3, 3], R_)
                if not ok or float(np.max(np.abs(q7 - self.cmd[:7]))) > 0.25: break
                self.chunk_to(q7, max_dq=0.02); self.cmd_vel[:] = 0.0  # at most 0.6 rad/s: no jerk
                if self.settle(0.8, stop=guard) is None:
                    return stopped(force(), 0.0, quat_to_mat(quat))
        err = float(np.linalg.norm(goal - self.tcp())); a = math.degrees(math.acos(float(np.clip((np.trace(quat_to_mat(quat).T @ quat_to_mat(self.hand_pose()[1])) - 1.0) / 2.0, -1.0, 1.0))))
        return {"reached": bool(done and err < 0.003), "error_mm": round(err * 1000, 2), **({"angle_error_deg": round(a, 1)} if a > 1.0 else {}), **({"note": note} if note else {}), **({"reason": why} if why else {})}

    def _why_not(self, ln, part, turn, yaw_deg, line, tilt_deg=0.0):
        """The arm cannot follow this line to its end: (why, in words for the caller; in short for the record; the steps to make all the same). It stays where it is; only
        when the goal is out of reach it goes as far as it can."""
        B = self._to_base(); pose, length, angle, _ = ln; base = lambda u: (B[:3, :3] @ pose(u)[0] + B[:3, 3], B[:3, :3] @ pose(u)[1])
        q = part[-1][1] if part else self.cmd[:7]; m = np.minimum(q - K.LO, K.HI - q); k = int(np.argmin(m)); at = f"joint {k + 1} reaches its limit" if m[k] < 0.06 else "the elbow has no way on"
        far = f"after {100 * part[-1][0]:.0f} % of the way" if part and part[-1][0] > 0.005 else "at the start"
        if not K.reachable(*base(1.0)):
            return "the arm cannot reach that pose" + ("; it went along the line as far as it could" if part else ""), "out of reach", part
        s = f"the arm cannot make this move in one go ({at} {far}), so it has not moved. "
        if self._near < 0.20:
            z = float(self.spec["clear_top_z"]); st = self.spec.get(getattr(self, "station_key", None) or "station"); rim = bool(st) and self._rim
            return s + "The straight way leads through the robot's own base" + (", and the way round it over the tool station" if rim else "") + f": raise the whole tool{' and what it holds' if rim else ''} above z = {(max(z, float(st['top_z'])) if rim else z) + 0.02:.2f} m first (from there it goes round the base by itself), or go round the base in two moves", "the robot's own base", []
        for d in (180.0, -180.0):                                       # the same grip, half a turn round: a tilted hand then leans the other way in its own frame
            t = turn + d if abs(turn + d) <= 180.0 else turn - d; lean = -tilt_deg if abs(tilt_deg) > 0.5 else None
            if self._steps(*line(t, lean=lean))[1]:
                s += f"With yaw_deg = {(yaw_deg + d + 180.0) % 360.0 - 180.0:.0f}" + (f" and tilt_deg = {lean:g}" if lean else "") + " (half a turn round) it can go to the same place. "; break
        W = int(np.clip(math.ceil(max(length / 0.03, angle / 8.0)), 3, 60)); z = float(self.spec["clear_top_z"])
        if abs(turn) >= 45.0 and self._steps(*line(turn - math.copysign(360.0, turn)))[1]:
            return s + f"The hand could turn the other way round, but the tool sticks out or touches something: raise the whole tool above z = {z:.2f} m and turn it there", at, []
        if K.entries(base, W, self._floor()):
            self._blocked = (pose, length, angle); p, R_ = self.hand_pose()[0], quat_to_mat(self.hand_pose()[1]); up = z + 0.02 - float((p + self._tool_points(self.held_now()) @ R_.T)[:, 2].min())
            if up > 0 and not self._steps(lambda u: (p + np.array([0.0, 0.0, up * u]), R_), up, 0.0, up / 0.1)[1]:
                return s + f"It could with another configuration of the arm, but it cannot go straight up from here to change to it (above z = {z:.2f} m): turn the hand back or tilt it less on the way up, or use move_joints", at, []
            return s + f"It can make it with another configuration of the arm: raise the whole tool above z = {z:.2f} m, where the arm changes to it, come back here and repeat the move", at, []
        return s + "No configuration of the arm can follow this line: take another yaw or tilt, or another way", at, []

    def _make_ready(self, p1, R1, q1, pts):
        """A move that was refused is waiting (_blocked), and the arm ends above the fixtures at the hand pose (p1, R1) with the joints q1: a change to a configuration from which it
        can go down to the start of that move and make it. [joints] at 30 Hz, or nothing if q1 will do or there is none."""
        pose, length, angle = self._blocked; B = self._to_base(); W = np.linalg.inv(B); p0, R0 = pose(0.0); d = float(np.linalg.norm(p1 - p0)); f = d / (d + length); w = K.rotvec(R0 @ R1.T); a = float(np.linalg.norm(w))

        def both(u):                                                   # from here to the start of the refused move, and along it
            if u >= f: return pose((u - f) / (1 - f))
            x = u / f; v = w * x; n = float(np.linalg.norm(v)); R_ = R1
            if n > 1e-9: k = v / n; X = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]]); R_ = (np.eye(3) + math.sin(n) * X + (1 - math.cos(n)) * X @ X) @ R1
            return p1 + (p0 - p1) * x, R_
        base = lambda g: (lambda u: (B[:3, :3] @ g(u)[0] + B[:3, 3], B[:3, :3] @ g(u)[1])); N = int(np.clip(math.ceil(max((d + length) / 0.03, (math.degrees(a) + angle) / 8.0)), 6, 60))
        if K.route(q1, base(both), N, None, self._floor())[1] is None:
            self._blocked = None; return []
        good = K.entries(base(both), N, self._floor()); q7s = good[::max(1, len(good) // 24)][:24]
        for up in (0.0, 0.1, 0.2, 0.3):
            lift = lambda u, up=up: (p1 + np.array([0.0, 0.0, up * min(1.0, 2 * u, 2 * (1 - u))]), R1); check = self._harmless(pts, lift, W)
            for q in sorted(q7s, key=lambda q: float(np.abs(q - q1).max())):
                if not up:
                    way, change = [(0.0, q1), (1.0, q)], 0
                    if not check(0.0, q1, 1.0, q): continue
                else:
                    a_, oka = K.follow(q1, [base(lift)(0.5 * (i + 1) / 10) for i in range(10)]); b_, okb = K.follow(q, [base(lift)(0.5 + 0.5 * (9 - i) / 10) for i in range(10)])
                    if not (oka and okb) or not check(0.5, a_[-1], 0.5, b_[-1]): continue
                    way = [(0.0, q1)] + [(0.5 * (i + 1) / 10, x) for i, x in enumerate(a_)]; change = len(way) - 1; way += [(0.5 + 0.05 * i, x) for i, x in enumerate(b_[::-1])] + [(1.0, q)]
                self._blocked = None; return [x for _, x in K.timed(way, base(lift), max(2 * up / 0.15, 0.3), change, load=pts, v=self._speed)]
        return []

    def set_jaw(self, opening, seconds=0.6):
        if TOOL_KIND[self.tool] != "fingers":
            return {"ok": False, "reason": f"tool {self.tool} has no jaws"}
        qf = max(0.0, min(0.04, (float(opening) - JAW_OFFSET[self.tool]) / 2))
        c0 = self.cmd[7:].copy(); n = max(1, int(round(seconds * 30)))
        for j in range(n):
            u = (j + 1) / n
            self.cmd_vel[7:] = (qf - c0) / (n * 8 * DT)
            for i in range(8 if self._v050 else 1):                    # evenly, as in chunk_to
                self.cmd[7:] = c0 + (qf - c0) * (u if not self._v050 or i == 7 else (j + (i + 1) / 8) / n); self.step(1 if self._v050 else 8)
        self.cmd_vel[:] = 0.0
        self.hold(0.2)
        return {"ok": True, "commanded_opening_m": round(2 * qf + JAW_OFFSET[self.tool], 5), "measured_opening_m": round(self.jaw_opening(), 5)}

    def apply_tool_drive(self, tid):
        av = self.robot._articulation_view
        me = np.asarray(av.get_max_efforts()).copy()
        me[..., 7:] = JAW_FORCE.get(tid, 70.0)
        av.set_max_efforts(me)

    # ------------------------------------------------------------------ suction (declared modeled vacuum)
    def seal_check(self):
        p, q = self.hand_pose(); R = quat_to_mat(q)
        cup = self.cups[self.tool]; rad = cup["radius"]
        axis = R @ np.array([0, 0, 1.0])           # cup axis, pointing out of the cup
        lip = p + R @ np.array([cup["center_xy"][0], cup["center_xy"][1], cup["lip_hand_z"]])
        u = R @ np.array([1.0, 0, 0]); v = R @ np.array([0, 1.0, 0])
        hits = []
        for k in range(SUCTION["rim_rays"]):
            a = 2 * math.pi * k / SUCTION["rim_rays"]
            o = lip + (u * math.cos(a) + v * math.sin(a)) * (rad - 0.0005) + axis * 0.0003 - axis * 0.004
            # start 4 mm inside the cup mouth along the axis, accept hits within max_gap of the lip plane
            hit = self.sq.raycast_closest(tuple(map(float, o)), tuple(map(float, axis)), 0.004 + 0.0003 + SUCTION["max_gap"] + 0.0005)
            if not hit or not hit.get("hit"):
                hits.append(None); continue
            coll = str(hit.get("collision", "")); body = self.name_of(coll)
            if body.startswith("tool:") or body.startswith("robot:"):
                # passed through own cup collider: recast from just beyond the lip
                o2 = lip + (u * math.cos(a) + v * math.sin(a)) * (rad - 0.0005) + axis * 0.0003
                hit = self.sq.raycast_closest(tuple(map(float, o2)), tuple(map(float, axis)), SUCTION["max_gap"])
                if not hit or not hit.get("hit"): hits.append(None); continue
                coll = str(hit.get("collision", "")); body = self.name_of(coll)
            n = np.asarray(hit.get("normal", (0, 0, 0)), float)
            ang = math.degrees(math.acos(max(-1., min(1., float(-n @ axis))))) if np.linalg.norm(n) > 0 else 180.
            hits.append({"body": body, "angle_deg": round(ang, 2), "collider": coll})
        bodies = {h["body"] for h in hits if h}
        reasons = []
        n_label = sum(1 for h in hits if h and "Label" in h["collider"])
        if n_label: reasons.append(f"{n_label}/8 rim probes land on the printed paper label (porous, not sealable)")
        if any(h is None for h in hits): reasons.append(f"{sum(h is None for h in hits)}/8 rim probes found no surface within {SUCTION['max_gap']*1000:.1f} mm (cup not fully on a flat patch)")
        if len(bodies) > 1: reasons.append("rim spans several objects: " + ",".join(sorted(bodies)))
        target = next(iter(bodies)) if len(bodies) == 1 else None
        if target is not None and target not in PARTS: reasons.append(f"surface is {target}, not a workpiece")
        if target in SEALABLE and not SEALABLE[target]: reasons.append(f"{target} cannot be held by suction (its surface does not seal)")
        if any(h and h["angle_deg"] > SUCTION["max_normal_deg"] for h in hits): reasons.append("surface normal deviates > 10 deg from cup axis")
        tk = ("tool:L." if getattr(self, "arm", "right") == "left" else "tool:") + self.tool      # the left arm's tools carry an "L."
        contact = any(tk in k.split("|") and target and self._names(target, k) for d in (self.contact_tick, self.contact_acc) for k in d)
        if target in PARTS and not contact: reasons.append("no measured cup contact with the surface")
        return {"ok": not reasons, "target": target, "reasons": reasons, "rays": hits}

    def _suction_update(self, check_now):
        if self.attached:
            # detect overload / seal loss: relative drift of the held part from its attach pose
            ph, qh = self.hand_pose(); pp = np.asarray(self.parts[self.attached].get_world_pose()[0], float)
            rel = quat_to_mat(qh).T @ (pp - ph)
            if self._v050:
                self._cup_way.append(pp)
                if len(self._cup_way) > 25: del self._cup_way[0]
            if np.linalg.norm(rel - self.attach_rel) > 0.004:
                self.event("vacuum_seal_lost", part=self.attached, drift_mm=round(float(np.linalg.norm(rel - self.attach_rel)) * 1000, 2))
                self._detach()
            elif self._v050:
                if self.suction_joint is None or self.suction_joint in self._gone: self._no_joint()
                elif self._light_enough() != self._cup_free: self._cup_limits(self.suction_joint, not self._cup_free)
            return
        if check_now:
            r = self.seal_check()
            if r["ok"]:
                self._attach(r["target"], r)

    def _attach(self, part, check):
        # relax: hold the measured configuration so the arm is not pressing the cup into the part
        self.cmd[:7] = np.asarray(self.robot.get_joint_positions(), float)[:7]; self.cmd_vel[:] = 0.0
        hp, hq = self.hand_pose(); pp = np.asarray(self.parts[part].get_world_pose()[0], float)
        self.attached = part; self.attach_rel = quat_to_mat(hq).T @ (pp - hp); self._pressed, self._loose, self._cup_way, self._cup_load, self._cup_side = True, 0, [pp], None, []
        # pressed on hard, no joint yet: it would break, and a seal does not open under a push (_no_joint makes it when the push is weak)
        path = self.suction_joint = None if self._v050 and self._cup_push(part) > 0.5 * self.cups[self.tool]["holding_force_N"] else self._cup_joint(part)
        self.event("vacuum_seal_ok_attach", part=part, joint=path, **self._which_arm(), check={k: check[k] for k in ("target", "reasons")},
                   label="modeled vacuum: declared attach after measured seal check")

    def _hand_path(self): return "/World/Franka/panda_hand"

    def _which_arm(self): return {}

    def _cup_joint(self, part):
        """The fixed joint hand - part, where the two are now, that stands for the seal: it breaks above the cup's holding force, or above holding force x lip radius (_cup_limits)."""
        from pxr import UsdPhysics, Gf
        hp, hq = self.hand_pose(); pp, pq = self.parts[part].get_world_pose()
        Th = Gf.Matrix4d().SetRotateOnly(Gf.Quatd(float(hq[0]), Gf.Vec3d(*map(float, hq[1:])))); Th.SetTranslateOnly(Gf.Vec3d(*map(float, hp)))
        Tp = Gf.Matrix4d().SetRotateOnly(Gf.Quatd(float(pq[0]), Gf.Vec3d(*map(float, pq[1:])))); Tp.SetTranslateOnly(Gf.Vec3d(*map(float, pp)))
        rel = Tp * Th.GetInverse()
        path = f"/World/SuctionJoint_{len(self.events)}"
        if self._v050: self._cup_n += 1; path += f"_{self._cup_n}"
        j = UsdPhysics.FixedJoint.Define(self.stage, path)
        j.CreateBody0Rel().SetTargets([self._hand_path()]); j.CreateBody1Rel().SetTargets([PARTS[part]])
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(rel.ExtractTranslation())); j.CreateLocalRot0Attr().Set(Gf.Quatf(rel.ExtractRotationQuat()))
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        self._load_at_the_lip(j, self.cups[self.tool], hp, hq, pp, pq); self._cup_limits(path, self._v050 and self._light_enough())
        return path

    def _cup_limits(self, path, free):
        """The joint breaks above the cup's limits; while the load is known to be within them (_light_enough), it does not."""
        from pxr import UsdPhysics
        cup = self.cups[self.tool]; f = float(cup["holding_force_N"]); j = UsdPhysics.Joint(self.stage.GetPrimAtPath(path)); self._cup_free = free
        j.CreateBreakForceAttr().Set(1.0e6 if free else f); j.CreateBreakTorqueAttr().Set(1.0e6 if free else f * float(cup["radius"]))

    def _cup_push(self, part):
        """How hard the tool pushes on this part in this step (N, the vector sum of their contacts)."""
        tk = ("tool:L." if getattr(self, "arm", "right") == "left" else "tool:") + self.tool
        return sum(math.sqrt(v[3] ** 2 + v[4] ** 2 + v[5] ** 2) / DT for k, v in self._step_pairs.items() if tk in k.split("|") and self._names(part, k))

    def _no_joint(self):
        """Tasks synced for 0.5.0. The cup has taken a part, but no joint holds it (any more): the lip was pressed on harder than the joint bears (PhysX breaks it under a push as under a pull; a seal does not
        open under a push), or the part has been pulled off. While the lip is pressed on, the contact carries the push; when the push gets weak, a joint takes over, if the seal check still passes. No push
        since the joint broke: the part is off."""
        from pxr import UsdPhysics
        part = self.attached
        if self.suction_joint is not None:                              # it has just broken
            UsdPhysics.Joint(self.stage.GetPrimAtPath(self.suction_joint)).CreateJointEnabledAttr().Set(False); self.suction_joint = None; self._pressed, self._loose = False, 0
        push = self._cup_push(part)
        if push > 0.2: self._pressed, self._loose = True, 0
        else: self._loose += 1
        if self._pressed and self._loose <= 3 and push < 0.5 * self.cups[self.tool]["holding_force_N"]:
            r = self.seal_check()
            if r["ok"] and r["target"] == part:
                hp, hq = self.hand_pose(); self.attach_rel = quat_to_mat(hq).T @ (np.asarray(self.parts[part].get_world_pose()[0], float) - hp)
                self.suction_joint = self._cup_joint(part); self.event("vacuum_seal_kept", part=part, joint=self.suction_joint, **self._which_arm())

    def _light_enough(self):
        """Is the load on the cup known, and within its limits? PhysX measures the load of a joint well at rest, but at every jerk of the arm (when it speeds up, 30 times a second) it reads ten times the load and
        more: over 30 N for a part of 0.25 kg that goes up at 0.1 m/s. So for a part that hangs free, or touches something with no more than its own weight, the load is worked out: weight and acceleration
        (over 0.1 s) of all that the cup carries, and their torque about the lip's centre. False: too much, or not known (a joint of the scene holds the part, or something presses on it): then PhysX decides.
        Asked once per physics step."""
        c = self._cup_load; now = self.world.current_time_step_index
        if c is None or c[0] != len(self._gone) or now - c[1] >= 60: c = self._cup_load = (len(self._gone), now, self._tied({self.attached}), {})      # what hangs on it, looked up four times a second
        if c[2] is None: return False
        load, held, side = set(c[2]), 0.0, 0.0
        for k, v in self._step_pairs.items():
            n = k.split("|"); mine = [i for i in (0, 1) if n[i] in c[2]]
            if len(mine) != 1 or n[1 - mine[0]].startswith("tool:"): continue
            up = v[5] * (1.0 if mine[0] == 0 else -1.0) / DT; f = math.sqrt(v[3] ** 2 + v[4] ** 2 + v[5] ** 2) / DT
            if n[1 - mine[0]] in PARTS and up < 0: load.add(n[1 - mine[0]])      # it lies on the part and goes with it
            else: held += f; side += f - max(0.0, up)                             # what does not support the part pulls at the seal
        self._cup_side = self._cup_side[-7:] + [(held, side)]                     # now, and on the average of 1/30 s: a knock that lasts one step does not count
        held, side = (min(a, sum(x) / len(x)) for a, x in zip((held, side), zip(*self._cup_side)))
        way = [self._cup_way[0]] * (25 - len(self._cup_way)) + self._cup_way; acc = (way[24] - 2 * way[12] + way[0]) / (12 * DT) ** 2 + np.array([0.0, 0.0, 9.81])
        cup = self.cups[self.tool]; hp, hq = self.hand_pose(); lip = hp + quat_to_mat(hq) @ np.array([*cup["center_xy"], cup["lip_hand_z"]]); M = 0.0; torque = np.zeros(3)
        for k in load:
            if k not in c[3]: c[3][k] = (float(self.parts[k].get_mass()), np.asarray(self.parts[k].get_com()[0], float).reshape(-1)[:3])
            p, q = self.parts[k].get_world_pose(); M += c[3][k][0]; torque += c[3][k][0] * np.cross(np.asarray(p, float) + quat_to_mat(q) @ c[3][k][1] - lip, acc)
        hold = float(cup["holding_force_N"])
        return bool(held < 1.5 * 9.81 * M + 0.5 and M * float(np.linalg.norm(acc)) + side < hold and float(np.linalg.norm(torque)) < hold * float(cup["radius"]))

    def cup_holds(self):
        """The part on the cup, or None. A part that has been pulled off counts as attached until it has moved 4 mm away; the vacuum gauge tells it at once."""
        return self.attached if not self._v050 or self.suction_joint and self.suction_joint not in self._gone or self._pressed and self._loose <= 3 else None

    def _load_at_the_lip(self, j, cup, hp, hq, pp, pq):
        """Tasks synced for 0.5.0: the torque that breaks the seal is the one about the lip's centre. PhysX compares breakTorque with T(c) - (c - m0) x F: F the joint's force, T(c)
        its torque about the joint's own place c, m0 the centre of mass of the first body, the hand (measured, static, with four places of the joint). That is the torque about the
        lip for a joint halfway between the two. At the part's origin, where the joint was, it was the torque about the hand: a small cup beside the hand's axis then lost a part of 20 g."""
        if not self._v050: return
        from pxr import Gf
        m0 = np.asarray(self.robot._articulation_view.get_body_coms(body_indices=[self.robot._articulation_view.get_body_index("panda_hand")])[0], float).reshape(-1)[:3]
        a = (np.array([*cup["center_xy"], cup["lip_hand_z"]], float) + m0) / 2.0; c = np.asarray(hp, float) + quat_to_mat(hq) @ a
        j.GetLocalPos0Attr().Set(Gf.Vec3f(*map(float, a))); j.GetLocalPos1Attr().Set(Gf.Vec3f(*map(float, quat_to_mat(pq).T @ (c - np.asarray(pp, float)))))

    def _detach(self):
        from pxr import UsdPhysics
        if self.suction_joint: UsdPhysics.Joint(self.stage.GetPrimAtPath(self.suction_joint)).CreateJointEnabledAttr().Set(False)
        if self.attached: self.event("vacuum_release_detach", part=self.attached, joint=self.suction_joint)
        self.suction_joint = None; self.attached = None; self.attach_rel = None

    def set_vacuum(self, on):
        if TOOL_KIND[self.tool] != "suction":
            return {"ok": False, "reason": f"tool {self.tool} is not a vacuum tool"}
        if on and not self.vacuum:
            self.vacuum = True
            r = self.seal_check()
            self.event("vacuum_on", seal_check={"ok": r["ok"], "target": r["target"], "reasons": r["reasons"]})
            if r["ok"]: self._attach(r["target"], r)
            self.hold(0.3)
            return {"ok": True, "vacuum": True, "sealed": self.cup_holds() is not None, "held": self.cup_holds(),
                    "seal_check": {"ok": r["ok"], "target": r["target"], "reasons": r["reasons"]}}
        if not on and self.vacuum:
            self.vacuum = False
            if self.attached: self._detach()
            self.event("vacuum_off"); self.hold(0.3)
        return {"ok": True, "vacuum": self.vacuum, "sealed": self.cup_holds() is not None}

    # ------------------------------------------------------------------ black-box tool service
    def held_parts(self):
        held = []
        for k in PARTS:
            for key, v in self.contact_tick.items():
                if self._names(k, key) and "tool:" in key and v["force_max_N"] > 0.5: held.append(k)
        return sorted(set(held + ([self.attached] if self.attached else [])))

    def _tip(self, tool):
        """How far the end of this tool lies below the hand's flange (m): a printed tool may go on below its TCP."""
        z = self.tcp_z(tool); par = self.printed.get(tool)
        if self._v050 and par and par.get("bbox_mm"): z = max(z, par["bbox_mm"][1][2] / 1000.0 + (0.0584 if par["mount"] == "finger_pair" else 0.066))
        return z

    def station_reach(self):
        """How far a tool may reach from the hand's axis along its own x and y (mm): the hand always goes into the station
        turned by 90 deg, so the tool's x lies along the opening's short side (world y); 3 mm of clearance."""
        ox, oy = self.spec[getattr(self, "station_key", None) or "station"]["opening"]
        return {"x": round(500.0 * oy - 3.0, 1), "y": round(500.0 * ox - 3.0, 1)}

    def station_fit(self, mount, bbox):
        """Does a printed tool come out of the station? A finger pair is mounted with its fingers up to 40 mm from the axis."""
        lim = self.station_reach(); (x0, y0, _), (x1, y1, _) = bbox
        got = {"x": round(max(-x0, x1), 1), "y": round(max(-y0, y1) + (40.0 if mount == "finger_pair" else 0.0), 1)}
        return {"ok": got["x"] <= lim["x"] and got["y"] <= lim["y"], "reach_mm": got, "max_reach_mm": lim,
                "rule": "from the hand's axis to each side" + (", fingers open" if mount == "finger_pair" else "")}

    def _still_holds(self):
        return {"ok": False, "reason": f"the tool is holding/touching {sorted(self.held_now() | ({self.attached} if self.attached else set()))}; release it (open jaws / vacuum off) and move clear before requesting a tool"}

    def not_now(self):
        """Why no new print can be mounted now (asked before a design is printed, which takes minutes), or None."""
        total = getattr(self, "_max_total", None) or self.max_prints
        if (self.prints_total() if hasattr(self, "prints_total") else len(self.prints_done)) >= total:
            return {"ok": False, "reason": f"print limit reached ({total} prints per episode)"}
        return self._still_holds() if self.attached or self.held_now() else None

    def tool_service(self, tid, speed=0.25):
        """Insert the hand into the black box, dwell, swap (assumed service), withdraw with the new tool."""
        if tid not in S.TOOLS_PUBLIC_TCP:
            return {"ok": False, "reason": "unknown tool id"}
        if tid in self.printed and tid not in self.prints_done and len(self.prints_done) >= self.max_prints:
            return {"ok": False, "reason": f"print limit reached ({getattr(self, '_max_total', None) or self.max_prints} prints per episode)"}
        if self.attached or self.held_now(): return self._still_holds()
        if self.vacuum: self.set_vacuum(False)                         # nothing is held here, and the next tool may have no cup
        st = self.spec["station"]; cx, cy = st["center_xy"]; top = st["top_z"]
        self.in_service = True; old = self.tool
        prev_phase = self.phase; self.phase = "tool_service"
        self.event("service_start", from_tool=old, to_tool=tid)
        # open jaws (release anything) then go up, over, and into the box
        if TOOL_KIND[old] == "fingers": self.set_jaw(min(0.08, 0.08 + JAW_OFFSET[old]) if old != "T78" else 0.009, 0.4)
        p, _ = self.hand_pose()
        safe = max(self.base_z + 0.42, self.spec['clear_top_z'] + 0.12 + self._tip(old))   # tool tip >= 12 cm above the tallest fixture
        above = top + 0.06 + max(self._tip(old), 0.11)                 # tool tip 6 cm above the box rim
        cur, _t = self.measured_yaw_tilt()
        wrap = lambda a: (a + 180.0) % 360.0 - 180.0
        # choose the station yaw (+-90, the box opening is symmetric) by joint-7 feasibility. Moving the hand
        # around the base with q7 fixed changes its yaw by the change of bearing, so the yaw on arrival is cur + dB;
        # the extra rotation dq to reach sy changes q7 by -dq (hand pointing down). Pick the feasible sy with the
        # smallest |dq| (the old rule "closest to the current yaw" forced 5-6 rad wrist flips when the station is
        # far round the base from the work area).
        bx, by = getattr(self, "base_xy", (0.0, 0.0))                  # bearings about the base
        dB = math.degrees(math.atan2(cy - by, cx - bx) - math.atan2(p[1] - by, p[0] - bx)); dB = wrap(dB)
        arrive = cur + dB
        q7 = float(np.asarray(self.robot.get_joint_positions(), float)[6])
        cands = []
        for sy0 in (90.0, -90.0):
            dq = wrap(sy0 - arrive)
            cands.append((abs(q7 - math.radians(dq)) > 2.75, abs(dq), sy0, dq))
        cands.sort()
        sy = arrive + cands[0][3]                  # unwrapped target yaw (continuous from cur)
        bad = self._over(p, cur, _t, safe, (cx, cy), above, arrive, sy, speed)
        if bad: self.in_service = False; self.phase = prev_phase; return self._not_over(bad, old)
        # insertion height leaves room for the longer of the old / new tool inside the box (long printed
        # tools would otherwise reach through the box bottom at the swap)
        ins = max(top - 0.03, top - st["depth"] + 0.015 + max(self._tip(old), self._tip(tid)) + 0.012)
        self._move_hand_abs([cx, cy, ins], sy, 0.08)
        hp = self.hand_pose()[0]
        if abs(hp[0] - cx) > 0.03 or abs(hp[1] - cy) > 0.03 or hp[2] > ins + 0.02:
            self.event("service_abort", reason="hand did not reach the station opening", hand=hp.round(4).tolist())
            self.in_service = False; self.phase = prev_phase
            return {"ok": False, "reason": "the hand could not be driven into the tool station (motion failed); tool unchanged", "tool": old}
        self.event("service_inside_box", station=[cx, cy, top])
        self.hold(1.0)
        if tid in self.printed and tid not in self.prints_done:
            # assumed service: the design is 3D-printed (charged to the episode clock) and mounted
            self.prints_done.append(tid); self.time_penalty += self.print_time_s
            par = self.printed[tid]
            self.event("print_job", tool=tid, name=par.get("name"), mount=par["mount"], material=par["material"], render=par["render"],
                       charged_s=self.print_time_s, label="3D print · assumed service (time charged to the episode clock, not simulated)")
        # ---- assumed tool service (inside the opaque box): unmount old, mount new
        S.set_tool_state(self.stage, self.groups, tid)
        self.tool = tid; self.apply_tool_drive(tid)
        if TOOL_KIND[tid] == "fingers":
            self.cmd[7:] = 0.03 if tid != "T78" else 0.0
        else:
            self.cmd[7:] = 0.0
        self.event("service_swap_assumed", from_tool=old, to_tool=tid, label="assumed tool service (black box)")
        self.hold(1.2)
        out = self._leave(cx, cy, top, tid, sy)
        self._yaw = sy
        self.event("service_done", tool=tid)
        self.in_service = False; self.phase = prev_phase
        return {"ok": True, "tool": tid, "previous_tool": old, **self._came_out(out)}

    def _over(self, p, yaw, tilt, safe, c, above, arrive, sy, speed):
        """The hand's way to the place above the tool station: straight up first, without a turn; across, the wrist joint fixed; then the turn, high above the box.
        Tasks synced for 0.5.0: up to 12 cm between the tool's end and the tallest fixture, or as far as the arm can, but at least 3 cm; a tilted hand keeps its tilt (turned upright
        on the way, its tool's end would swing sideways), if the arm can go up like that. Where it cannot go straight up so far, but the tool's end is above every fixture already, it comes
        nearer to the robot on the way. Across, it ends as high as the arm reaches over there, with the tool's end at least 2 cm above the box: a long tool cannot be carried at the safe
        height (before, the arm did not get over the station, went down on a slant and drove the tool into its top with 500 N). Returns what is wrong ("up", "over"), or None."""
        x, y = c
        if not self._v050:
            self._move_hand_abs([p[0], p[1], max(p[2], safe)], yaw, speed); self._move_hand_abs([x, y, max(above, safe)], arrive, speed)
            self._move_hand_abs([x, y, max(above, safe)], sy, speed); return None

        def go(w):
            return bool(abs(tilt) > 1.0 and self._move_hand_abs(w, yaw, speed, tilt_deg=tilt, plan_only=True) or self._move_hand_abs(w, yaw, speed, plan_only=True))
        low = above - 0.04; here = math.hypot(p[0] - x, p[1] - y) < 0.12                          # here: it is over the station already, or its tool still stands in the opening
        if not (here and p[2] > low - 0.01):
            ways = [(p[0], p[1], z) for z in ((above, above - 0.02, low) if here else [max(p[2], safe - d) for d in (0.0, 0.03, 0.06, 0.09)])]
            if not here and p[2] >= safe - 0.11:                                                 # the tool's end is above every fixture
                bx, by = getattr(self, "base_xy", (0.0, 0.0))
                ways += [(bx + (p[0] - bx) * k, by + (p[1] - by) * k, max(p[2], safe - d)) for k in (0.9, 0.8, 0.7, 0.6) for d in (0.0, 0.06)]
            if not any(go(w) for w in ways): return "up"
        z = max(above, min(max(above, safe), float(self.hand_pose()[0][2]))); Z = [z - 0.03 * k for k in range(int((z - above) / 0.03 + 0.999))] + [above - 0.01 * k for k in range(5)]
        need = float(self.spec["clear_top_z"]) + 0.01 + self._tip(self.tool); q = self.hand_pose()[0]; across = lambda Z, to=arrive: next((v for v in Z if self._move_hand_abs([x, y, v], to, speed, plan_only=True)), None)
        z = across([v for v in Z if v >= need])
        for f in (0.8, 0.6, 0.4, 0.0):                                                           # it has to end lower than the tallest fixture allows: most of the way at the present height, down at the end
            if z is None and self._move_hand_abs([q[0] + (x - q[0]) * f, q[1] + (y - q[1]) * f, q[2]], yaw + (arrive - yaw) * f, speed, plan_only=True): z = across([v for v in Z if v < need])
        if z is None and across((above, above - 0.02, low), sy) is None: return "over"
        z = float(self.hand_pose()[0][2])
        self._move_hand_abs([x, y, z], sy, speed); q = self.hand_pose()[0]
        return "over" if math.hypot(q[0] - x, q[1] - y) > 0.03 else None

    def _leave(self, x, y, top, tid, yaw):
        """Straight up out of the tool station, until the new tool's end is 6 cm above the box; with a long tool as far as the arm gets, but at least 2 cm. Returns the place that it went to."""
        z = top + 0.06 + max(self._tip(tid), 0.11)
        for d in range(5) if self._v050 else ():
            if self._move_hand_abs([x, y, z - 0.01 * d], yaw, 0.08, plan_only=True): return [x, y, z - 0.01 * d]
        self._move_hand_abs([x, y, z], yaw, 0.08); return [x, y, z]

    def _not_over(self, bad, old):
        self.event("service_abort", reason="the hand could not go straight up" if bad == "up" else "the arm could not get over the tool station", hand=self.hand_pose()[0].round(4).tolist())
        return {"ok": False, "reason": ("the hand cannot go straight up high enough from here with this tool to pass over everything on its way to the tool station: move it nearer to the robot first" if bad == "up" else
                                        "the arm cannot carry this tool over the tool station from here: it has stopped on the way, high above the bench. Move the hand nearer to the station, at this height, and ask again") + "; tool unchanged", "tool": old}

    def _came_out(self, target):
        """Tasks synced for 0.5.0: say so when the hand did not leave the station (the printer refuses tools too wide for it)."""
        off = float(np.linalg.norm(self.hand_pose()[0] - np.asarray(target, float)))
        if not self._v050 or off < 0.02:
            return {}
        self.event("service_stuck", hand_off_mm=round(off * 1000, 1))
        return {"ok": False, "reason": f"the tool is mounted, but the hand is {off * 1000:.0f} mm from its place above the tool station: the tool is caught in it"}

    def _move_hand_abs(self, hand_xyz, yaw_deg, speed, tilt_deg=0.0, route=True, plan_only=False):
        """Hand-flange (not TCP) straight-line motion (routed around the base) used by the service trip. plan_only: stay (False) if the planner finds no way."""
        if self._v050: self._from_where_it_is(); self._speed = max(float(speed), 0.10)
        p0, _ = self.hand_pose(); g = np.asarray(hand_xyz, float)
        if route: self.sync_yaw(yaw_deg)
        via = self.via_point(p0, g) if route else None
        if via is not None:
            cy = getattr(self, "_yaw", 0.0)
            self._move_hand_abs(via, cy + (yaw_deg - cy) / 2.0, speed, tilt_deg, route=False)
            p0, _ = self.hand_pose()
        cur_yaw = getattr(self, "_yaw", 0.0); cur_tilt = getattr(self, "_tilt", 0.0)
        T = max(float(np.linalg.norm(g - p0)) / speed, abs(yaw_deg - cur_yaw) / 60.0, 0.2)
        if self._v050:                                                 # the same planner as for the caller's moves
            w = self._twist(cur_yaw, cur_tilt); a = math.degrees(float(np.linalg.norm(w))); w = w if a > 2.0 else None; T = max(T, a / 45.0 if w is not None else 0.0)      # twisted by a jam: it turns back on the way
            pose = lambda u: (p0 + (g - p0) * u, quat_to_mat(hand_quat(cur_yaw + (yaw_deg - cur_yaw) * u, cur_tilt + (tilt_deg - cur_tilt) * u)) @ (np.eye(3) if w is None else rot_vec(w * (1.0 - u))))
            ln = (pose, float(np.linalg.norm(g - p0)), max(abs(yaw_deg - cur_yaw), abs(tilt_deg - cur_tilt), 0.0 if w is None else a), T); steps, done = self._steps(*ln)
            if not done: steps, done = self._steps(*ln, pts=self._tool_points(self.held_now()))
            if done:
                for *_, q_cmd in self._paced(self._eased(steps)): self.chunk_to(q_cmd, max_dq=0.10)
                self._yaw = yaw_deg; self._tilt = tilt_deg; self.settle(0.6)
                return True
            if plan_only: return False
        n = max(1, int(round(T * 30)))
        for j in range(n):
            u = (j + 1) / n; u = u * u * (3 - 2 * u)
            q = self.ik_joints(p0 + (g - p0) * u, hand_quat(cur_yaw + (yaw_deg - cur_yaw) * u, cur_tilt + (tilt_deg - cur_tilt) * u))
            if q is None:
                # free-space station transit: re-plan as a joint-space move to the goal pose
                if self.joint_space_to(g, hand_quat(yaw_deg, tilt_deg)) is not None:
                    self._yaw = yaw_deg; self._tilt = tilt_deg; self.settle(0.6)
                    return True
                self.event("ik_fail", target=(p0 + (g - p0) * u).tolist()); return False
            self.chunk_to(q)
        self._yaw = yaw_deg; self._tilt = tilt_deg
        self.settle(0.6)
        return True

    # ------------------------------------------------------------------ audit
    def integrity_audit(self):
        from pxr import UsdPhysics, PhysxSchema
        aud = {"parts": {}, "joints_referencing_parts": []}
        for k, p in PARTS.items():
            prim = self.stage.GetPrimAtPath(p)
            rb = UsdPhysics.RigidBodyAPI(prim); px = PhysxSchema.PhysxRigidBodyAPI(prim)
            aud["parts"][k] = {"kinematic": bool(rb.GetKinematicEnabledAttr().Get()), "gravity_disabled": bool(px.GetDisableGravityAttr().Get() or False),
                               "rigid_body_enabled": bool(rb.GetRigidBodyEnabledAttr().Get() if rb.GetRigidBodyEnabledAttr() else True)}
        for prim in self.stage.Traverse():
            if prim.IsA(UsdPhysics.Joint):
                tg = [str(t) for r in ["physics:body0", "physics:body1"] for t in prim.GetRelationship(r).GetTargets()]
                if any(any(t == v or t.startswith(v + "/") for v in PARTS.values()) for t in tg):
                    en = UsdPhysics.Joint(prim).GetJointEnabledAttr().Get()
                    # a joint between two links of one part (an OmniGibson asset's meta links) moves nothing relative to the world
                    og = lambda t: "/".join(t.split("/")[:4]) if t.startswith("/World/scene_0/") else None   # the OG object's root
                    internal = (len(tg) == 2 and og(tg[0]) is not None and og(tg[0]) == og(tg[1])
                                and any(v.startswith(og(tg[0]) + "/") for v in PARTS.values()))
                    aud["joints_referencing_parts"].append({"path": str(prim.GetPath()), "enabled": bool(en if en is not None else True),
                                                            "declared": internal or "SuctionJoint" in str(prim.GetPath()) or any(str(prim.GetPath()).startswith(d) for d in getattr(self.task, 'DECLARED_JOINTS', [])),
                                                            "kind": "suction" if "SuctionJoint" in str(prim.GetPath()) else ("internal" if internal else "task_mechanism")})
        aud["pose_writes_to_parts_after_reset"] = 0
        aud["note"] = "Workpieces are moved only by robot contacts/friction, by the declared suction joints and by the task's declared mechanisms listed here."
        return aud
