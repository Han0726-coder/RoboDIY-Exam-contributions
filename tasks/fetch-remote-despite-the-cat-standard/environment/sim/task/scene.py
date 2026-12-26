"""Scene module of the RoboDIY Exam task fetch-remote-despite-the-cat (OmniGibson: a BEHAVIOR-1K house): the TV remote slid
under the sofa; put it in the tray on the coffee table. The cat is playing with it: once the robot has got it out, it may
bat it back under the sofa.

Coordinates: metres, Z up, the house's frame (Merom_1_int; only its living room is loaded, without its armchair). The arm
stands on a low pedestal (0.30 m) between the sofa (north of it) and the coffee table (south-east of it), its base turned
to face +x (east). The BEHAVIOR-1K sofa stands raised on six 58 mm feet (declared scene edit: the stock model sits too low
for anything to be under it), which leaves a gap of about 100 mm right behind its front edge (y = 8.786) that narrows to
62 mm from 80 mm behind the edge on: the hand cannot enter it. The TV remote (the task's own, 180 x 48 x 18 mm, a smooth
case) lies on the floor under the sofa, its centre 108-125 mm behind the front edge (its pose is reported in the privileged mode). On the coffee table: a rimmed tray (the task's own;
inner 236 x 92 mm, rim 16 mm).

Declared disturbance (the hidden property): a padded orange paw (0.050 x 0.040 x 0.035 m, 3 kg, gravity disabled: it
floats just above the floor) parked out of sight below the house. Once the remote has first come out from under the sofa
(its whole footprint in front of the front edge) and a hidden delay (1-5 s) has passed, at the first trace row (30 Hz) at
which the remote lies on the floor in front of the edge, nothing of the robot touches it and the tool's working point is
clear of it (more than 0.12 m above the floor or more than 0.25 m away), the paw appears 15 mm in front of the remote and
is driven by velocity (0.10 m/s toward the sofa, re-set every row) until the remote's centre is a hidden depth (110-125 mm)
behind the front edge; it stops at once if the robot or its tool touches the remote or the paw, then withdraws the way it
came and is parked. It acts at most once, only through contact (never a pose write on the remote). Events paw_start,
paw_pushed / paw_blocked, paw_end are logged; every trace row carries its phase.
Dynamic parts: the remote, the tray and the paw (gravity disabled: declared). The sofa is dynamic, too (it stands on its feet),
but it is no part: the platform takes a part that the tool touches for one that it carries, and a guarded move that began
at the sofa stopped at once on the sofa's own weight (490 N on its feet). Every trace row has its place (`sofa`).
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "fetch-remote-despite-the-cat"
TITLE = "Fetch the remote despite the cat"
GOAL = ("The TV remote slid under the sofa. Put it in the tray on the coffee table. The cat is playing with it: once "
        "you have got it out, it may bat it back under the sofa.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K living room (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · a cat may bat the remote back under the sofa"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). When the cat bats the remote back, and how far, is not reported."
BASE = [3.02, 8.16, 0.30]                     # the arm's base, on its 0.30 m pedestal
FRONT = 8.786                                 # the sofa's front edge (y), raised on its feet
FLOOR_Z = 0.0
TABLE_TOP = 0.387                             # coffee_table_fqluyq_0's top
SOFA = {"pos": [3.117652, 9.344092, 0.352464 + 0.066], "ori_xyzw": [0.0, 0.0, -0.7071066, 0.7071069],
        "scale": [0.9815432, 1.1215622, 0.8279069]}
FEET_XY = [(1.86, 8.92), (4.38, 8.92), (1.86, 9.70), (4.38, 9.70), (3.12, 8.92), (3.12, 9.70)]
REMOTE = {"L": 0.180, "W": 0.048, "H": 0.018, "mass": 0.12, "mu": 0.3}
PAW = {"size": [0.050, 0.040, 0.035], "mass": 3.0, "mu": 0.6, "speed": 0.10, "park": [3.02, 8.16, -2.50]}
TRAY = {"LX": 0.244, "LY": 0.100, "WALL": 0.004, "RIM": 0.016, "FLOOR": 0.002, "mass": 0.35, "mu": 0.6}
Q0 = [0.0, -0.30, 0.0, -2.30, 0.0, 2.00, 0.785, 0.03, 0.03]
MAIN_CAM = ((4.25, 7.55, 1.45), (2.95, 8.55, 0.25), 22.0)
PIP_OFF = (0.22, -0.25, 0.20)
PIP_FOCAL = 34.0
PARTS = {"remote": ROOT + "/Remote/base_link", "tray": ROOT + "/Tray/base_link", "paw": ROOT + "/Paw/base_link"}
SEALABLE = {"remote": True, "tray": False, "paw": False}
DECLARED_JOINTS = []
IK_SMOOTH = True


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: where the remote lies under the sofa (its centre x over 2.42-2.74, 108-125 mm behind
    the front edge, turned 5-15 deg either way), the tray's place on the table (+-12 mm) and its turn (76-110 deg).
    Hidden: the paw (its delay after the remote first came out, 1-5 s; the depth it bats the remote back to, 110-125 mm)."""
    rng = np.random.default_rng(2500 + 7 * int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    rx, depth = U(2.42, 2.74), U(0.108, 0.125)
    ryaw = U(5.0, 15.0) * (1.0 if rng.random() < 0.5 else -1.0)
    tdx, tdy, tyaw = U(-0.012, 0.012), U(-0.012, 0.012), U(76.0, 110.0)
    paw = {"delay_s": round(U(1.0, 5.0), 2), "depth_m": round(U(0.110, 0.125), 4)}
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "floor_z": FLOOR_Z,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [1.0, 0.0, 0.0, 0.0],     # facing +x: its wrist reaches both the sofa and the table
        "sofa_front_y": FRONT, "table_top_z": TABLE_TOP,
        "remote": {"xy": [rx, FRONT + depth], "z": FLOOR_Z + 0.004, "yaw_deg": ryaw, **REMOTE},
        "tray": {"xy": [3.535 + tdx, 8.000 + tdy], "z": TABLE_TOP + 0.001, "yaw_deg": tyaw, **TRAY},
        "paw": dict(PAW, **paw),
        "station": {"center_xy": [2.55, 7.80], "top_z": BASE[2] + 0.22, "opening": [0.50, 0.50], "depth": 0.34},   # the rake is 235 x 200 mm
        "clear_top_z": TABLE_TOP + 0.05,
        "hidden": ["paw.delay_s", "paw.depth_m"],
    }


def workspace(spec):
    return {"x": [2.20, 3.90], "y": [7.55, 9.05], "z": [-0.010, 0.80]}


def OG_SCENE(spec):
    return {"scene_model": "Merom_1_int", "load_room_instances": ["living_room_0"],
            "remove_objects": ["sofa_xhxdqf_0", "armchair_qplklw_0"]}


def OG_OBJECTS(spec):
    # the house's own sofa, loaded again 66 mm higher so that it stands on the task's feet (declared scene edit)
    return [{"name": "sofa", "category": "sofa", "model": "xhxdqf", "scale": SOFA["scale"], "position": SOFA["pos"],
             "orientation": SOFA["ori_xyzw"], "fixed_base": False, "part": False}]


def _qz(yaw_deg):
    a = math.radians(yaw_deg) / 2.0
    return [math.cos(a), 0.0, 0.0, math.sin(a)]


# ------------------------------------------------------------------------------------------------ asset builder
# The task's own objects are authored with the same calls as the scene generator they were designed with: an Asset
# with links (rigid bodies, or static parts when fixed), physics materials, looks, convex-hull colliders and visuals
# (hulls and smooth swept tubes), written straight into the episode's stage under /World/Cell.
def _hull_tris(pts):
    from scipy.spatial import ConvexHull
    pts = np.asarray(pts, float); h = ConvexHull(pts); tris = []
    for s, eq in zip(h.simplices, h.equations):
        a, b, d = pts[s[0]], pts[s[1]], pts[s[2]]
        if np.dot(np.cross(b - a, d - a), eq[:3]) < 0:
            s = [s[0], s[2], s[1]]
        tris.append([int(i) for i in s])
    return pts, tris


def rsq(a, rc, n=10):
    """Rounded square outline (half-size a, corner radius rc; rc == a gives a circle): points (4n, 2), normals."""
    pts, nrm = [], []
    c = a - rc
    for k, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
        for i in range(n):
            ang = math.pi / 2 * k + math.pi / 2 * i / (n - 1)
            pts.append([sx * c + rc * math.cos(ang), sy * c + rc * math.sin(ang)]); nrm.append([math.cos(ang), math.sin(ang)])
    return np.array(pts), np.array(nrm)


def circ(r, n=40, a0=0.0, a1=2 * math.pi, closed=True):
    m = n if closed else n + 1
    angs = [a0 + (a1 - a0) * i / n for i in range(m)]
    return np.array([[r * math.cos(t), r * math.sin(t)] for t in angs]), np.array([[math.cos(t), math.sin(t)] for t in angs])


def sector_pts(r_in, r_out, a0, a1, z0, z1, n=4):
    """Points whose convex hull approximates an annular sector (the inner chord tangent to r_in)."""
    pts = []; r_in_c = r_in / math.cos((a1 - a0) / 2)
    for t in (a0, a1):
        for z in (z0, z1):
            pts.append([r_in_c * math.cos(t), r_in_c * math.sin(t), z])
    for i in range(n + 1):
        t = a0 + (a1 - a0) * i / n
        for z in (z0, z1):
            pts.append([r_out * math.cos(t), r_out * math.sin(t), z])
    return np.array(pts)


def box_pts(lo, hi):
    return np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])


def rot_z_pts(pts, ang):
    c, s = math.cos(ang), math.sin(ang)
    return np.asarray(pts) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]).T


class Asset:
    """An object of the task in the live stage: Asset(A, name, pos, yaw_deg, fixed). Links are rigid bodies (or plain
    static parts when fixed); colliders are convex hulls (invisible), visuals are hulls or swept tubes."""

    def __init__(self, A, name, pos=(0, 0, 0), yaw_deg=0.0, fixed=False):
        self.A, self.name, self.fixed, self.n = A, name, fixed, 0
        self.root = S.ROOT + "/" + name
        A.xform(self.root, tuple(pos), float(yaw_deg))

    def link(self, lname, mass, pos=(0, 0, 0)):
        from pxr import UsdPhysics, PhysxSchema
        x = self.A.xform(f"{self.root}/{lname}", tuple(pos), 0.0)
        if not self.fixed:
            prim = x.GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(float(mass))
            rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            rb.CreateSolverPositionIterationCountAttr(32); rb.CreateSolverVelocityIterationCountAttr(8)
            rb.CreateSleepThresholdAttr(0.0); rb.CreateMaxDepenetrationVelocityAttr(0.5)
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
        return x

    def path(self, lname):
        return f"{self.root}/{lname}"

    def pmat(self, key, mu_s, mu_d, combine="average"):
        return self.A.pmat(f"{self.name}_{key}", float(mu_s), float(mu_d), combine)

    def look(self, key, rgb, metallic=0.0, rough=0.5, opacity=1.0, tex=None, ior=1.5, emissive=None):
        return self.A.mat(f"{self.name}_{key}", tuple(rgb), float(rough), float(metallic), emissive=emissive,
                          opacity=(float(opacity) if opacity < 1.0 else None))

    def collider(self, lname, pts, pmat):
        from pxr import UsdGeom
        self.n += 1
        prim = self.A.hull(f"{self.root}/{lname}/c{self.n}", np.asarray(pts, float), None)
        self.A.make_collider(prim, pmat, .0012)
        UsdGeom.Imageable(prim).CreatePurposeAttr("guide")
        return prim

    def hull_visual(self, lname, pts, look):
        self.n += 1
        return self.A.hull(f"{self.root}/{lname}/v{self.n}", np.asarray(pts, float), look)

    def sweep_visual(self, lname, levels, look, n=10, cap_bottom=False, cap_top=False, uv=None, closed=True, outline=None):
        """Smooth tube through levels [(z, a, rc)] (rounded squares) or [(z, r)] with outline(level) -> (pts2, nrm2)."""
        rings = []
        for lv in levels:
            p2, n2 = rsq(lv[1], lv[2], n) if outline is None else outline(lv)
            rings.append((lv[0], np.asarray(p2, float)))
        m = len(rings[0][1]); pts = []
        for z, p2 in rings:
            for i in range(m):
                pts.append([p2[i, 0], p2[i, 1], z])
        faces = []
        for j in range(len(rings) - 1):
            for i in range(m if closed else m - 1):
                a = j * m + i; b = j * m + (i + 1) % m
                faces.append([a, b, b + m, a + m])
        for flag, j, sgn in ((cap_bottom, 0, -1), (cap_top, len(rings) - 1, 1)):
            if flag:
                c = len(pts); pts.append([0.0, 0.0, rings[j][0]])
                for i in range(m):
                    a, b = j * m + i, j * m + (i + 1) % m
                    faces.append([c, a, b] if sgn > 0 else [c, b, a])
        self.n += 1
        return self.A.mesh(f"{self.root}/{lname}/v{self.n}", pts, faces, look, double=True)

    def save(self):
        return self.root


def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    ped = A.mat("PedestalGrey", (.40, .42, .44), .45, .4)
    A.box(ROOT + "/Pedestal/Body", (bx, by, bz / 2), (0.24, 0.24, bz), ped, .004)
    A.collider_box(ROOT + "/Pedestal/Col", (bx, by, bz / 2), (0.24, 0.24, bz), A.pmat("pedestal", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    add_feet(A, spec); add_remote(A, spec); add_tray(A, spec)
    P = spec["paw"]                     # the declared disturbance: a padded paw, gravity disabled, parked below the house
    a = Asset(A, "Paw", tuple(P["park"]), 0.0)
    a.link("base_link", P["mass"])
    sx, sy, sz = P["size"]; rr = 0.008
    Q = [[x - math.copysign(dx, x), y - math.copysign(dy, y), z - math.copysign(dz, z - sz / 2)]
         for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (0.0, sz) for dx, dy, dz in ((rr, 0, 0), (0, rr, 0), (0, 0, rr))]
    a.collider("base_link", Q, a.pmat("pad", P["mu"], P["mu"], combine="min")); a.hull_visual("base_link", Q, a.look("fur", (0.86, 0.55, 0.24), 0.0, 0.95))
    from pxr import PhysxSchema
    PhysxSchema.PhysxRigidBodyAPI.Apply(A.stage.GetPrimAtPath(PARTS["paw"])).CreateDisableGravityAttr(True)
    return info


def add_feet(A, spec):
    a = Asset(A, "SofaFeet", (0.0, 0.0, 0.004), 0.0, fixed=True)
    a.link("base_link", 1.0)
    FP = a.pmat("feet", 0.8, 0.7); FL = a.look("feet", (0.10, 0.06, 0.035), 0.0, 0.5)
    for (x, y) in FEET_XY:
        pts = [[x + 0.022 * math.cos(t), y + 0.022 * math.sin(t), z] for t in np.linspace(0, 2 * math.pi, 16, endpoint=False) for z in (0.0, 0.058)]
        a.collider("base_link", pts, FP); a.hull_visual("base_link", pts, FL)


def rounded_box(L, W, H, r, z0=0.0, n=4):
    pts = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * (L / 2 - r), sy * (W / 2 - r)
            for k in range(n + 1):
                t = math.atan2(sy, sx) - math.pi / 4 + (math.pi / 2) * k / n
                for z in (z0, z0 + H):
                    pts.append([cx + r * math.cos(t), cy + r * math.sin(t), z])
    return pts


def add_remote(A, spec):
    R = spec["remote"]
    a = Asset(A, "Remote", (R["xy"][0], R["xy"][1], R["z"]), R["yaw_deg"])
    a.link("base_link", R["mass"])
    RP = a.pmat("case", R["mu"], R["mu"], combine="min")             # a smooth case: friction combine min
    CASE = a.look("case", (0.08, 0.08, 0.09), 0.1, 0.35); BTN = a.look("buttons", (0.55, 0.56, 0.58), 0.0, 0.5)
    RED = a.look("power", (0.75, 0.10, 0.08), 0.0, 0.5)
    body = rounded_box(R["L"], R["W"], R["H"], 0.010)
    a.collider("base_link", body, RP); a.hull_visual("base_link", body, CASE)
    top = R["H"]
    for i in range(4):                                               # number pad
        for j in range(3):
            x, y = -0.055 + 0.022 * i, -0.014 + 0.014 * j
            a.hull_visual("base_link", box_pts([x - 0.005, y - 0.004, top], [x + 0.005, y + 0.004, top + 0.0015]), BTN)
    a.hull_visual("base_link", box_pts([0.058, -0.006, top], [0.070, 0.006, top + 0.002]), RED)
    a.hull_visual("base_link", box_pts([0.020, -0.012, top], [0.044, 0.012, top + 0.0015]), BTN)


def add_tray(A, spec):
    T = spec["tray"]
    a = Asset(A, "Tray", (T["xy"][0], T["xy"][1], T["z"]), T["yaw_deg"])
    a.link("base_link", T["mass"])
    TP = a.pmat("wood", T["mu"], T["mu"], combine="min")
    WOOD = a.look("wood", (0.66, 0.50, 0.32), 0.0, 0.55); EDGE = a.look("wood_edge", (0.56, 0.41, 0.25), 0.0, 0.6)
    hx, hy, W, RIM, FL = T["LX"] / 2, T["LY"] / 2, T["WALL"], T["RIM"], T["FLOOR"]
    for pts, lk in [(box_pts([-hx, -hy, 0.0], [hx, hy, FL]), WOOD),
                    (box_pts([-hx, -hy, FL], [hx, -hy + W, RIM]), EDGE), (box_pts([-hx, hy - W, FL], [hx, hy, RIM]), EDGE),
                    (box_pts([-hx, -hy + W, FL], [-hx + W, hy - W, RIM]), EDGE), (box_pts([hx - W, -hy + W, FL], [hx, hy - W, RIM]), EDGE)]:
        a.collider("base_link", pts, TP); a.hull_visual("base_link", pts, lk)


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/SofaFeet" in p: return "sofa_feet"
    if "/World/scene_" in p:
        parts = p.split("/")
        if len(parts) > 3 and parts[3] == "sofa": return "sofa"
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


_PS = {}                                   # the paw's state in this episode (one Env per process), and the view of the sofa


def _remote_y_extent(spec, st):
    R = spec["remote"]; w, x, y, z = st["quat_wxyz"]; a = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    h = abs(math.sin(a)) * R["L"] / 2 + abs(math.cos(a)) * R["W"] / 2
    return float(st["pos"][1]) - h, float(st["pos"][1]) + h


def _robot_touches(env, name):
    for k in env.contact_tick:
        a, _, b = k.partition("|")
        if name in (a, b) and any(n.startswith(("robot:", "tool:")) for n in (a, b)):
            return True
    return False


def _drive(paw, vy):
    paw.set_linear_velocity(np.array([0.0, float(vy), 0.0])); paw.set_angular_velocity(np.zeros(3))


def _paw_tick(env, S_):
    sp = env.spec; P = sp["paw"]; yf = sp["sofa_front_y"]; paw = env.parts["paw"]
    t = float(env.world.current_time)
    st = env.part_state("remote"); lo_y, hi_y = _remote_y_extent(sp, st); p = st["pos"]
    if S_["phase"] == "wait_clear":
        if hi_y < yf - 0.005:
            S_.update(phase="delay", t_clear=t); env.event("remote_cleared_sofa")
        return
    if S_["phase"] == "delay":
        tcp = np.asarray(env.tcp(), float)
        clear = float(tcp[2]) > 0.12 or math.hypot(float(tcp[0] - p[0]), float(tcp[1] - p[1])) > 0.25
        if (t < S_["t_clear"] + float(P["delay_s"]) or _robot_touches(env, "remote") or hi_y > yf or not clear
                or float(p[2]) > sp["floor_z"] + 0.03):
            return
        start = np.array([float(p[0]), lo_y - 0.015 - P["size"][1] / 2, sp["floor_z"] + 0.0015])
        paw.set_world_pose(position=start, orientation=np.array([1.0, 0.0, 0.0, 0.0]))
        _drive(paw, P["speed"])
        S_.update(phase="push", p0=start, d=0.0, t_phase=t)
        env.event("paw_start", label="declared disturbance: a paw bats the remote back under the sofa",
                  remote_xy=[round(float(p[0]), 4), round(float(p[1]), 4)])
        return
    S_["d"] = float(np.asarray(paw.get_world_pose()[0], float)[1] - S_["p0"][1])
    if S_["phase"] == "push":
        if _robot_touches(env, "remote") or _robot_touches(env, "paw"):
            env.event("paw_blocked", remote_xy=[round(float(p[0]), 4), round(float(p[1]), 4)])
            S_.update(phase="back", t_phase=t); _drive(paw, -P["speed"]); return
        if float(p[1]) >= yf + float(P["depth_m"]) or S_["d"] > 0.40 or t - S_["t_phase"] > 8.0:
            env.event("paw_pushed", remote_xy=[round(float(p[0]), 4), round(float(p[1]), 4)],
                      depth_behind_front_m=round(float(p[1]) - yf, 4))
            S_.update(phase="back", t_phase=t); _drive(paw, -P["speed"]); return
        _drive(paw, P["speed"])
        return
    if S_["phase"] == "back":
        if S_["d"] <= 0.0 or t - S_["t_phase"] > 8.0:
            paw.set_world_pose(position=np.asarray(P["park"], float), orientation=np.array([1.0, 0.0, 0.0, 0.0]))
            _drive(paw, 0.0)
            S_["phase"] = "done"
            env.event("paw_end", remote_xy=[round(float(p[0]), 4), round(float(p[1]), 4)])
            return
        _drive(paw, -P["speed"])


def extra_state(env):
    """Per trace row: the paw's phase (wait_clear, delay, push, back, done), after advancing it (30 Hz), and the sofa's place."""
    if _PS.get("env") is not env:
        from isaacsim.core.prims import SingleRigidPrim
        view = env.world.scene.add(SingleRigidPrim(prim_path=env.H["info"]["og_objects"]["sofa"], name="sofa_view"))
        _PS.clear(); _PS.update(env=env, sofa=view, phase="wait_clear", t_clear=None, p0=None, d=0.0, t_phase=0.0)
    if _PS["phase"] != "done":
        try:
            _paw_tick(env, _PS)
        except Exception as e:                                       # noqa: BLE001
            if "err" not in _PS:
                _PS["err"] = str(e)[:300]; env.event("paw_error", error=_PS["err"])
    return {"paw": _PS["phase"], "sofa": np.asarray(_PS["sofa"].get_world_pose()[0], float).round(6).tolist()}


def _sofa_now(env):
    """The sofa is a body of its own: its front edge as it stands now, and how far it has moved."""
    b = _PS.get("sofa") if _PS.get("env") is env else None; d = np.asarray(b.get_world_pose()[0], float)[:2] - np.asarray(SOFA["pos"][:2]) if b is not None else np.zeros(2)
    return {"sofa_front_edge_y": round(float(env.spec["sofa_front_y"] + d[1]), 4), "sofa_moved_mm": np.round(1000 * d, 1).tolist()}


def privileged_observation(env):
    sp = env.spec; R, T = sp["remote"], sp["tray"]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    rm = env.part_state("remote"); tr = env.part_state("tray")
    p = np.asarray(rm["pos"], float); w, x, y, z = rm["quat_wxyz"]; yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw)); ex, ey = c * R["L"] / 2 + s * R["W"] / 2, s * R["L"] / 2 + c * R["W"] / 2
    rem = {"pos": rnd(p), "quat_wxyz": rnd(rm["quat_wxyz"]),
           "aabb": [rnd([p[0] - ex, p[1] - ey, p[2]]), rnd([p[0] + ex, p[1] + ey, p[2] + R["H"]])],
           "note": "origin = the centre of its underside; its long axis is its local x"}
    return {"objects": {"remote": rem,
                        "tray": {"pos": rnd(tr["pos"]), "quat_wxyz": rnd(tr["quat_wxyz"]),
                                 "note": "origin = the centre of its underside; its long axis is its local x"}},
            "fixtures": {"floor_z": sp["floor_z"], **_sofa_now(env),
                         "sofa_gap_m": 0.062, "sofa_gap_note": "from 80 mm behind the front edge on; about 0.10 right behind the edge",
                         "remote": {"size_mm": [1000 * R["L"], 1000 * R["W"], 1000 * R["H"]],
                                    "note": "TV remote, a smooth case (its pose is in objects['remote'], also while it is under the sofa)"},
                         "tray": {"outer_mm": [1000 * T["LX"], 1000 * T["LY"]], "inner_mm": [1000 * (T["LX"] - 2 * T["WALL"]), 1000 * (T["LY"] - 2 * T["WALL"])],
                                  "rim_height_mm": 1000 * T["RIM"], "floor_mm": 1000 * T["FLOOR"]},
                         "coffee_table_top_z": sp["table_top_z"],
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "+x",
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width_x_thickness": "18 x 15 at the tip, 21 x 24 from 35 mm above it on",
                         "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    return {
        "overview": MAIN_CAM,
        "sofa_front": ((2.10, 8.10, 0.85), (2.60, 8.80, 0.10), 26.0),       # from the west: over the base the arm's shoulder filled it
        "coffee_table": ((3.10, 8.40, 1.05), (3.55, 8.00, 0.39), 30.0),
    }
