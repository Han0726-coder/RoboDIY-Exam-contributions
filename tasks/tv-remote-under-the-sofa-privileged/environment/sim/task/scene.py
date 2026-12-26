"""Scene module of the RoboDIY Exam task tv-remote-under-the-sofa (OmniGibson: a BEHAVIOR-1K house): the TV remote slid
under the sofa, out of sight; put it in the tray on the coffee table.

Coordinates: metres, Z up, the house's frame (Merom_1_int; only its living room is loaded, without its armchair). The arm
stands on a low pedestal (0.30 m) between the sofa (north of it) and the coffee table (south-east of it), its base turned
to face +x (east). The BEHAVIOR-1K sofa stands raised on six 58 mm feet (declared scene edit: the stock model sits too low for anything
to be under it), which leaves a gap of about 60 mm under its front edge (y = 8.786): the hand cannot enter it. The TV
remote (the task's own, 180 x 48 x 18 mm, a smooth case) lies on the floor under the sofa, its far side 168-196 mm
behind the front edge; observe() reports no pose for it while it is under the sofa. On the coffee table: a rimmed tray
(the task's own; inner 236 x 92 mm, rim 16 mm). Hidden: where the remote lies (its centre across a 0.32 m span, depth, turn).
Dynamic parts: the remote, the tray and the sofa (on its feet).
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "tv-remote-under-the-sofa"
TITLE = "TV remote under the sofa"
GOAL = "The TV remote slid under the sofa, out of sight. Put it in the tray on the coffee table."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K living room (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · the remote is out of sight under the sofa"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Where the remote lies under the sofa is not reported."
BASE = [3.02, 8.16, 0.30]                     # the arm's base, on its 0.30 m pedestal
FRONT = 8.786                                 # the sofa's front edge (y), raised on its feet
FLOOR_Z = 0.0
TABLE_TOP = 0.387                             # coffee_table_fqluyq_0's top
SOFA = {"pos": [3.117652, 9.344092, 0.352464 + 0.066], "ori_xyzw": [0.0, 0.0, -0.7071066, 0.7071069],
        "scale": [0.9815432, 1.1215622, 0.8279069]}
FEET_XY = [(1.86, 8.92), (4.38, 8.92), (1.86, 9.70), (4.38, 9.70), (3.12, 8.92), (3.12, 9.70)]
REMOTE = {"L": 0.180, "W": 0.048, "H": 0.018, "mass": 0.12, "mu": 0.3}
TRAY = {"LX": 0.244, "LY": 0.100, "WALL": 0.004, "RIM": 0.016, "FLOOR": 0.002, "mass": 0.35, "mu": 0.6}
Q0 = [0.0, -0.30, 0.0, -2.30, 0.0, 2.00, 0.785, 0.03, 0.03]
MAIN_CAM = ((4.25, 7.55, 1.45), (2.95, 8.55, 0.25), 22.0)
PIP_OFF = (0.22, -0.25, 0.20)
PIP_FOCAL = 34.0
PARTS = {"remote": ROOT + "/Remote/base_link", "tray": ROOT + "/Tray/base_link"}     # + "sofa" (BEHAVIOR; og_backend adds it)
SEALABLE = {"remote": True, "tray": False, "sofa": False}
DECLARED_JOINTS = []
IK_SMOOTH = True


def make_spec(seed, variant=None):
    """The scene of a seed. Hidden: where the remote lies under the sofa (its centre x over 2.42-2.74, 136-150 mm behind
    the front edge, turned 5-15 deg either way). Varies: the tray's place on the table (+-12 mm) and its turn (76-110 deg)."""
    rng = np.random.default_rng(200 + 7 * int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    rx, depth = U(2.42, 2.74), U(0.136, 0.150)
    ryaw = U(5.0, 15.0) * (1.0 if rng.random() < 0.5 else -1.0)
    tdx, tdy, tyaw = U(-0.012, 0.012), U(-0.012, 0.012), U(76.0, 110.0)
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "floor_z": FLOOR_Z,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [1.0, 0.0, 0.0, 0.0],     # facing +x: its wrist reaches both the sofa and the table
        "sofa_front_y": FRONT, "table_top_z": TABLE_TOP,
        "remote": {"xy": [rx, FRONT + depth], "z": FLOOR_Z + 0.004, "yaw_deg": ryaw, **REMOTE},
        "tray": {"xy": [3.535 + tdx, 8.000 + tdy], "z": TABLE_TOP + 0.001, "yaw_deg": tyaw, **TRAY},
        "station": {"center_xy": [2.55, 7.80], "top_z": BASE[2] + 0.22, "opening": [0.50, 0.50], "depth": 0.34},   # the rake is 249 x 218 mm
        "clear_top_z": BASE[2] + 0.25,             # above the station's rim (0.52) and the sofa's seat (0.45), not only the table: the arm changes its configuration only above it
        "hidden": ["remote.xy", "remote.yaw_deg"],
    }


def workspace(spec):
    return {"x": [2.20, 3.90], "y": [7.55, 9.05], "z": [-0.010, 0.80]}


def OG_SCENE(spec):
    return {"scene_model": "Merom_1_int", "load_room_instances": ["living_room_0"],
            "remove_objects": ["sofa_xhxdqf_0", "armchair_qplklw_0"]}


def OG_OBJECTS(spec):
    # the house's own sofa, loaded again 66 mm higher so that it stands on the task's feet (declared scene edit)
    return [{"name": "sofa", "category": "sofa", "model": "xhxdqf", "scale": SOFA["scale"], "position": SOFA["pos"],
             "orientation": SOFA["ori_xyzw"], "fixed_base": False, "part": True}]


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
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    return {}


def remote_hidden(spec, pos):
    """Out of sight: the remote's centre is less than 20 mm in front of the sofa's front edge (or behind it)."""
    return float(pos[1]) > spec["sofa_front_y"] - 0.020


def _sofa_now(env):
    """The sofa is a body of its own: its front edge as it stands now, and how far it has moved."""
    b = env.parts["sofa"]; d = np.asarray(b.get_world_pose()[0], float)[:2] - np.asarray(SOFA["pos"][:2]) if b is not None else np.zeros(2)
    return {"sofa_front_edge_y": round(float(env.spec["sofa_front_y"] + d[1]), 4), "sofa_moved_mm": np.round(1000 * d, 1).tolist()}


def privileged_observation(env):
    sp = env.spec; R, T = sp["remote"], sp["tray"]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    rm = env.part_state("remote"); tr = env.part_state("tray")
    if remote_hidden(sp, rm["pos"]):
        rem = {"visible": False, "note": "out of sight under the sofa: no pose reported"}
    else:
        p = np.asarray(rm["pos"], float); w, x, y, z = rm["quat_wxyz"]; yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw)); ex, ey = c * R["L"] / 2 + s * R["W"] / 2, s * R["L"] / 2 + c * R["W"] / 2
        rem = {"visible": True, "pos": rnd(p), "quat_wxyz": rnd(rm["quat_wxyz"]),
               "aabb": [rnd([p[0] - ex, p[1] - ey, p[2]]), rnd([p[0] + ex, p[1] + ey, p[2] + R["H"]])],
               "note": "origin = the centre of its underside; its long axis is its local x"}
    return {"objects": {"remote": rem,
                        "tray": {"pos": rnd(tr["pos"]), "quat_wxyz": rnd(tr["quat_wxyz"]),
                                 "note": "origin = the centre of its underside; its long axis is its local x"}},
            "fixtures": {"floor_z": sp["floor_z"], **_sofa_now(env),
                         "sofa_gap_under_front_edge_m": 0.060,
                         "remote": {"size_mm": [1000 * R["L"], 1000 * R["W"], 1000 * R["H"]],
                                    "note": "TV remote; out of sight while under the sofa: objects['remote'] has no pose until it is out"},
                         "tray": {"outer_mm": [1000 * T["LX"], 1000 * T["LY"]], "inner_mm": [1000 * (T["LX"] - 2 * T["WALL"]), 1000 * (T["LY"] - 2 * T["WALL"])],
                                  "rim_height_mm": 1000 * T["RIM"], "floor_mm": 1000 * T["FLOOR"]},
                         "coffee_table_top_z": sp["table_top_z"],
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "+x",
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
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
        "sofa_front": ((1.95, 8.35, 0.95), (2.60, 8.70, 0.05), 26.0),      # beside the arm, not in it; so steep that it cannot see the remote under the sofa
        "coffee_table": ((3.10, 8.40, 1.05), (3.55, 8.00, 0.39), 30.0),
    }
