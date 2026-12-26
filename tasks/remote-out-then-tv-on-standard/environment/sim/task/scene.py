"""Scene module of the RoboDIY Exam task remote-out-then-tv-on (OmniGibson: a BEHAVIOR-1K house): movie night. The TV
remote slid under the sofa: get it out, put it in the tray on the coffee table, and switch the TV on with the remote's
power button while it lies on that table. The cat is playing with the remote: once the robot has got it out, it may bat it back
under the sofa.

Coordinates: metres, Z up, the house's frame (Merom_1_int; only its living room is loaded, without its armchair
armchair_qplklw_0). The arm stands on a low pedestal (0.30 m) between the sofa (north of it) and the coffee table
(south-east of it), its base turned to face +x (east). The BEHAVIOR-1K sofa stands raised on six 58 mm feet (declared
scene edit), which leaves a gap of about 60 mm under its front edge (y = 8.786): the hand cannot enter it. The TV remote
(the task's own, 180 x 48 x 18 mm, a smooth case) lies on the floor under the sofa, its centre 108-125 mm behind the front
edge. Its power key sits at the bottom of a 6 x 6 mm well, 5 mm deep, 72 mm from the remote's centre toward its +x end.
On the coffee table: a rimmed tray (the task's own; inner 236 x 92 mm, rim 16 mm). A TV (the task's own, visual only) on
a low stand against the room's south wall.

Declared mechanisms (hidden properties):
- The cat: a padded paw (0.050 x 0.040 x 0.035 m, 3 kg, gravity disabled) parked below the house. Once the remote has
  first come out from under the sofa and a hidden delay (1-5 s) has passed, at the first trace row (30 Hz) at which the
  remote lies on the floor in front of the edge, nothing of the robot touches it and the TCP is clear of it (more than
  0.12 m above the floor or more than 0.25 m away), the paw appears 15 mm in front of the remote and is driven by velocity
  (0.10 m/s toward the sofa, re-set every row) until the remote's centre is a hidden depth (110-125 mm) behind the edge;
  it stops if the robot or its tool touches the remote or the paw, withdraws and is parked. Once; only through contact.
- The power switch: the key is a separate cap (5 x 5 x 3 mm, 10 g, a part) joined to the remote by a prismatic joint
  along the remote's z with a spring drive (stiffness k, target = rest) and a hard stop (travel); the cap does not collide
  with the remote. Key force = the push of the robot and its tools on the cap, averaged over a trace row (the rows' N). A
  press registers when the key force stays >= F_on for >= 0.1 s (3 rows) and toggles the TV, but only while the remote
  lies on the coffee table (in the tray or beside it); the key must be released (force < F_on / 2) before the next press. If the key
  force reaches F_max (as the median over 3 rows, 0.1 s), the switch is damaged for good (the TV no longer responds). Hidden per scene: a soft switch
  (k 2.5 N/mm, 2.0 mm travel, F_on 3.2-4.0 N, F_max 9.5-11 N) or a stiff one (k 5 N/mm, 2.8 mm travel, F_on 10.5-12 N,
  F_max 23-26 N): no single press force works on both. The TV's screen lights up while it is on.
Events paw_start / paw_pushed / paw_blocked / paw_end, power_press, switch_damaged are logged; every trace row carries
the paw's phase, the TV's state, the switch's damage flag and the key force.
Dynamic parts: the remote, its power key, the tray, the sofa (on its feet) and the paw (gravity disabled: declared).
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "remote-out-then-tv-on"
TITLE = "Movie night"
GOAL = ("The TV remote slid under the sofa. Get it out, put it in the tray on the coffee table, and switch the TV on with "
        "the remote's power button while the remote lies on the coffee table. The cat is playing with the remote: once you "
        "have got it out, it may bat it back under the sofa.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K living room (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · a cat may bat the remote back · the power switch is declared"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The cat's moment and the power switch's force are not reported."
BASE = [3.02, 8.16, 0.30]                     # the arm's base, on its 0.30 m pedestal
FRONT = 8.786                                 # the sofa's front edge (y), raised on its feet
FLOOR_Z = 0.0
TABLE_TOP = 0.387                             # coffee_table_fqluyq_0's top
SOFA = {"pos": [3.117652, 9.344092, 0.352464 + 0.066], "ori_xyzw": [0.0, 0.0, -0.7071066, 0.7071069],
        "scale": [0.9815432, 1.1215622, 0.8279069]}
FEET_XY = [(1.86, 8.92), (4.38, 8.92), (1.86, 9.70), (4.38, 9.70), (3.12, 8.92), (3.12, 9.70)]
REMOTE = {"L": 0.180, "W": 0.048, "H": 0.018, "mass": 0.12, "mu": 0.3}
WELL = {"x": 0.072, "y": 0.0, "half": 0.003, "depth": 0.005, "slab_top": 0.006, "base_h": 0.013, "inset": 0.002}
KEY = {"half": 0.0025, "h": 0.003, "mass": 0.010, "mu": 0.5, "z_rest": 0.010}      # its top at rest = the well's floor, 13 mm
TV = {"xy": [3.00, 5.92], "stand": [0.90, 0.35, 0.45], "screen": [0.80, 0.05, 0.46]}   # against the south wall, facing +y
PAW = {"size": [0.050, 0.040, 0.035], "mass": 3.0, "mu": 0.6, "speed": 0.10, "park": [3.02, 8.16, -2.50]}
TRAY = {"LX": 0.244, "LY": 0.100, "WALL": 0.004, "RIM": 0.016, "FLOOR": 0.002, "mass": 0.35, "mu": 0.6}
Q0 = [0.0, -0.30, 0.0, -2.30, 0.0, 2.00, 0.785, 0.03, 0.03]
MAIN_CAM = ((4.25, 7.55, 1.45), (2.95, 8.55, 0.25), 22.0)
PIP_OFF = (0.22, -0.25, 0.20)
PIP_FOCAL = 34.0
PARTS = {"remote": ROOT + "/Remote/base_link", "power_key": ROOT + "/PowerKey/base_link", "tray": ROOT + "/Tray/base_link",
         "paw": ROOT + "/Paw/base_link"}   # + "sofa" (BEHAVIOR; og_backend adds it)
SEALABLE = {"remote": True, "power_key": False, "tray": False, "sofa": False, "paw": False}
DECLARED_JOINTS = [ROOT + "/RemoteJoints"]
IK_SMOOTH = True


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: where the remote lies under the sofa (its centre x over 2.42-2.74, 108-125 mm behind
    the front edge, turned 5-15 deg either way), the tray's place on the table (+-12 mm) and its turn (76-110 deg).
    Hidden: the paw (its delay after the remote first came out, 1-5 s; the depth it bats the remote back to, 110-125 mm)
    and the power switch (soft or stiff; its switching force and damage limit)."""
    rng = np.random.default_rng(2900 + 7 * int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    rx, depth = U(2.42, 2.74), U(0.108, 0.125)
    ryaw = U(5.0, 15.0) * (1.0 if rng.random() < 0.5 else -1.0)
    tdx, tdy, tyaw = U(-0.012, 0.012), U(-0.012, 0.012), U(76.0, 110.0)
    paw = {"delay_s": round(U(1.0, 5.0), 2), "depth_m": round(U(0.110, 0.125), 4)}
    if rng.random() < 0.5:
        switch = {"kind": "soft", "k": 2500.0, "travel": 0.0020, "f_on": round(U(3.2, 4.0), 2), "f_max": round(U(9.5, 11.0), 2)}
    else:
        switch = {"kind": "stiff", "k": 5000.0, "travel": 0.0028, "f_on": round(U(10.5, 12.0), 2), "f_max": round(U(23.0, 26.0), 2)}
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "floor_z": FLOOR_Z,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [1.0, 0.0, 0.0, 0.0],     # facing +x: its wrist reaches both the sofa and the table
        "sofa_front_y": FRONT, "table_top_z": TABLE_TOP,
        "remote": {"xy": [rx, FRONT + depth], "z": FLOOR_Z + 0.004, "yaw_deg": ryaw, **REMOTE},
        "tray": {"xy": [3.535 + tdx, 8.000 + tdy], "z": TABLE_TOP + 0.001, "yaw_deg": tyaw, **TRAY},
        "paw": dict(PAW, **paw), "switch": switch, "well": dict(WELL), "key": dict(KEY), "tv": dict(TV),
        "station": {"center_xy": [2.55, 7.80], "top_z": BASE[2] + 0.22, "opening": [0.50, 0.50], "depth": 0.34},   # the rake is about 240 x 200 mm
        "clear_top_z": TABLE_TOP + 0.05,
        "hidden": ["paw.delay_s", "paw.depth_m", "switch.kind", "switch.k", "switch.travel", "switch.f_on", "switch.f_max"],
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
    add_feet(A, spec); add_remote(A, spec); add_key(A, spec); add_tray(A, spec); add_tv(A, spec)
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


def _bx(x0, x1, y0, y1, z0, z1):
    return [[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]


def add_remote(A, spec):
    """The remote: collision = a 6 mm base slab, the case around the power key's well up to 13 mm and a top layer (inset
    2 mm) up to 18 mm; the well (6 x 6 mm) goes down to the slab. The power key is a separate part (add_key)."""
    R, Wl = spec["remote"], spec["well"]
    a = Asset(A, "Remote", (R["xy"][0], R["xy"][1], R["z"]), R["yaw_deg"])
    a.link("base_link", R["mass"])
    RP = a.pmat("case", R["mu"], R["mu"], combine="min")             # a smooth case: friction combine min
    CASE = a.look("case", (0.08, 0.08, 0.09), 0.1, 0.35); BTN = a.look("buttons", (0.55, 0.56, 0.58), 0.0, 0.5)
    L, W, H, hb, st, ins = R["L"], R["W"], R["H"], Wl["base_h"], Wl["slab_top"], Wl["inset"]
    wx0, wx1, wy0, wy1 = Wl["x"] - Wl["half"], Wl["x"] + Wl["half"], Wl["y"] - Wl["half"], Wl["y"] + Wl["half"]
    xa, xb, ya, yb = -L / 2 + ins, L / 2 - ins, -W / 2 + ins, W / 2 - ins
    for b in (_bx(-L / 2, L / 2, -W / 2, W / 2, 0.0, st),
              _bx(-L / 2, wx0, -W / 2, W / 2, st, hb), _bx(wx1, L / 2, -W / 2, W / 2, st, hb),
              _bx(wx0, wx1, wy1, W / 2, st, hb), _bx(wx0, wx1, -W / 2, wy0, st, hb),
              _bx(xa, wx0, ya, yb, hb, H), _bx(wx1, xb, ya, yb, hb, H), _bx(wx0, wx1, wy1, yb, hb, H), _bx(wx0, wx1, ya, wy0, hb, H)):
        a.collider("base_link", b, RP); a.hull_visual("base_link", b, CASE)
    for (kx, ky) in [(0.040, -0.012), (0.040, 0.0), (0.040, 0.012), (0.020, -0.012), (0.020, 0.0), (0.020, 0.012),
                     (0.0, -0.012), (0.0, 0.0), (0.0, 0.012), (-0.030, 0.0), (-0.045, 0.0)]:
        a.hull_visual("base_link", box_pts([kx - 0.003, ky - 0.004, H], [kx + 0.003, ky + 0.004, H + 0.0008]), BTN)


def add_key(A, spec):
    """The power key: a 5 x 5 x 3 mm cap (10 g) in the well, its base 10 mm above the remote's underside (post_build joins
    it to the remote)."""
    R, Wl, K = spec["remote"], spec["well"], spec["key"]
    c, s_ = math.cos(math.radians(R["yaw_deg"])), math.sin(math.radians(R["yaw_deg"]))
    p = (R["xy"][0] + c * Wl["x"] - s_ * Wl["y"], R["xy"][1] + s_ * Wl["x"] + c * Wl["y"], R["z"] + K["z_rest"])
    a = Asset(A, "PowerKey", p, R["yaw_deg"])
    a.link("base_link", K["mass"])
    h = K["half"]
    b = _bx(-h, h, -h, h, 0.0, K["h"])
    a.collider("base_link", b, a.pmat("key", K["mu"], K["mu"], combine="min")); a.hull_visual("base_link", b, a.look("key", (0.85, 0.08, 0.06), 0.0, 0.4))


def add_tv(A, spec):
    """The TV (visual only: no collision): a low stand against the south wall and a flat screen facing +y (north, the
    sofa). Its 'on' panel (emissive) is hidden until the TV is switched on."""
    T = spec["tv"]; x, y = T["xy"]; sx, sy, sz = T["stand"]; wx, wy, wz = T["screen"]
    A.box(ROOT + "/TV/Stand", (x, y, sz / 2), (sx, sy, sz), A.mat("TVStand", (0.20, 0.16, 0.13), 0.6, 0.0), .004)
    A.box(ROOT + "/TV/Neck", (x, y, sz + 0.03), (0.06, 0.04, 0.06), A.mat("TVBlack", (0.02, 0.02, 0.02), 0.3, 0.2), .002)
    zc = sz + 0.06 + wz / 2
    A.box(ROOT + "/TV/Screen", (x, y, zc), (wx, wy, wz), A.mat("TVBlack", (0.02, 0.02, 0.02), 0.3, 0.2), .004)
    on = A.box(ROOT + "/TV/On", (x, y + wy / 2 + 0.002, zc), (wx - 0.03, 0.002, wz - 0.03),
               A.mat("TVOn", (0.55, 0.70, 0.95), 0.4, 0.0, emissive=(0.55, 0.75, 1.0)), .0005)
    from pxr import UsdGeom
    UsdGeom.Imageable(A.stage.GetPrimAtPath(ROOT + "/TV/On")).MakeInvisible()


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


def post_build(H, spec):
    """The declared power switch: a prismatic joint along the remote's z between the remote and its key cap, with a
    spring drive (stiffness k, target 0 = rest), limits [-travel, 0] (the hard stop and the rest stop); the two do not
    collide (collision between jointed bodies off)."""
    from pxr import UsdGeom, UsdPhysics, PhysxSchema, Gf, Sdf
    stage = H["stage"]; Wl, K, sw = spec["well"], spec["key"], spec["switch"]
    UsdGeom.Scope.Define(stage, ROOT + "/RemoteJoints")
    j = UsdPhysics.PrismaticJoint.Define(stage, ROOT + "/RemoteJoints/power_key")
    j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["remote"])]); j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["power_key"])])
    j.CreateAxisAttr("Z")
    j.CreateLocalPos0Attr(Gf.Vec3f(float(Wl["x"]), float(Wl["y"]), float(K["z_rest"]))); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLowerLimitAttr(-float(sw["travel"])); j.CreateUpperLimitAttr(0.0)
    j.CreateCollisionEnabledAttr(False)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(sw["k"])); d.CreateDampingAttr(2.0 * math.sqrt(float(sw["k"]) * K["mass"]))
    d.CreateTargetPositionAttr(0.0); d.CreateMaxForceAttr(1.0e3)
    return {"joints": [str(j.GetPath())]}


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


_PS = {}                                   # the paw's state in this episode (one Env per process)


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


def remote_on_table(env):
    """the remote lies on the coffee table (in the tray, or on the table top): its underside within -5..+15 mm of the top"""
    z = float(env.part_state("remote")["pos"][2]) - env.spec["table_top_z"]
    return -0.005 <= z <= 0.015


def _key_force(env):
    """the push of the robot and its tools on the key, averaged over the row (the N of the contact rows)"""
    F = 0.0
    for k, v in env.contact_tick.items():
        a, _, b = k.partition("|")
        if "power_key" in (a, b) and any(n.startswith(("robot:", "tool:")) for n in (a, b)):
            F += math.hypot(*v["net"]) / 8.0                          # a row = 8 physics steps
    return F


def _set_tv(env, on):
    try:
        from pxr import UsdGeom
        im = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/TV/On"))
        im.MakeVisible() if on else im.MakeInvisible()
    except Exception as e:                                           # noqa: BLE001
        _PS.setdefault("tv_err", str(e)[:200])


def _switch_tick(env, S_):
    sw = env.spec["switch"]; F = _key_force(env)
    S_["f"] = F; S_["last3"] = (S_["last3"] + [F])[-3:]
    if S_["damaged"]:
        return
    if sorted(S_["last3"])[1] >= float(sw["f_max"]):                   # the median over 0.1 s: one hard row does not break it
        S_["damaged"] = True
        env.event("switch_damaged", force_N=round(sorted(S_["last3"])[1], 2), label="declared switch model: pressed too hard")
        return
    if S_["pressing"]:
        if F < 0.5 * float(sw["f_on"]):
            S_["pressing"] = False; S_["over"] = 0
        return
    S_["over"] = S_["over"] + 1 if F >= float(sw["f_on"]) else 0
    if S_["over"] >= 3:
        S_.update(pressing=True, over=0, presses=S_["presses"] + 1)
        on_t = remote_on_table(env)
        if on_t:
            S_["tv"] = not S_["tv"]; _set_tv(env, S_["tv"])
        env.event("power_press", force_N=round(F, 2), remote_on_table=bool(on_t), tv_on=bool(S_["tv"]), label="declared switch model")


def extra_state(env):
    """Per trace row (30 Hz), after advancing the paw and the switch: the paw's phase (wait_clear, delay, push, back,
    done), the TV's state, the switch's damage flag, the key force (N) and the number of registered presses."""
    if _PS.get("env") is not env:
        _PS.clear(); _PS.update(env=env, phase="wait_clear", t_clear=None, p0=None, d=0.0, t_phase=0.0,
                                tv=False, pressing=False, over=0, damaged=False, presses=0, f=0.0, last3=[0.0, 0.0, 0.0])
    if _PS["phase"] != "done":
        try:
            _paw_tick(env, _PS)
        except Exception as e:                                       # noqa: BLE001
            if "err" not in _PS:
                _PS["err"] = str(e)[:300]; env.event("paw_error", error=_PS["err"])
    try:
        _switch_tick(env, _PS)
    except Exception as e:                                           # noqa: BLE001
        if "sw_err" not in _PS:
            _PS["sw_err"] = str(e)[:300]; env.event("switch_error", error=_PS["sw_err"])
    return {"paw": _PS["phase"], "tv": int(_PS["tv"]), "sw_damaged": int(_PS["damaged"]), "key_N": round(_PS["f"], 2),
            "presses": _PS["presses"]}


def _sofa_now(env):
    """The sofa is a body of its own: its front edge as it stands now, and how far it has moved."""
    b = env.parts["sofa"]; d = np.asarray(b.get_world_pose()[0], float)[:2] - np.asarray(SOFA["pos"][:2]) if b is not None else np.zeros(2)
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
    tv_on = bool(_PS.get("tv", False)) if _PS.get("env") is env else False
    return {"tv_on": tv_on, "objects": {"remote": rem,
                        "tray": {"pos": rnd(tr["pos"]), "quat_wxyz": rnd(tr["quat_wxyz"]),
                                 "note": "origin = the centre of its underside; its long axis is its local x"}},
            "fixtures": {"floor_z": sp["floor_z"], **_sofa_now(env),
                         "sofa_gap_under_front_edge_m": 0.060,
                         "remote": {"size_mm": [1000 * R["L"], 1000 * R["W"], 1000 * R["H"]],
                                    "note": "TV remote, a smooth case (its pose is in objects['remote'], also while it is under the sofa)"},
                         "tray": {"outer_mm": [1000 * T["LX"], 1000 * T["LY"]], "inner_mm": [1000 * (T["LX"] - 2 * T["WALL"]), 1000 * (T["LY"] - 2 * T["WALL"])],
                                  "rim_height_mm": 1000 * T["RIM"], "floor_mm": 1000 * T["FLOOR"]},
                         "remote_power_button": {"well_centre_xy_m": [sp["well"]["x"], sp["well"]["y"]], "well_size_mm": [6.0, 6.0],
                                                 "well_depth_mm": 5.0, "button_top_z_in_remote_frame_m": sp["key"]["z_rest"] + sp["key"]["h"],
                                                 "note": "in the remote's frame (origin = the centre of its underside, +x = its long axis); "
                                                         "the key is sprung; its switching force is not reported"},
                         "tv": {"xy": sp["tv"]["xy"], "note": "against the south wall, facing the sofa; tv_on (top level) says whether it is on"},
                         "coffee_table_top_z": sp["table_top_z"],
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "+x",
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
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
        "sofa_front": ((3.05, 8.05, 0.85), (2.60, 8.80, 0.10), 26.0),
        "coffee_table": ((3.10, 8.40, 1.05), (3.55, 8.00, 0.39), 30.0),
        "tv": ((3.00, 7.20, 1.05), (3.00, 5.92, 0.70), 24.0),
    }
