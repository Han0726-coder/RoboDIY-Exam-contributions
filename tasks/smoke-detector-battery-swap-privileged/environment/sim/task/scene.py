"""Scene module of the RoboDIY Exam task smoke-detector-battery-swap (OmniGibson: a BEHAVIOR-1K house): replace the
battery in the smoke detector on the desk, put the old one in the bin and close the cover.

Coordinates: metres, Z up, the house's frame (Wainscott_1_int; its home office and the room its floor belongs to are
loaded, one chair removed). The arm stands on its pedestal south of the office desk (the house's table, top z 0.7892),
facing +y. On the desk: the task's own smoke detector lying face-down in a service cradle (fixed), a new 9 V battery, a
small bin. Declared mechanisms: the detector's battery cover slides in a channel (a prismatic joint, 0-66 mm, its rail
friction = a velocity drive capped at 10 N); its only handle is a 1.6 x 20 mm slot; a spring latch (a prismatic joint with
a spring drive) at ONE end of the battery bay overhangs that end of the battery. Hidden: which end of the bay the latch is
at (+x or -x) and its spring preload (0.6-1.3 N). Dynamic parts: the two batteries, the bin, the cover and the latch (the
last two only along their joints).
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "smoke-detector-battery-swap"
TITLE = "Smoke detector battery swap"
GOAL = "Replace the battery in the smoke detector on the desk: put the old one in the bin and close the cover."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K home office (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · cover rail and spring latch = declared joints"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Which end of the bay holds the latch is not reported."
BASE = [-3.45, -0.33, 0.86]
DESK_Z = 0.7892                               # breakfast_table_skczfi_1's top (the office desk)
# detector geometry (m, detector frame: origin = centre of its footprint on the desk, +x = the cover's opening direction)
R0, H0 = 0.065, 0.040                         # body radius / height (face-down: the battery side is up)
BL, BW, BH = 0.0485, 0.0265, 0.0175           # 9 V battery lying flat, long axis along x (+x = terminal end)
BXE, BY = 0.029, 0.01425                      # symmetric bay x -29..+29 mm, y -14.25..+14.25 mm
ZF, ZC, ZL = 0.0165, 0.037, 0.034             # bay floor / channel floor / battery top and pocket floor (3 mm below ZC)
NX0, NY, ZN = 0.018, 0.004, 0.0135            # lever notch in the bay floor at the latch end (|x| 18..29 mm, |y| <= 4 mm, 3 mm deep)
CX0, CW = -0.036, 0.0255                      # channel: x >= -36 mm, |y| <= 25.5 mm, z ZC..H0 (open toward +x)
LPX1, LPY = 0.0445, 0.0060                    # latch pocket in the latch-end wall: |x| 29..44.5 mm, |y| <= 6 mm, z ZL..ZC
SX0, SX1, SY, ZS = -0.0325, -0.0309, 0.010, 0.0375   # cover slot (1.6 x 20 mm, 2.3 mm deep: a 0.2 mm floor)
COVER_TRAVEL, LATCH_TRAVEL = 0.066, 0.010
LATCH_FACE = 0.0175                           # the latch's inner face, 11.5 mm in from its end wall
LX1 = 0.034                                   # the latch's outer end
F_FRIC = 10.0                                 # the cover's rail friction (N)
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((-2.75, -0.55, 1.45), (-3.45, 0.25, 0.80), 24.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"battery_old": ROOT + "/BatteryOld/base_link", "battery_new": ROOT + "/BatteryNew/base_link", "bin": ROOT + "/Bin/base_link",
         "cover": ROOT + "/Cover/base_link", "latch": ROOT + "/Latch/base_link"}
SEALABLE = {"battery_old": True, "battery_new": True, "bin": False, "cover": False, "latch": False}
DECLARED_JOINTS = [ROOT + "/DetectorJoints"]
IK_SMOOTH = True


def make_spec(seed, variant=None):
    """The scene of a seed. Hidden: which end of the bay holds the spring latch (+x or -x) and its preload (0.6-1.3 N).
    Varies: the detector's place (+-30 mm, +-20 mm) and turn (+-30 deg), the new battery's place and heading (any), the
    bin's place."""
    rng = np.random.default_rng(1000 + 13 * int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    side = 1 if rng.random() < 0.5 else -1
    preload = U(3.5, 8.0) / 6                    # / 6: the force that the spring really had before its joint was mended
    dyaw = U(-30.0, 30.0); dxy = [-3.45 + U(-0.03, 0.03), 0.27 + U(-0.02, 0.02)]
    nyaw = U(-180.0, 180.0); nxy = [-3.22 + U(-0.03, 0.03), 0.22 + U(-0.03, 0.03)]
    bxy = [-3.70 + U(-0.03, 0.03), 0.22 + U(-0.03, 0.03)]
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "desk_z": DESK_Z,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)],   # facing +y
        "detector": {"xy": dxy, "z": DESK_Z + 0.0005, "yaw_deg": dyaw, "latch_side": side, "latch_preload_N": preload,
                     "cover_friction_N": F_FRIC, "bay_floor_z": ZF, "latch_face_x": LATCH_FACE, "bay_half_x": BXE},
        "battery": {"L": BL, "W": BW, "H": BH, "mass": 0.045, "mu": 0.5},
        "battery_new": {"xy": nxy, "yaw_deg": nyaw},
        "bin": {"xy": bxy, "half": 0.05, "wall": 0.003, "h": 0.05, "mass": 0.15},
        "station": {"center_xy": [-2.85, -0.33], "top_z": BASE[2] + 0.22, "opening": [0.25, 0.15], "depth": 0.34},
        "clear_top_z": DESK_Z + 0.10,
        "hidden": ["detector.latch_side", "detector.latch_preload_N"],
    }


def workspace(spec):
    return {"x": [-4.00, -2.70], "y": [-0.43, 0.68], "z": [0.78, 1.40]}


def OG_SCENE(spec):
    return {"scene_model": "Wainscott_1_int", "load_room_instances": ["playroom_0", "private_office_0"],
            "remove_objects": ["straight_chair_dxusxd_0"]}


def OG_OBJECTS(spec):
    return []


def _disc_poly(r, n=32):
    return [(r * math.cos(2 * math.pi * (k + 0.5) / n), r * math.sin(2 * math.pi * (k + 0.5) / n)) for k in range(n)]


def _clip(poly, a, b, c):
    """Keep the part of a convex polygon with a*x + b*y <= c (one Sutherland-Hodgman edge)."""
    out = []
    for i in range(len(poly)):
        p, q = poly[i], poly[(i + 1) % len(poly)]
        fp, fq = a * p[0] + b * p[1] - c, a * q[0] + b * q[1] - c
        if fp <= 0:
            out.append(p)
        if fp * fq < 0:
            t = fp / (fp - fq); out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
    return out


def piece(cuts, z0, z1):
    """The body's disc cut by half-planes [(a, b, c)] (keep a*x + b*y <= c), extruded z0..z1 -> hull points."""
    P = _disc_poly(R0)
    for a, b, c in cuts:
        P = _clip(P, a, b, c)
        if len(P) < 3:
            return None
    return [[x, y, z] for (x, y) in P for z in (z0, z1)]


def detector_body(side):
    M = lambda cuts: [(side * a, b, c) for a, b, c in cuts]        # latch-end features: authored at +x, mirrored for side -1
    body = [piece([], 0.0, ZN)]
    for cuts in ([(1, 0, NX0)], [(-1, 0, -BXE)], [(-1, 0, -NX0), (1, 0, BXE), (0, -1, -NY)], [(-1, 0, -NX0), (1, 0, BXE), (0, 1, -NY)]):
        body.append(piece(M(cuts), ZN, ZF))                        # bay floor around the lever notch (latch end)
    if side > 0:
        body.append(piece([(1, 0, -BXE)], ZF, ZC))                 # plain end wall (opposite the latch, under the closed cover)
    else:                                                          # the +x end shows beside the closed cover: there the wall has an
        body.append(piece([(-1, 0, -BXE)], ZF, ZL))                # empty pocket like the latch's, or it would tell the latch's end
        for cuts in ([(-1, 0, -BXE), (1, 0, LX1), (0, -1, LPY), (0, 1, LPY)], [(-1, 0, -BXE), (0, -1, -LPY)], [(-1, 0, -BXE), (0, 1, -LPY)],
                     [(-1, 0, -LPX1), (0, -1, LPY), (0, 1, LPY)]):
            body.append(piece(cuts, ZL, ZC))
    for s_ in (-1, 1):
        body.append(piece([(-1, 0, BXE), (1, 0, BXE), (0, -s_, -BY)], ZF, ZC))     # side walls of the bay
    body.append(piece(M([(-1, 0, -BXE)]), ZF, ZL))                 # latch-end wall below the latch pocket
    for cuts in ([(-1, 0, -BXE), (0, -1, -LPY)], [(-1, 0, -BXE), (0, 1, -LPY)], [(-1, 0, -LPX1), (0, -1, LPY), (0, 1, LPY)]):
        body.append(piece(M(cuts), ZL, ZC))                        # latch-end wall around the latch pocket
    for cuts in ([(1, 0, CX0)], [(-1, 0, -CX0), (0, -1, -CW)], [(-1, 0, -CX0), (0, 1, -CW)]):
        body.append(piece(cuts, ZC, H0))                           # top layer around the channel
    return [p for p in body if p is not None]


def cover_parts():
    cy, ct, cb = CW - 0.0002, H0 - 0.0002, ZC + 0.0003           # 0.3 mm clear of the channel floor: the floor is the tops of
    return [box_pts([CX0, -cy, cb], [SX0, cy, ct]), box_pts([SX1, -cy, cb], [-CX0, cy, ct]),   # separate hulls, whose seams a flush
            box_pts([SX0, -SY, cb], [SX1, SY, ZS]), box_pts([SX0, SY, cb], [SX1, cy, ct]), box_pts([SX0, -cy, cb], [SX1, -SY, ct])]  # cover snags on


def latch_points(side):
    lx0 = LATCH_FACE
    zb = ZL + 0.0003                              # 0.3 mm above the battery's top: flush, it caught on the battery's end
    pts = ([[lx0, y, zb] for y in (-0.0055, 0.0055)] + [[lx0, y, ZL + 0.0005] for y in (-0.0055, 0.0055)] +     # a 10 mm chamfer
           [[lx0 + 0.010, y, ZC - 0.0001] for y in (-0.0055, 0.0055)] + [[LX1, y, z] for y in (-0.0055, 0.0055) for z in (zb, ZC - 0.0001)])
    return [[side * p[0], p[1], p[2]] for p in pts]


def det_world(spec, x, y):
    d = spec["detector"]; c, s = math.cos(math.radians(d["yaw_deg"])), math.sin(math.radians(d["yaw_deg"]))
    return d["xy"][0] + c * x - s * y, d["xy"][1] + s * x + c * y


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
    add_detector(A, spec); add_batteries(A, spec); add_bin(A, spec)
    return info


def add_detector(A, spec):
    d = spec["detector"]; pos = (d["xy"][0], d["xy"][1], d["z"])
    b = Asset(A, "Detector", pos, d["yaw_deg"], fixed=True)        # in its service cradle, fixed to the desk
    b.link("base_link", 0.20)
    BP = b.pmat("abs", 0.4, 0.36); ABS = b.look("abs", (0.93, 0.93, 0.90), 0.0, 0.6)
    for pts in detector_body(d["latch_side"]):
        b.collider("base_link", pts, BP); b.hull_visual("base_link", pts, ABS)
    CR = b.look("cradle", (0.25, 0.27, 0.30), 0.2, 0.5)
    for s_ in (-1, 1):                                             # the cradle's two clamp blocks (fixed with the body)
        pts = box_pts([-0.020, s_ * 0.064, 0.0], [0.020, s_ * 0.074, 0.022])
        b.collider("base_link", pts, BP); b.hull_visual("base_link", pts, CR)
    c = Asset(A, "Cover", pos, d["yaw_deg"])
    c.link("base_link", 0.015)
    CP = c.pmat("cover", 0.05, 0.045, combine="min"); CL = c.look("cover", (0.88, 0.88, 0.84), 0.0, 0.35)
    for pts in cover_parts():
        c.collider("base_link", pts, CP); c.hull_visual("base_link", pts, CL)
    l = Asset(A, "Latch", pos, d["yaw_deg"])
    l.link("base_link", 0.004)
    LP = l.pmat("steel", 0.05, 0.045, combine="min")
    pts = latch_points(d["latch_side"])
    l.collider("base_link", pts, LP); l.hull_visual("base_link", pts, l.look("steel", (0.62, 0.62, 0.64), 1.0, 0.3))


def add_batteries(A, spec):
    d = spec["detector"]; B = spec["battery"]
    for name, nm, pos, yaw, rgb in (("BatteryOld", "battery_old", (d["xy"][0], d["xy"][1], d["z"] + ZF + 0.0001), d["yaw_deg"], (0.15, 0.15, 0.16)),
                                    ("BatteryNew", "battery_new", (spec["battery_new"]["xy"][0], spec["battery_new"]["xy"][1], DESK_Z + 0.001),
                                     spec["battery_new"]["yaw_deg"], (0.85, 0.55, 0.10))):
        a = Asset(A, name, pos, yaw)
        a.link("base_link", B["mass"])
        P = a.pmat("case", B["mu"], B["mu"] * 0.9)
        pts = box_pts([-B["L"] / 2, -B["W"] / 2, 0.0], [B["L"] / 2, B["W"] / 2, B["H"]])
        a.collider("base_link", pts, P); a.hull_visual("base_link", pts, a.look("case", rgb, 0.1, 0.5))
        T = a.look("terminal", (0.80, 0.80, 0.82), 1.0, 0.25)          # the snap terminals at the +x end, on top
        for y in (-0.0065, 0.0065):
            a.hull_visual("base_link", box_pts([B["L"] / 2 - 0.010, y - 0.004, B["H"]], [B["L"] / 2 - 0.002, y + 0.004, B["H"] + 0.0012]), T)


def add_bin(A, spec):
    g = spec["bin"]; h, w, H = g["half"], g["wall"], g["h"]
    a = Asset(A, "Bin", (g["xy"][0], g["xy"][1], DESK_Z + 0.001), 0.0)
    a.link("base_link", g["mass"])
    P = a.pmat("bin", 0.5, 0.45); L = a.look("bin", (0.20, 0.35, 0.60), 0.0, 0.5)
    for pts in (box_pts([-h, -h, 0.0], [h, h, w]), box_pts([-h, -h, 0.0], [-h + w, h, H]), box_pts([h - w, -h, 0.0], [h, h, H]),
                box_pts([-h, -h, 0.0], [h, -h + w, H]), box_pts([-h, h - w, 0.0], [h, h, H])):
        a.collider("base_link", pts, P); a.hull_visual("base_link", pts, L)


def post_build(H, spec):
    """Declared mechanisms: the cover's rail and the spring latch, prismatic joints of one small articulation along the
    detector's x. Its base is a body without colliders, fixed to the world where the fixed detector body is. (With joints
    straight from the world to such light parts the rail gave way to 0.3 N and a prong could sink into the latch.) Rail
    friction = a velocity drive (target 0) whose force is capped at the friction force; the latch spring = a position
    drive whose target lies 5 mm past its extended stop (preload = stiffness x 5 mm)."""
    from pxr import UsdGeom, UsdPhysics, PhysxSchema, Gf, Sdf
    stage = H["stage"]; d = spec["detector"]
    a = math.radians(d["yaw_deg"]) / 2.0; q = Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))
    p0 = Gf.Vec3f(float(d["xy"][0]), float(d["xy"][1]), float(d["z"]))
    side = d["latch_side"]
    MECH = ROOT + "/DetectorJoints"; BASE_LINK = MECH + "/Base"
    UsdPhysics.ArticulationRootAPI.Apply(UsdGeom.Xform.Define(stage, MECH).GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(MECH)); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = H["author"].xform(BASE_LINK, tuple(p0), float(d["yaw_deg"])).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-3, 1e-3, 1e-3))
    jf = UsdPhysics.FixedJoint.Define(stage, MECH + "/base_to_world"); jf.CreateBody1Rel().SetTargets([Sdf.Path(BASE_LINK)])
    jf.CreateLocalPos0Attr(p0); jf.CreateLocalRot0Attr(q)
    jf.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); jf.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))

    def prismatic(name, body, lo, hi):
        j = UsdPhysics.PrismaticJoint.Define(stage, MECH + "/" + name)
        j.CreateBody0Rel().SetTargets([Sdf.Path(BASE_LINK)]); j.CreateBody1Rel().SetTargets([Sdf.Path(body)]); j.CreateAxisAttr("X")
        for at in (j.CreateLocalPos0Attr, j.CreateLocalPos1Attr): at(Gf.Vec3f(0.0, 0.0, 0.0))
        for at in (j.CreateLocalRot0Attr, j.CreateLocalRot1Attr): at(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        j.CreateLowerLimitAttr(float(lo)); j.CreateUpperLimitAttr(float(hi))
        j.CreateCollisionEnabledAttr(True)
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
        return j

    jc = prismatic("cover_rail", PARTS["cover"], 0.0, COVER_TRAVEL)
    dr = UsdPhysics.DriveAPI.Apply(jc.GetPrim(), "linear")
    dr.CreateTypeAttr("force"); dr.CreateTargetVelocityAttr(0.0); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(1.0e4)
    dr.CreateMaxForceAttr(float(d["cover_friction_N"]))
    lo, hi = (0.0, LATCH_TRAVEL) if side > 0 else (-LATCH_TRAVEL, 0.0)
    jl = prismatic("latch_spring", PARTS["latch"], lo, hi)
    ds = UsdPhysics.DriveAPI.Apply(jl.GetPrim(), "linear")
    ds.CreateTypeAttr("force"); ds.CreateStiffnessAttr(float(d["latch_preload_N"]) / 0.005); ds.CreateDampingAttr(20.0)
    ds.CreateTargetPositionAttr(-0.005 * side); ds.CreateMaxForceAttr(1.0e3)
    return {"articulation": MECH, "joints": [str(jc.GetPath()), str(jl.GetPath())]}


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/Detector" in p and "/DetectorJoints" not in p: return "detector"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    return {}


def _aabb(st, L, W, H):
    p = np.asarray(st["pos"], float); w, x, y, z = st["quat_wxyz"]; yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw)); ex, ey = c * L / 2 + s * W / 2, s * L / 2 + c * W / 2
    return [np.round([p[0] - ex, p[1] - ey, p[2]], 5).tolist(), np.round([p[0] + ex, p[1] + ey, p[2] + H], 5).tolist()]


def privileged_observation(env):
    sp = env.spec; d, B, G = sp["detector"], sp["battery"], sp["bin"]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    objs = {}
    for k in ("battery_old", "battery_new"):
        st = env.part_state(k)
        objs[k] = {"pos": rnd(st["pos"]), "quat_wxyz": rnd(st["quat_wxyz"]), "aabb": _aabb(st, B["L"], B["W"], B["H"]),
                   "note": "origin = the centre of its underside; its local +x points to its terminal end"}
    bn = env.part_state("bin"); bp = bn["pos"]
    objs["bin"] = {"pos": rnd(bp), "quat_wxyz": rnd(bn["quat_wxyz"])}
    return {"objects": objs,
            "fixtures": {"desk_top_z": DESK_Z,
                         "detector": {"center_xy": rnd(d["xy"]), "base_z": round(d["z"], 4), "yaw_deg": round(d["yaw_deg"], 2),
                                      "frame_note": ("detector frame: origin = centre of its footprint on the desk, +x along the cover's opening "
                                                     "direction (world direction = yaw_deg), z up. It lies face-down in a service cradle fixed to "
                                                     "the desk (it cannot move)."),
                                      "body": "disc, radius 65 mm, height 40 mm (top face = battery side, at base_z + 0.040)",
                                      "cover": ("battery door flush with the top face: x -36..+36 mm, y -25.3..+25.3 mm, 2.5 mm thick (0.3 mm clear of the channel floor), slides in a "
                                                "channel toward +x (0 = closed, fully open at 66 mm); its -x end butts against the channel wall; "
                                                "smooth, stiff in its rails"),
                                      "cover_slot": "slot in the cover: x -32.5..-30.9 mm (1.6 mm wide), y -10..+10 mm, 2.3 mm deep, closed at the bottom",
                                      "battery_bay": ("x -29..+29 mm, y -14.25..+14.25 mm, floor 23.5 mm below the top face (z 16.5 mm; the battery "
                                                      "top sits 3 mm below the channel floor). A spring latch at ONE end of the bay (which end differs "
                                                      "between scenes and is not reported) overhangs that end of the battery by a few mm and holds it "
                                                      "down; it can be pushed back along the bay axis toward its end wall and springs back; a thin lever "
                                                      "notch in the floor lies below it"),
                                      "contacts_end": "+x (the battery's terminal end must face the detector's +x end, whichever end the latch is at)"},
                         "battery": "9 V battery 48.5 x 26.5 x 17.5 mm, 45 g; its local +x axis points to its terminal end; old (black) in the bay, new (orange) on the desk",
                         "bin_xy_extent": [[round(bp[0] - G["half"], 3), round(bp[0] + G["half"], 3)], [round(bp[1] - G["half"], 3), round(bp[1] + G["half"], 3)]],
                         "bin_rim_z": round(bp[2] + G["h"], 4),
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "+y",
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):                               # fixed: they do not follow the seed (their poses are reported)
    return {
        "overview": MAIN_CAM,
        "desk": ((-3.45, -0.10, 1.30), (-3.45, 0.25, 0.80), 28.0),
        "detector_top": ((-3.43, 0.09, 1.05), (-3.45, 0.27, DESK_Z + 0.03), 22.0),   # the middle of the detector's range
    }
