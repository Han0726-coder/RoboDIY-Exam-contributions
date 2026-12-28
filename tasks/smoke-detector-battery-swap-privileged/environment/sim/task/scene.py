"""Face-down smoke detector in the Wainscott home office.

The original sliding cover and spring latch sit below a circular mounting plate.
The captive screw, bayonet, moving interlock and self-test switch are declared
joints. The plate travels between its seat and the mat under contact and gravity.
"""
import math
from collections import deque

import numpy as np

from robodiy_sim import author as S

TASK_ID = "smoke-detector-battery-swap"
TITLE = "Smoke detector battery swap"
GOAL = "Remove the retained mounting plate, swap the detector battery, run its self-test and secure the plate again."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K home office (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · rail, springs, captive thread and bayonet = declared joints"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 6 prints). Which end of the bay holds the latch is not reported."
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
PLATE_R, PLATE_T, SEAT = .0575, .0038, .046
PAINT_K = 14500.0
POCKET_ROOF, SKIRT = .0015, .002
HOLES = ((-.029, 0.), (.029, 0.))
BUTTON = (.029, -.012)
TEST = (-.009, -.041)
STEM_RADIUS = .0045
STEM_MOMENT_NM = .016
CLIP_PEEL_N = 5.0


def stem_offset(spec):
    a=math.radians(120*spec["service"]["stem_clock"])
    return STEM_RADIUS*math.cos(a), STEM_RADIUS*math.sin(a)

SCREW = (-.071, -.018)
MAT = (-3.30, .365)
MECH = ROOT + "/ServiceJoints"
PARTS.update({n: ROOT + "/" + p + "/base_link" for n, p in
              (("plate", "Plate"), ("button", "Button"), ("test", "Test"), ("screw", "Screw"))})
SEALABLE.update(plate=True, button=False, test=False, screw=False)
DECLARED_JOINTS.append(MECH)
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
        "service": {"pattern_deg": U(49, 128), "bayonet_deg": U(16,24) * rng.choice([-1.,1.]),
                    "button_N": U(5,9), "test_N": U(3,7), "depth": U(.014,.018),
                    "thread": int(rng.choice([-1,1])), "drag": U(.06,.16), "paint_N": U(30.,45.), "stem_clock": int(rng.integers(3))},
        "hidden": ["detector.latch_side", "detector.latch_preload_N", "service.bayonet_deg",
                   "service.button_N", "service.test_N", "service.depth", "service.thread", "service.drag", "service.paint_N", "service.stem_clock"],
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
    add_detector(A, spec); add_batteries(A, spec); add_bin(A, spec); add_service(A, spec)
    return info


def add_detector(A, spec):
    d = spec["detector"]; pos = (d["xy"][0], d["xy"][1], d["z"])
    b = Asset(A, "Detector", pos, d["yaw_deg"], fixed=True)        # in its service cradle, fixed to the desk
    b.link("base_link", 0.20)
    BP = b.pmat("abs", 0.4, 0.36); ABS = b.look("abs", (0.93, 0.93, 0.90), 0.0, 0.6)
    for pts in detector_body(d["latch_side"]):
        for slab in cut_test_bore(pts):
            b.collider("base_link", slab, BP); b.hull_visual("base_link", slab, ABS)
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
    l.collider("base_link", pts, LP); l.hull_visual("base_link", pts, l.look("MouldedTooth", (0.44, 0.42, 0.38), 0.0, 0.52))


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
    service_joints(H, spec, BASE_LINK)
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
    objs.update(service_observation(env))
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
                                  "(once per design, 60 s charged to the episode clock, at most 6 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):                               # fixed: they do not follow the seed (their poses are reported)
    return {
        "overview": MAIN_CAM,
        "service_top": ((-3.45,.268,1.17),(-3.45,.27,DESK_Z),42.),
        "desk": ((-3.45, -0.10, 1.30), (-3.45, 0.25, 0.80), 28.0),
        "detector_top": ((-3.43, 0.09, 1.05), (-3.45, 0.27, DESK_Z + 0.03), 22.0),   # the middle of the detector's range
    }


def split_hole(poly, xy, radius):
    """Partition a convex outline around a square bore without filling its mouth."""
    x, y = xy
    remaining = poly
    pieces = []
    for a,b,c in ((1,0,x+radius),(-1,0,-x+radius),(0,1,y+radius),(0,-1,-y+radius)):
        outside = _clip(remaining, -a, -b, -c)
        if len(outside) >= 3:
            pieces.append(outside)
        remaining = _clip(remaining, a,b,c)
        if len(remaining) < 3:
            break
    return pieces


def extrude(poly, low, high):
    return [[x,y,z] for x,y in poly for z in (low,high)]


def cut_test_bore(pts):
    from scipy.spatial import ConvexHull
    p = np.asarray(pts)
    lo, hi = p.min(axis=0), p.max(axis=0)
    h = .0075
    if hi[2] < .018 or any(hi[i] <= TEST[i]-h or lo[i] >= TEST[i]+h for i in range(2)):
        return [pts]
    xy = np.unique(p[:,:2],axis=0)
    poly = xy[ConvexHull(xy).vertices].tolist()
    return [extrude(v,lo[2],hi[2]) for v in split_hole(poly, TEST, h)]


def turn_xy(xy, deg):
    a = math.radians(deg)
    x,y = xy
    return (math.cos(a)*x-math.sin(a)*y, math.sin(a)*x+math.cos(a)*y)


def plate_yaw(spec):
    return spec["detector"]["yaw_deg"] + spec["service"]["pattern_deg"]


def add_service(A, spec):
    from pxr import UsdPhysics, Gf
    d, sv = spec["detector"], spec["service"]
    cx,cy = d["xy"]
    z = d["z"]
    yaw = plate_yaw(spec)
    body = A.mat("ServiceIvory", (.73,.74,.69), .47)
    gray = A.mat("ServiceGraphite", (.14,.16,.17), .7)
    orange = A.mat("ButtonOchre", (.85,.30,.04), .45)
    steel = A.mat("ScrewSteel", (.53,.54,.56), .28,.75)
    pm = A.pmat("service_abs", .25,.20)
    def solid(path, pts, mat):
        A.make_collider(A.hull(path, pts, mat), pm, .00035)
    def part(k, pos, angle, mass):
        parent = PARTS[k].rsplit("/",1)[0]
        A.xform(parent, pos, angle)
        return S.rigid(A,PARTS[k],(0,0,0),0.,mass)
    part("plate",(cx,cy,z+SEAT),yaw,.105)
    pieces = [_disc_poly(PLATE_R,64)]
    for xy,h in [(pt,.0041) for pt in HOLES] + [(BUTTON,.0044)]:
        pieces = [p for v in pieces for p in split_hole(v, xy, h)]
    for i,p in enumerate(pieces):
        solid(PARTS["plate"]+f"/Face{i}",extrude(p,POCKET_ROOF,PLATE_T),body)
    # Moulded counterbores below the two small mouths. The two projecting
    # collars support the plate on its mat and leave 3.5 mm of hook clearance.
    lower = [_disc_poly(PLATE_R,64)]
    for xy,h in [(pt,.0078) for pt in HOLES]+[(BUTTON,.0044)]:
        lower=[p for v in lower for p in split_hole(v,xy,h)]
    for i,p in enumerate(lower):
        solid(PARTS["plate"]+f"/Lower{i}",extrude(p,0.,POCKET_ROOF),body)
    for j,(x,y) in enumerate(HOLES):
        outline=[(x+dx,y+dy) for dx,dy in ((-.010,-.010),(.010,-.010),(.010,.010),(-.010,.010))]
        segments = [v for side in split_hole(outline,(x,y),.0078) for v in split_hole(side,BUTTON,.0044)]
        for i,p in enumerate(segments):
            solid(PARTS["plate"]+f"/Collar{j}_{i}",extrude(p,-SKIRT,0.),body)
    # The paper spans the middle of even the largest printable cup. Its die-cut
    # openings leave the holes and button exposed to view, touch and depth.
    paper=[[turn_xy((x,y),8.) for x,y in ((-.043,-.0165),(.043,-.0165),(.043,.0165),(-.043,.0165))]]
    for xy,h in [(pt,.0041) for pt in HOLES]+[(BUTTON,.0044)]:
        paper=[p for v in paper for p in split_hole(v,xy,h)]
    label=A.mat("TypeLabel",(.45,.42,.32),.97)
    for i,p in enumerate(paper):
        solid(PARTS["plate"]+f"/Label{i}",extrude(p,PLATE_T,PLATE_T+.0003),label)
    for i,w in enumerate((.018,.023,.015)):
        A.box(PARTS["plate"]+f"/Ink{i}",(0,-.006+i*.004,PLATE_T+.00032),(w,.00065,.00005),gray)
    xy = turn_xy(BUTTON,yaw)
    part("button",(cx+xy[0],cy+xy[1],z+SEAT+PLATE_T),yaw,.016)
    solid(PARTS["button"]+"/Cap",box_pts([-.0038,-.0038,-.002],[.0038,.0038,0]),orange)
    # The shallow rim has a break across the full cover rail.
    root = ROOT+"/Seat"
    A.xform(root,(cx,cy,z),d["yaw_deg"])
    for i,deg in enumerate((60,90,120,240,270,300)):
        a=math.radians(deg)
        for name,r0,r1,z0,z1 in (("Land",.052,.063,H0,SEAT-.0001),
                                 ("Rim",.0595,.063,SEAT-.0001,SEAT+PLATE_T)):
            solid(root+f"/{name}{i}",sector_pts(r0,r1,a-.17,a+.17,z0,z1),gray)
    # Matching white witness marks. The fixed half is visible after lifting the plate.
    paint=A.mat("BayonetIndex",(.91,.79,.26),.65)
    marker=box_pts([-.0013,.0468,H0+.00002],[.0013,.0514,H0+.00013])
    A.hull(root+"/EntryMark",marker,paint)
    mark=box_pts([-.0013,.049,PLATE_T+.00002],[.0013,.055,PLATE_T+.00014])
    A.hull(PARTS["plate"]+"/Index",rot_z_pts(mark,math.radians(-sv["pattern_deg"]-sv["bayonet_deg"])),paint)
    sx,sy=det_world(spec,*SCREW)
    S.ring_colliders(A,root+"/Well",SCREW,.0093,.013,.026,SEAT+PLATE_T,pm,n=20,visual_mat=gray)
    solid(root+"/ScrewFloor",extrude([(x+SCREW[0],y+SCREW[1]) for x,y in _disc_poly(.013)],.020,.026),gray)
    part("screw",(sx,sy,z+.027),d["yaw_deg"],.09)
    UsdPhysics.MassAPI(A.stage.GetPrimAtPath(PARTS["screw"])).CreateDiagonalInertiaAttr(Gf.Vec3f(.00002,.00002,.00002))
    head=[turn_xy((.010/math.sqrt(3),0),30+60*i) for i in range(6)]
    solid(PARTS["screw"]+"/Head",extrude(head,0,.007),steel)
    A.box(PARTS["screw"]+"/Index",(.002,0,.00703),(.003,.00085,.00006),gray)
    tx,ty=det_world(spec,*TEST)
    part("test",(tx,ty,z+H0-sv["depth"]),d["yaw_deg"],.012)
    solid(PARTS["test"]+"/Cap",box_pts([-.0066,-.0066,-.0011],[.0066,.0066,0]),orange)
    # The raised island is directly over the eccentric stem. The broad ABS
    # keytop transmits an off-axis finger load as bending at the stem root.
    dx,dy=stem_offset(spec)
    island=[(x+dx,y+dy) for x,y in _disc_poly(.00155,20)]
    solid(PARTS["test"]+"/RaisedIsland",extrude(island,0,.0016),steel)
    stem=[(x+dx,y+dy) for x,y in _disc_poly(.00085,16)]
    A.hull(PARTS["test"]+"/Stem",extrude(stem,-.003,-.0011),gray)
    lamp=A.mat("TestLamp",(.02,.08,.03),.25,emissive=(0,0,0))
    A.prism(root+"/Lamp",(TEST[0]+.009,TEST[1],H0+.0001),.003,.0004,lamp)
    rubber=A.mat("ParkingRubber",(.10,.28,.25),.92)
    solid(ROOT+"/ParkingMat",box_pts([MAT[0]-.070,MAT[1]-.070,DESK_Z],[MAT[0]+.070,MAT[1]+.070,DESK_Z+.002]),rubber)


def service_joints(H,spec,base):
    from pxr import UsdPhysics as U, Gf
    stage=H["stage"]
    d,sv=spec["detector"],spec["service"]
    def joint(cls,name,parent,child,pos,angle=0.):
        j=cls.Define(stage,MECH+"/"+name)
        if parent:
            j.CreateBody0Rel().SetTargets([parent])
        j.CreateBody1Rel().SetTargets([PARTS[child]])
        j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,pos)))
        a=math.radians(angle)/2
        j.CreateLocalRot0Attr(Gf.Quatf(math.cos(a),0.,0.,math.sin(a)))
        j.CreateAxisAttr("Z")
        j.CreateCollisionEnabledAttr(False)
        return j
    def slide(name,parent,child,pos,stroke,k):
        j=joint(U.PrismaticJoint,name,parent,child,pos)
        j.CreateLowerLimitAttr(-stroke); j.CreateUpperLimitAttr(0.)
        dr=U.DriveAPI.Apply(j.GetPrim(),"linear")
        dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(k); dr.CreateDampingAttr(15.); dr.CreateTargetPositionAttr(0.)
        return j
    dx,dy=stem_offset(spec)
    plunger=slide("test",base,"test",(TEST[0]+dx,TEST[1]+dy,H0-sv["depth"]),.0033,sv["test_N"]/.001)
    plunger.CreateLocalPos1Attr(Gf.Vec3f(dx,dy,0.))
    slide("button",PARTS["plate"],"button",(*BUTTON,PLATE_T),.0045,sv["button_N"]/.002)
    j=joint(U.RevoluteJoint,"thread",base,"screw",(*SCREW,.027))
    lo,hi=(-32.,750.) if sv["thread"]>0 else (-750.,32.)
    j.CreateLowerLimitAttr(lo); j.CreateUpperLimitAttr(hi)
    def brake(j,cap):
        dr=U.DriveAPI.Apply(j.GetPrim(),"angular"); dr.CreateTypeAttr("force")
        dr.CreateStiffnessAttr(0.); dr.CreateDampingAttr(1e4); dr.CreateTargetVelocityAttr(0.); dr.CreateMaxForceAttr(cap)
        return dr
    brake(j,sv["drag"]).CreateTargetPositionAttr(0.)
    j=joint(U.RevoluteJoint,"bayonet",None,"plate",(*d["xy"],d["z"]+SEAT),plate_yaw(spec))
    j.CreateLowerLimitAttr(0.); j.CreateUpperLimitAttr(0.)
    brake(j,1000.)

    # Equivalent axial and rocking springs of the paint ring, as in the caster
    # dust-cap retainer. The bayonet carries the plate until its release angle.
    ring=U.Joint.Define(stage,MECH+"/paint")
    ring.CreateBody1Rel().SetTargets([PARTS["plate"]])
    ring.CreateLocalPos0Attr(Gf.Vec3f(float(d["xy"][0]),float(d["xy"][1]),float(d["z"]+SEAT)))
    ring.CreateLocalRot0Attr(Gf.Quatf(1.,0.,0.,0.))
    ring.CreateLocalPos1Attr(Gf.Vec3f(0.,0.,0.))
    ring.CreateLocalRot1Attr(Gf.Quatf(1.,0.,0.,0.))
    for axis in ("transX","transY"):
        lim=U.LimitAPI.Apply(ring.GetPrim(),axis)
        lim.CreateLowAttr(-.00085); lim.CreateHighAttr(.00085)
    for axis in ("transZ","rotX","rotY"):
        drive=U.DriveAPI.Apply(ring.GetPrim(),axis)
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(PAINT_K if axis=="transZ" else .003)
        drive.CreateDampingAttr(12. if axis=="transZ" else .00035)
        drive.CreateTargetPositionAttr(0.)
    ring.CreateCollisionEnabledAttr(True)
    ring.CreateJointEnabledAttr(False)


def yaw_q(q):
    w,x,y,z=q
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))


def wrap(a):
    return (a+180.)%360.-180.


def switch_power(env):
    """Battery polarity, seating, spring return and door continuity at the time of test."""
    sp=env.spec; d=sp["detector"]; ang=d["yaw_deg"]
    b=env.part_state("battery_new")
    x,y=turn_xy(np.asarray(b["pos"][:2])-d["xy"],-ang)
    def travel(k):
        return turn_xy(np.asarray(env.part_state(k)["pos"][:2])-d["xy"],-ang)[0]
    q=b["quat_wxyz"]
    return (abs(b["pos"][2]-d["z"]-ZF)<=.001 and abs(y)<=.0015 and abs(x)+BL/2<=BXE+.0005
            and x*d["latch_side"]+BL/2>=LATCH_FACE+.0005 and 1-2*(q[1]**2+q[2]**2)>math.cos(math.radians(5))
            and abs(wrap(yaw_q(q)-ang))<=20 and abs(travel("latch"))<=.0005 and abs(travel("cover"))<=.002)


def in_drive_holes(env, pos, yaw):
    # Sample the cross-section of each drive opening, 1 mm into the plate.
    # Using scene queries lets any printed shape engage, regardless of its name or TCP.
    for hole in HOLES:
        found=False
        for dx,dy in ((0,0),(-.0018,-.0018),(.0018,-.0018),(-.0018,.0018),(.0018,.0018)):
            x,y=turn_xy((hole[0]+dx,hole[1]+dy),yaw)
            hit=env.sq.raycast_closest((x+pos[0],y+pos[1],pos[2]-.001),(0.,0.,1.),PLATE_T)
            if hit and hit.get("hit") and env.name_of(str(hit["collision"]))=="tool:"+env.tool:
                found=True
                break
        if not found:
            return False
    return True


def on_contact_wants(a,b):
    return bool({"screw","test","plate"}.intersection((a,b))) and any(n.startswith(("tool:","robot:")) for n in (a,b))


def finger_impulses(env,part="test"):
    """Normal impulse on each finger, retaining actor identity across its hulls.

    The platform labels both jaws of a mounted finger pair with one tool name.
    Inspect the raw report only when a jaw touches the monitored part.
    """
    from pxr import PhysicsSchemaTools
    step=env.world.current_time_step_index
    samples=env.__dict__.setdefault("_jaw_samples",{})
    if samples.get(part)==step:
        return
    samples[part]=step
    sums=env.__dict__.setdefault("_jaw_impulses",{}).setdefault(part,{})
    headers,points=env.sim_if.get_contact_report()
    for h in headers:
        if not h.num_contact_data:
            continue
        paths=[str(PhysicsSchemaTools.intToSdfPath(i)) for i in (h.collider0,h.collider1)]
        for j in (0,1):
            if env.name_of(paths[j])!=part:
                continue
            other=paths[1-j]
            finger=next((f for f in ("panda_leftfinger","panda_rightfinger") if "/"+f+"/" in other),None)
            if finger is None:
                continue
            vector=sums.setdefault(finger,np.zeros(3))
            for i in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data):
                vector+=np.array(tuple(points[i].impulse))*(1 if j==0 else -1)


def on_contact(env,a,b,points,friction=()):
    if not on_contact_wants(a,b):
        return
    if "test" in (a,b):
        # All accessible cap faces are loaded from above. Sum the two signed
        # bending components about the stem before taking their magnitude.
        if not hasattr(env,"_stem_xy"):
            dx,dy=stem_offset(env.spec)
            env._stem_xy=det_world(env.spec,TEST[0]+dx,TEST[1]+dy)
        sx,sy=env._stem_xy
        impulse=env.__dict__.setdefault("_stem_impulse",np.zeros(2))
        for point,force in points:
            normal=abs(force[2])
            impulse[0]+=(point[1]-sy)*normal
            impulse[1]-=(point[0]-sx)*normal
    if "test" in (a,b) or "plate" in (a,b):
        if env.jaw_opening() is not None:
            finger_impulses(env,"test" if "test" in (a,b) else "plate")
        return
    x,y=det_world(env.spec,*SCREW)
    # Impulse on collider zero. Absolute torque is taken only after summing all points.
    env._thread_impulse=getattr(env,"_thread_impulse",0.)+sum(
        (p[0]-x)*i[1]-(p[1]-y)*i[0] for p,i in (*points,*friction))


def plate_press(env,plate,dt):
    """Sum compressive net pushes on the face; add opposite jaw squeeze loads.
    The signed pair vectors are the same vectors used for the recorded N.
    An under-lip upward pull loads the paint in tension.
    """
    w,x,y,z=plate["quat_wxyz"]
    normal=np.array([2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)])
    forces=[]
    jaws=getattr(env,"_jaw_impulses",{}).get("plate",{})
    for k,v in env.contact_tick.items():
        a,b=k.split("|")
        if "plate" not in (a,b):
            continue
        other=b if a=="plate" else a
        if not other.startswith(("tool:","robot:")) or (jaws and other=="tool:"+env.tool):
            continue
        forces.append(np.asarray(v["net"])*(1 if a=="plate" else -1)/8.)
    jaw_forces=[v/dt for v in jaws.values()]
    jaws.clear()
    # Two opposing jaw pushes count individually, even at zero resultant.
    if len(jaw_forces)==2 and np.dot(*jaw_forces)<0:
        squeeze=sum(np.linalg.norm(f) for f in jaw_forces)
    else:
        squeeze=0.; forces.extend(jaw_forces)
    # Downward and lateral pushes count at their net magnitude. Only the
    # outward normal component of an under-lip pull is tensile.
    return float(squeeze+sum(np.linalg.norm(f-normal*max(0.,normal@f)) for f in forces))


def clip_load(env):
    # Pair vectors are on the alphabetically first body. A cell pushing on
    # the tooth underside loads its root upward; the insertion ramp loads
    # the slider sideways or downward.
    load=0.
    for cell in ("battery_old","battery_new"):
        contact=env.contact_tick.get(cell+"|latch")
        if contact:
            force=-np.asarray(contact["net"])/8.
            if force[2]>np.linalg.norm(force[:2]):
                load+=np.linalg.norm(force)
    return float(load)


def extra_state(env):
    from pxr import UsdPhysics as U, Gf
    d,sv=env.spec["detector"],env.spec["service"]
    t=float(env.world.current_time)
    plate=env.part_state("plate"); p=plate["pos"]; yaw=yaw_q(plate["quat_wxyz"])
    angle=wrap(yaw-plate_yaw(env.spec))
    head=yaw_q(env.part_state("screw")["quat_wxyz"])
    st=getattr(env,"_service",None)
    if st is None:
        st=env._service=dict(mode="home",free=False,parked=False,was_off=False,last_head=d["yaw_deg"],raw=0.,
                             paint_spent=False,stuck=False,cracked=False,held_peak=0.,press=deque(maxlen=3),
                             torque=deque(maxlen=3),load=deque(maxlen=3),tested=False,broken=False,stripped=False,
                             test_start=None,seat_start=None,tight=False,last_t=None,
                             bend=deque(maxlen=3),peel=deque(maxlen=3),clip_broken=False)
    if t==st["last_t"]:
        return st["row"]
    dt=1/30 if st["last_t"] is None else max(1/240,t-st["last_t"])
    st["last_t"]=t
    st["raw"]+=wrap(head-st["last_head"]); st["last_head"]=head
    screw=sv["thread"]*st["raw"]
    # At the seat the captured washer loads elastically. Its torque rises over a
    # measurable angle, so the operator can stop within the specified band.
    compress=screw < -.05
    if not st["stripped"] and compress!=st.get("compress",False):
        dr=U.DriveAPI(env.stage.GetPrimAtPath(MECH+"/thread"),"angular")
        dr.GetStiffnessAttr().Set(.035 if compress else 0.)
        dr.GetDampingAttr().Set(.002 if compress else 1e4)
        dr.GetMaxForceAttr().Set(4. if compress else sv["drag"])
        st["compress"]=compress
    torque=abs(getattr(env,"_thread_impulse",0.)/dt); env._thread_impulse=0.
    st["torque"].append(torque)
    btn=1000*(p[2]+PLATE_T-env.part_state("button")["pos"][2])
    pressed=btn>=2 and any("button" in k.split("|") and "tool:"+env.tool in k.split("|") for k in env.contact_tick)
    engaged=pressed and in_drive_holes(env,p,yaw)
    j=U.RevoluteJoint(env.stage.GetPrimAtPath(MECH+"/bayonet"))
    on_seat=math.dist(p[:2],d["xy"])<=.0025 and abs(p[2]-d["z"]-SEAT)<=.0016 and 1-2*sum(v*v for v in plate["quat_wxyz"][1:3])>math.cos(math.radians(4))
    lo,hi=sorted((0.,sv["bayonet_deg"]))
    def set_interlock(free):
        # A mechanical pawl also supplies a position stop: a capped velocity
        # brake alone creeps when the key is held against it.
        here=max(lo,min(hi,angle))
        j.GetLowerLimitAttr().Set(lo if free else here)
        j.GetUpperLimitAttr().Set(hi if free else here)
        U.DriveAPI(j.GetPrim(),"angular").GetMaxForceAttr().Set(.016 if free else 1000.)
        st["free"]=free
    ring=U.Joint(env.stage.GetPrimAtPath(MECH+"/paint"))
    mode=st["mode"]
    if mode in ("home","return"):
        free=bool(screw>=360. and engaged)
        if free!=st["free"]:
            set_interlock(free)
        if mode=="home" and free and abs(angle)>=15. and abs(angle-sv["bayonet_deg"])<=1.2:
            if not st["paint_spent"]:
                a=math.radians(yaw)/2
                ring.CreateLocalRot0Attr(Gf.Quatf(math.cos(a),0.,0.,math.sin(a)))
                ring.CreateJointEnabledAttr(True)
                st["stuck"]=True
            j.CreateJointEnabledAttr(False); st["mode"]="lift"
        if mode=="return" and abs(angle)<=1.2 and btn<.5:
            st["mode"]="home"; env.event("plate_locked")
    else:
        if not on_seat and (math.dist(p[:2],d["xy"])>.012 or p[2]>d["z"]+SEAT+.008):
            st["was_off"]=True; st["mode"]="off"
        if math.dist(p[:2],MAT)<=.012 and abs(p[2]-SKIRT-DESK_Z-.002)<=.002 and env.attached!="plate":
            st["parked"]=True
        if st["mode"]=="off" and on_seat and abs(wrap(angle-sv["bayonet_deg"]))<=3.5:
            set_interlock(False)
            j.CreateJointEnabledAttr(True); st["mode"]="return"
    press=plate_press(env,plate,dt)
    st["press"].append(press)
    held_tilt=0.
    pull=0.
    if st["stuck"]:
        q=plate["quat_wxyz"]
        held_tilt=math.degrees(math.acos(max(-1.,min(1.,1-2*(q[1]**2+q[2]**2)))))
        st["held_peak"]=max(st["held_peak"],held_tilt)
        pull=max(0.,(p[2]-d["z"]-SEAT)*PAINT_K)
    if not st["cracked"] and (held_tilt>3. or (len(st["press"])==3 and sorted(st["press"])[1]>60.)):
        st["cracked"]=True
        env.event("plate_cracked",held_tilt_deg=held_tilt,press_N=press)
    if st["stuck"] and (pull>=sv["paint_N"] or st["cracked"]):
        ring.CreateJointEnabledAttr(False)
        st["stuck"]=False; st["paint_spent"]=True
        env.event("paint_released",pull_N=pull,tilt_deg=held_tilt,cracked=st["cracked"])
    load=sum(env._contact_row(v).get("N",0.) for k,v in env.contact_tick.items()
             if "test" in k.split("|") and any(n.startswith(("tool:","robot:")) for n in k.split("|")))
    jaws=getattr(env,"_jaw_impulses",{}).get("test",{})
    if jaws:
        # Replace the shared tool pair by the sum of its two individual net pushes.
        pair=next((env._contact_row(v)["N"] for k,v in env.contact_tick.items()
                   if set(k.split("|"))=={"tool:"+env.tool,"test"}),0.)
        load+=sum(float(np.linalg.norm(v))/dt for v in jaws.values())-pair
        jaws.clear()
    peel=clip_load(env)
    st["peel"].append(peel)
    if not st["clip_broken"] and len(st["peel"])==3 and sorted(st["peel"])[1]>CLIP_PEEL_N:
        st["clip_broken"]=True
        # With the root failed, the retainer no longer projects over the cell.
        dr=U.DriveAPI(env.stage.GetPrimAtPath(ROOT+"/DetectorJoints/latch_spring"),"linear")
        dr.GetTargetPositionAttr().Set(d["latch_side"]*LATCH_TRAVEL)
        dr.GetStiffnessAttr().Set(2000.)
        env.event("clip_root_failed",median_N=round(sorted(st["peel"])[1],3))
    impulse=env.__dict__.get("_stem_impulse")
    bend=0. if impulse is None else float(np.linalg.norm(impulse)/dt)
    if impulse is not None:
        impulse.fill(0.)
    st["bend"].append(bend)
    st["load"].append(load)
    if not st["broken"] and len(st["load"])==3 and (np.median(st["load"])>15 or sorted(st["bend"])[1]>STEM_MOMENT_NM):
        from pxr import Gf
        st["broken"]=True
        env.stage.GetPrimAtPath(ROOT+"/Looks/TestLamp/Surface").GetAttribute("inputs:emissiveColor").Set(Gf.Vec3f(1.,.02,.01))
        env.event("test_switch_failed",median_Nm=round(sorted(st["bend"])[1],6),median_N=round(float(np.median(st["load"])),3))
    push=(d["z"]+H0-sv["depth"]-env.part_state("test")["pos"][2])*1000
    valid=push>=1 and load>0 and not st["broken"] and not st["clip_broken"] and switch_power(env)
    st["test_start"]=(t if st["test_start"] is None else st["test_start"]) if valid else None
    held=0 if not valid else t-st["test_start"]
    if held>=3 and not st["tested"]:
        from pxr import Gf
        st["tested"]=True
        env.stage.GetPrimAtPath(ROOT+"/Looks/TestLamp/Surface").GetAttribute("inputs:emissiveColor").Set(Gf.Vec3f(.06,1.,.1))
        env.event("self_test_passed",held_s=held)
    at_seat=screw<=1.2
    if not st["stripped"] and at_seat and len(st["torque"])==3 and np.median(st["torque"])>.80:
        # The head remains captive, but it spins without building seating load.
        st["stripped"]=True
        thread=U.RevoluteJoint(env.stage.GetPrimAtPath(MECH+"/thread"))
        thread.GetLowerLimitAttr().Set(-1e8)
        thread.GetUpperLimitAttr().Set(1e8)
        drive=U.DriveAPI(thread.GetPrim(),"angular")
        drive.GetStiffnessAttr().Set(0.); drive.GetDampingAttr().Set(1.); drive.GetMaxForceAttr().Set(.009)
        env.event("thread_stripped")
    seating=at_seat and .40<=torque<=.80 and st["mode"]=="home" and st["was_off"] and not st["stripped"]
    st["seat_start"]=(t if st["seat_start"] is None else st["seat_start"]) if seating else None
    if seating and t-st["seat_start"]>=.20:
        st["tight"]=True
    if not at_seat or st["stripped"]:
        st["tight"]=False
    st["row"]=dict(plate_cracked=st["cracked"],plate_press_N=press,plate_held_tilt_deg=held_tilt,
                   paint_held=st["stuck"],paint_pull_N=pull,plate_mode=st["mode"],parked=st["parked"],plate_turn=angle,button_in_mm=btn,engaged=bool(engaged),
                   screw_raw_deg=st["raw"],screw_open_deg=screw,seat_Nm=torque,stripped=st["stripped"],tight=st["tight"],
                   clip_broken=st["clip_broken"],clip_peel_N=peel,stem_bend_Nm=bend,
                   test_in_mm=push,test_N=load,test_hold_s=held,tested=st["tested"],broken=st["broken"])
    return st["row"]


def service_observation(env):
    st=getattr(env,"_service",{}).get("row",{})
    def visible_travel(k):
        travel=st.get(k,0.)
        return round(travel,2) if travel>.08 else 0.
    result={k:env.part_state(k) for k in ("plate","screw")}
    result["plate"].update(drive_centres_local=HOLES, button_local=BUTTON,thickness_m=PLATE_T,
        parking_mat_xy=MAT,detent_released=st.get("plate_mode") in ("off","lift"),button_in_mm=visible_travel("button_in_mm"),seat_z=env.spec["detector"]["z"]+SEAT)
    result["screw"].update(head_height_m=.007,turned_deg=round(st.get("screw_raw_deg",0.),2))
    result["test"]={"mouth_xy":det_world(env.spec,*TEST),"mouth_z":env.spec["detector"]["z"]+H0,
                    "travel_mm":visible_travel("test_in_mm"),"green":bool(st.get("tested",False) and not st.get("broken",False))}
    return result
