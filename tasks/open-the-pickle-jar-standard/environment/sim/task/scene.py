"""Scene module of the RoboDIY Exam task open-the-pickle-jar (OmniGibson: a BEHAVIOR-1K house): open the jar of pickles
and leave the lid on the counter.

Coordinates: metres, Z up, the house's frame (Pomaria_1_int; only its kitchen is loaded). The arm stands on its pedestal
in the aisle west of the L-shaped kitchen peninsula (counter top z 0.920), facing +x. On the counter, next to the gas
cooktop: a counter-mounted jar holder (the task's own, fixed: a rubber-lined square nest that stops the rounded-square jar
from spinning but does not hold it down) with a glass jar of pickles in it (the task's own, a free body) closed by a
twist-off lid (108 mm, a 30 mm skirt with 24 knurl ribs; a free body). Declared mechanism: the lid's thread and seal = a
hidden closure ring ("carrier") inside the lid on a revolute joint about the jar's axis (0-125 deg, counter-clockwise
opens) whose rotation is resisted by a friction torque (a velocity drive capped at that torque); the lid drives the
carrier through internal ribs and two pins, and two lugs under the neck's lugs hold it on until it has turned past the
unlock angle. Hidden: the friction torque (4.6-5.4 N m), the unlock angle (92-100 deg), the jar's mass, and whether the lid
is greasy (brine film, mu 0.3) or clean (mu 1.0). Dynamic parts: the jar, the carrier and the lid.
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "open-the-pickle-jar"
TITLE = "Open the pickle jar"
GOAL = "Open the jar of pickles and leave the lid on the counter."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K kitchen (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · thread = declared friction joint"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). How tight the lid is and how slippery are not reported."
COUNTER_Z = 0.920
BASE = [-3.05, -2.05, 0.86]
JAR_XY = (-2.47, -2.05)
STATION_XY = (-3.12, -1.36)
P0 = dict(
    body_half=0.056, body_rc=0.020, body_h=0.150, shoulder_top=0.168, neck_r=0.046, mouth_z=0.190,
    neck_lug=dict(r_in=0.044, r_out=0.0515, z0=0.1810, z1=0.1855, mu=0.05, arcs_deg=[[0, 100], [180, 280]]),
    carrier=dict(r=0.040, z0=0.190, t=0.004, pin_r=[0.016, 0.032], pin_w=0.008, pin_h=0.0075, pin_deg=[90, 270], mass=0.03,
                 ring=[0.0360, 0.0445], ring_top=0.012, boss_r=0.0100),
    lid=dict(r_out=0.054, r_in=0.0525, skirt_z0=0.175, h=0.030, plate_t=0.003, mass=0.09, mu=1.0,
             lug=dict(r_in=0.0470, r_out=0.053, dz0=0.0010, dz1=0.0055, arcs_deg=[[8, 48], [188, 228]]),
             rib=dict(r=[0.0145, 0.034], w=0.004, gap=0.0005, dz0=0.0205),
             socket=dict(r_in=0.0102, r_out=0.0130),
             knurl=dict(n=24, height=0.0015, width=0.0025, z0=0.001, z1=0.027)),
    joint=dict(lower_deg=0.0, upper_deg=125.0, friction_Nm=4.0),
    jar_mass=1.20, jar_mu=0.6,
    holder=dict(outer=0.170, pocket_half=0.05675, depth=0.055, floor_t=0.006, mu=0.9),
)
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((-2.05, -2.75, 1.55), (-2.55, -2.05, 1.00), 26.0)
PIP_OFF = (0.18, -0.18, 0.14)
PIP_FOCAL = 38.0
PARTS = {"jar": ROOT + "/Jar/base_link", "carrier": ROOT + "/Jar/carrier", "lid": ROOT + "/Lid/base_link"}
SEALABLE = {"jar": False, "carrier": False, "lid": True}
DECLARED_JOINTS = [ROOT + "/JarJoints"]
IK_SMOOTH = True


def make_spec(seed, variant=None):
    """The scene of a seed. Hidden: the thread's friction torque (4.6-5.4 N m), the unlock angle (the neck lugs' arcs end at
    100-108 deg: the lid lifts off after 92-100 deg), the jar's mass (1.2-1.4 kg) and the lid's surface (greasy, mu 0.3, on
    seven seeds in ten; else clean, mu 1.0). Varies: the jar's place on the counter (+-30 mm)."""
    import copy
    rng = np.random.default_rng(400 + 9 * int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    P = copy.deepcopy(P0)
    lug = round(U(100.0, 108.0), 1)
    P["neck_lug"]["arcs_deg"] = [[0.0, lug], [180.0, 180.0 + lug]]
    P["joint"]["friction_Nm"] = round(U(4.6, 5.4), 2)
    P["jar_mass"] = round(U(1.20, 1.40), 3)
    P["lid"]["mu"] = 0.3 if rng.random() < 0.7 else 1.0
    P["unlock_deg"] = round(lug - P["lid"]["lug"]["arcs_deg"][0][0], 1)
    jx, jy = JAR_XY[0] + U(-0.03, 0.03), JAR_XY[1] + U(-0.03, 0.03)
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "counter_z": COUNTER_Z,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [1.0, 0.0, 0.0, 0.0],     # facing +x
        "p": P, "jar_xy": [jx, jy], "jar_z": COUNTER_Z + 0.0062,
        "station": {"center_xy": list(STATION_XY), "top_z": BASE[2] + 0.22, "opening": [0.25, 0.15], "depth": 0.34},
        "clear_top_z": COUNTER_Z + 0.24,
        "hidden": ["p.joint", "p.neck_lug", "p.unlock_deg", "p.jar_mass", "p.lid.mu"],
    }


def workspace(spec):
    return {"x": [-2.85, -1.85], "y": [-2.90, -1.20], "z": [0.93, 1.55]}


def OG_SCENE(spec):
    return {"scene_model": "Pomaria_1_int", "load_room_instances": ["kitchen_0"]}


def OG_OBJECTS(spec):
    return []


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
    add_holder(A, spec); add_jar(A, spec); add_lid(A, spec)
    return info


def add_jar(A, spec):
    P = spec["p"]
    a = Asset(A, "Jar", (spec["jar_xy"][0], spec["jar_xy"][1], spec["jar_z"]), 0.0)
    a.link("base_link", P["jar_mass"])
    GLASS = a.look("glass", (0.80, 0.86, 0.82), 0.0, 0.05); CONTENT = a.look("pickles", (0.30, 0.45, 0.20), 0.0, 0.15)
    BRINE = a.look("brine", (0.62, 0.66, 0.40), 0.0, 0.08); LABEL = a.look("label", (0.93, 0.90, 0.80), 0.0, 0.6)
    BAND = a.look("label_band", (0.15, 0.42, 0.12), 0.0, 0.6); LINER = a.look("liner", (0.93, 0.92, 0.88), 0.0, 0.5)
    GP = a.pmat("glass", P["jar_mu"], P["jar_mu"]); TP = a.pmat("thread", P["neck_lug"]["mu"], P["neck_lug"]["mu"], combine="min")
    s, rc, h = P["body_half"], P["body_rc"], P["body_h"]
    nr, mz = P["neck_r"], P["mouth_z"]
    lv = [(0.0, s - 0.004, rc - 0.004), (0.003, s - 0.001, rc - 0.001), (0.006, s, rc), (h, s, rc), (h + 0.006, s - 0.002, rc + 0.006),
          (h + 0.012, s - 0.006, rc + 0.016), (P["shoulder_top"] - 0.002, nr + 0.002, nr + 0.002), (P["shoulder_top"], nr, nr), (mz, nr, nr)]
    a.sweep_visual("base_link", lv[:3], GLASS, cap_bottom=True)
    a.sweep_visual("base_link", lv[3:], GLASS, cap_top=True)
    a.sweep_visual("base_link", [(0.006, s + 0.0002, rc + 0.0002), (h - 0.012, s + 0.0002, rc + 0.0002)], CONTENT)
    a.sweep_visual("base_link", [(h - 0.012, s + 0.0002, rc + 0.0002), (h + 0.0005, s + 0.0002, rc + 0.0002)], BRINE)
    a.sweep_visual("base_link", [(0.045, s + 0.0006, rc + 0.0006), (0.118, s + 0.0006, rc + 0.0006)], LABEL)
    for z0 in (0.045, 0.110):
        a.sweep_visual("base_link", [(z0, s + 0.0009, rc + 0.0009), (z0 + 0.008, s + 0.0009, rc + 0.0009)], BAND)
    p2, _ = rsq(s, rc, 6)
    a.collider("base_link", np.vstack([np.c_[p2, np.zeros(len(p2))], np.c_[p2, np.full(len(p2), h)]]), GP)
    c2, _ = circ(nr, 32)
    a.collider("base_link", np.vstack([np.c_[p2, np.full(len(p2), h)], np.c_[c2, np.full(len(c2), P["shoulder_top"])]]), GP)
    a.collider("base_link", np.vstack([np.c_[c2, np.full(len(c2), P["shoulder_top"] - 0.004)], np.c_[c2, np.full(len(c2), mz)]]), TP)
    NL = P["neck_lug"]
    for a0, a1 in NL["arcs_deg"]:
        for k in range(4):
            t0 = math.radians(a0 + (a1 - a0) * k / 4); t1 = math.radians(a0 + (a1 - a0) * (k + 1) / 4)
            sp = sector_pts(NL["r_in"], NL["r_out"], t0, t1, NL["z0"], NL["z1"], n=3)
            a.collider("base_link", sp, TP); a.hull_visual("base_link", sp, GLASS)
    C = P["carrier"]                                                  # the hidden closure ring (its own link)
    a.link("carrier", C["mass"], pos=(0, 0, C["z0"]))
    CP = a.pmat("carrier", 0.05, 0.05, combine="min")
    c2, _ = circ(C["r"], 32)
    a.collider("carrier", np.vstack([np.c_[c2, np.zeros(len(c2))], np.c_[c2, np.full(len(c2), C["t"])]]), CP)
    a.sweep_visual("carrier", [(0.0, C["r"]), (C["t"], C["r"])], LINER, outline=lambda lv_: circ(lv_[1], 48), cap_top=True)
    for k in range(16):                                               # support ring: the lid's plate rests on it
        t0 = 2 * math.pi * k / 16; t1 = 2 * math.pi * (k + 1) / 16
        a.collider("carrier", sector_pts(C["ring"][0], C["ring"][1], t0, t1, C["t"] - 0.0005, C["ring_top"], n=2), CP)
    c2b, _ = circ(C["boss_r"], 24)                                    # centering boss
    boss = np.vstack([np.c_[c2b, np.full(len(c2b), C["t"] - 0.0005)], np.c_[c2b, np.full(len(c2b), C["t"] + C["pin_h"])]])
    a.collider("carrier", boss, CP); a.hull_visual("carrier", boss, LINER)
    for deg in C["pin_deg"]:
        pin = rot_z_pts(box_pts([C["pin_r"][0], -C["pin_w"] / 2, C["t"]], [C["pin_r"][1], C["pin_w"] / 2, C["t"] + C["pin_h"]]), math.radians(deg))
        a.collider("carrier", pin, CP); a.hull_visual("carrier", pin, LINER)


def add_lid(A, spec):
    P = spec["p"]; L, C = P["lid"], P["carrier"]
    a = Asset(A, "Lid", (spec["jar_xy"][0], spec["jar_xy"][1], spec["jar_z"] + L["skirt_z0"]), 0.0)
    a.link("base_link", L["mass"])
    GOLD = a.look("gold", (0.80, 0.62, 0.25), 0.9, 0.32); GOLD_IN = a.look("gold_in", (0.72, 0.70, 0.66), 0.8, 0.4)
    LP = a.pmat("lid", L["mu"], L["mu"])
    H_ = L["h"]; ro, ri = L["r_out"], L["r_in"]
    a.sweep_visual("base_link", [(0.0, ro - 0.0005), (0.0015, ro), (H_ - 0.003, ro)], GOLD, outline=lambda lv_: circ(lv_[1], 96))
    a.sweep_visual("base_link", [(H_ - 0.003, ro), (H_ - 0.001, ro - 0.0012), (H_, ro - 0.003)], GOLD, outline=lambda lv_: circ(lv_[1], 96))
    a.sweep_visual("base_link", [(H_, ro - 0.003), (H_, 0.040)], GOLD, outline=lambda lv_: circ(lv_[1], 96))
    a.sweep_visual("base_link", [(H_ + 0.0012, 0.040), (H_ + 0.0012, 0.0005)], GOLD, outline=lambda lv_: circ(lv_[1], 96))
    a.sweep_visual("base_link", [(H_, 0.040), (H_ + 0.0012, 0.040)], GOLD, outline=lambda lv_: circ(lv_[1], 96))
    a.sweep_visual("base_link", [(0.0, ri), (0.0, ro - 0.0005)], GOLD_IN, outline=lambda lv_: circ(lv_[1], 96))
    a.sweep_visual("base_link", [(H_ - L["plate_t"], ri), (0.0, ri)], GOLD_IN, outline=lambda lv_: circ(lv_[1], 96))
    a.sweep_visual("base_link", [(H_ - L["plate_t"], 0.0005), (H_ - L["plate_t"], ri)], GOLD_IN, outline=lambda lv_: circ(lv_[1], 96))
    c2, _ = circ(ro, 40)
    a.collider("base_link", np.vstack([np.c_[c2, np.full(len(c2), H_ - L["plate_t"])], np.c_[c2, np.full(len(c2), H_)]]), LP)
    for k in range(32):
        t0 = 2 * math.pi * k / 32; t1 = 2 * math.pi * (k + 1) / 32
        a.collider("base_link", sector_pts(ri, ro, t0, t1, 0.0, H_ - L["plate_t"] + 0.0005, n=1), LP)
    LG = L["lug"]
    for a0, a1 in LG["arcs_deg"]:
        for k in range(2):
            t0 = math.radians(a0 + (a1 - a0) * k / 2); t1 = math.radians(a0 + (a1 - a0) * (k + 1) / 2)
            sp = sector_pts(LG["r_in"], LG["r_out"], t0, t1, LG["dz0"], LG["dz1"], n=3)
            a.collider("base_link", sp, LP); a.hull_visual("base_link", sp, GOLD_IN)
    SK = L["socket"]
    for k in range(12):
        t0 = 2 * math.pi * k / 12; t1 = 2 * math.pi * (k + 1) / 12
        sp = sector_pts(SK["r_in"], SK["r_out"], t0, t1, L["rib"]["dz0"], H_ - L["plate_t"] + 0.0005, n=2)
        a.collider("base_link", sp, LP); a.hull_visual("base_link", sp, GOLD_IN)
    RB = L["rib"]; off = C["pin_w"] / 2 + RB["gap"] + RB["w"] / 2
    for deg in C["pin_deg"]:
        for sg in (-1, 1):
            rib = rot_z_pts(box_pts([RB["r"][0], sg * off - RB["w"] / 2, RB["dz0"]], [RB["r"][1], sg * off + RB["w"] / 2, H_ - L["plate_t"] + 0.0005]), math.radians(deg))
            a.collider("base_link", rib, LP); a.hull_visual("base_link", rib, GOLD_IN)
    KN = L["knurl"]
    for k in range(int(KN["n"])):                                     # 24 knurl ribs on the skirt
        rib = rot_z_pts(box_pts([ro - 0.0005, -KN["width"] / 2, KN["z0"]], [ro + KN["height"], KN["width"] / 2, KN["z1"]]), 2 * math.pi * k / KN["n"])
        a.collider("base_link", rib, LP); a.hull_visual("base_link", rib, GOLD)


def add_holder(A, spec):
    HD = spec["p"]["holder"]
    a = Asset(A, "Holder", (spec["jar_xy"][0], spec["jar_xy"][1], COUNTER_Z), 0.0, fixed=True)
    a.link("base_link", 2.0)
    RUB = a.look("holder_rubber", (0.10, 0.11, 0.12), 0.0, 0.85); RIM = a.look("holder_rim", (0.55, 0.57, 0.60), 0.8, 0.35)
    HP = a.pmat("holder", HD["mu"], HD["mu"])
    o, ph, dep, ft = HD["outer"] / 2, HD["pocket_half"], HD["depth"], HD["floor_t"]
    for pp in [box_pts([-o, -o, 0], [o, o, ft]), box_pts([-o, -o, ft], [-ph, o, dep]), box_pts([ph, -o, ft], [o, o, dep]),
               box_pts([-ph, -o, ft], [ph, -ph, dep]), box_pts([-ph, ph, ft], [ph, o, dep])]:
        a.collider("base_link", pp, HP); a.hull_visual("base_link", pp, RUB)
    for pp in [box_pts([-o - 0.001, -o - 0.001, dep - 0.004], [o + 0.001, -o + 0.006, dep + 0.0005]),
               box_pts([-o - 0.001, o - 0.006, dep - 0.004], [o + 0.001, o + 0.001, dep + 0.0005]),
               box_pts([-o - 0.001, -o, dep - 0.004], [-o + 0.006, o, dep + 0.0005]),
               box_pts([o - 0.006, -o, dep - 0.004], [o + 0.001, o, dep + 0.0005])]:
        a.hull_visual("base_link", pp, RIM)


def post_build(H, spec):
    """Declared mechanism: the lid's thread and seal = the revolute joint jar -> carrier about the jar's axis (0-125 deg,
    counter-clockwise opens), its rotation resisted by a friction torque: a velocity drive (target 0) whose torque is capped
    at the friction torque."""
    from pxr import UsdGeom, UsdPhysics, PhysxSchema, Gf, Sdf
    stage = H["stage"]; P = spec["p"]; C, J = P["carrier"], P["joint"]
    UsdGeom.Scope.Define(stage, ROOT + "/JarJoints")
    j = UsdPhysics.RevoluteJoint.Define(stage, ROOT + "/JarJoints/thread")
    j.CreateAxisAttr("Z")
    j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["jar"])]); j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["carrier"])])
    j.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, float(C["z0"]))); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLowerLimitAttr(float(J["lower_deg"])); j.CreateUpperLimitAttr(float(J["upper_deg"]))
    j.CreateCollisionEnabledAttr(False)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    d.CreateTypeAttr("force"); d.CreateTargetVelocityAttr(0.0); d.CreateStiffnessAttr(0.0)
    d.CreateDampingAttr(1.0e4); d.CreateMaxForceAttr(float(J["friction_Nm"]))
    return {"thread_joint": str(j.GetPath())}


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/Holder" in p: return "holder"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    return {}


def privileged_observation(env):
    sp = env.spec; P = sp["p"]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    jar = env.part_state("jar"); lid = env.part_state("lid")
    jo = [sp["jar_xy"][0], sp["jar_xy"][1], sp["jar_z"]]
    o = P["holder"]["outer"] / 2
    return {"objects": {"jar": {"pos": rnd(jar["pos"]), "quat_wxyz": rnd(jar["quat_wxyz"]), "note": "origin = the centre of the jar's base"},
                        "lid": {"pos": rnd(lid["pos"]), "quat_wxyz": rnd(lid["quat_wxyz"]),
                                "note": "origin = the lid's axis at the bottom edge of its skirt"}},
            "fixtures": {"counter_top_z": COUNTER_Z,
                         "counter_region_xy": {"x": [-2.66, -1.80], "y": [-2.93, -0.95]},
                         "cooktop_xy": {"x": [-2.67, -2.08], "y": [-1.87, -0.94], "note": "gas cooktop on the counter; do not put things on it"},
                         "jar_holder": {"aabb": [rnd([jo[0] - o, jo[1] - o, COUNTER_Z]), rnd([jo[0] + o, jo[1] + o, COUNTER_Z + P["holder"]["depth"]])],
                                        "note": "counter-mounted holder, fixed; a square pocket 113.5 mm wide, its rim 55 mm above the counter (it stops the jar from spinning, it does not hold it down)"},
                         "jar": {"body": "glass, rounded-square 112 x 112 mm, its mouth and neck 190 mm above its base", "origin": "centre of the jar's base"},
                         "lid": {"diameter_m": 0.108, "skirt_height_m": 0.030,
                                 "skirt": "24 vertical knurl ribs, 2.5 mm wide, standing 1.5 mm proud of the skirt (r 54 mm -> 55.5 mm), from 1 to 27 mm above its bottom edge",
                                 "origin": "the lid's axis at the bottom edge of the skirt",
                                 "note": "twist-off: counter-clockwise (seen from above) opens it"},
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
    jx, jy = JAR_XY                       # fixed cameras: aimed at the jar's nominal place, they do not follow the seed
    return {
        "overview": MAIN_CAM,
        "counter": ((-2.95, -2.05, 1.45), (-2.45, -2.10, 0.95), 28.0),
        "jar": ((jx + 0.30, jy - 0.30, 1.25), (jx, jy, COUNTER_Z + 0.17), 40.0),
    }
