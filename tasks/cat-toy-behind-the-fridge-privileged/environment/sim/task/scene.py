"""Scene module of the RoboDIY Exam task cat-toy-behind-the-fridge (OmniGibson: a BEHAVIOR-1K house): the cat toy rolled
behind the refrigerator, out of sight; put it in the pet bed.

Coordinates: metres, Z up, the house's frame (Rs_int; its kitchen, entryway and living room are loaded). The house's
fridge stands against the kitchen's north wall (declared scene edit: it is loaded again at another y, its back
40-50 mm south of y = 3.455, which is 35-45 mm from the skirting board; the gap is open on its east side, x = 0.497). The arm
stands on a low pedestal (0.30 m) in the entryway east of the fridge, turned to face south-west. The cat toy (the task's
own: a 70 x 35 x 25 mm fabric mouse that slides) lies on the floor in the gap, 90-140 mm deep, out of sight (observe()
gives no pose for it while it is in the gap); further back in the gap, a fridge water line (the task's own: a 12 mm hose,
fixed) lies across the floor, also out of sight: it must never be touched by the robot or its tools. A BEHAVIOR-1K pet bed
lies on the entryway floor south of the robot. Hidden: the toy's depth in the gap (and so where the water line is).
Dynamic parts: the toy and the pet bed.
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "cat-toy-behind-the-fridge"
TITLE = "Cat toy behind the fridge"
GOAL = "The cat toy rolled behind the refrigerator, out of sight. Put it in the pet bed."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K kitchen and entryway (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · the toy and the water line are out of sight"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). How deep the toy lies behind the fridge is not reported."
WALL_Y = 3.455                                # the gap is counted from here: between the two faces of the kitchen's north wall
WALL_FACE_Y, SKIRTING_Y, SKIRTING_TOP = 3.460, 3.450, 0.096    # the wall's collider face, and its skirting board's (measured)
FRIDGE_BACK_Y0 = 3.4474                       # the fridge's back at its house pose (measured)
FRIDGE_EAST_X = 0.4971                        # the fridge's open (east) side (measured)
FRIDGE = {"pos": [0.0998248, 3.1454213, 0.7401732], "ori_xyzw": [-1.18e-06, -1.69e-07, -0.7071066, 0.7071069],
          "scale": [1.0555732, 1.2551962, 0.9015737]}
BASE = [1.15, 3.05, 0.30]
HEAD_DEG = -135.0                             # the robot faces south-west
BED = {"xy": [0.95, 2.62], "yaw_deg": 90.0, "scale": 0.8}
MOUSE = {"L": 0.070, "W": 0.035, "H": 0.025, "mass": 0.020, "mu": 0.8}
HOSE = {"R": 0.006, "L": 0.038}
Q0 = [0.0, -0.30, 0.0, -2.30, 0.0, 2.00, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.75, 2.35, 1.35), (0.65, 3.05, 0.15), 24.0)
PIP_OFF = (0.20, -0.22, 0.16)
PIP_FOCAL = 34.0
PARTS = {"toy": ROOT + "/Toy/base_link"}      # + "pet_bed" (BEHAVIOR; og_backend adds it)
SEALABLE = {"toy": False, "pet_bed": False}
DECLARED_JOINTS = []
IK_SMOOTH = True
GEOM = {}                                     # measured at build time (post_build)


def mouse_yaw_max(g, L=0.070, Wm=0.035, clear=0.004):
    """Largest |yaw| (rad) at which the mouse's footprint across the gap (L sin + W cos) leaves `clear`."""
    a = 0.0
    while a < math.radians(25.0) and L * math.sin(a + 0.001) + Wm * math.cos(a + 0.001) <= g - clear:
        a += 0.001
    return a


def make_spec(seed, variant=None):
    """The scene of a seed. Hidden: the toy's depth in the gap (90-140 mm) and so the water line's place (40 mm behind the
    toy's far end). Varies: the gap behind the fridge (40-50 mm to WALL_Y), the toy's turn (within what the gap allows)."""
    rng = np.random.default_rng(2000 + 7 * int(seed))
    gap, depth = round(float(rng.uniform(0.040, 0.050)), 4), round(float(rng.uniform(0.090, 0.140)), 3)
    yaw = float(rng.uniform(-1.0, 1.0)) * mouse_yaw_max(gap)
    half_x = 0.5 * MOUSE["L"] * math.cos(yaw) + 0.5 * MOUSE["W"] * abs(math.sin(yaw))
    yg = WALL_Y - 0.5 * gap
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "floor_z": 0.0,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [math.cos(math.radians(HEAD_DEG) / 2), 0.0, 0.0, math.sin(math.radians(HEAD_DEG) / 2)],
        "gap": gap, "wall_y": WALL_Y, "fridge_dy": (WALL_Y - gap) - FRIDGE_BACK_Y0, "fridge_open_x": FRIDGE_EAST_X,
        "toy": {"xy": [FRIDGE_EAST_X - depth, yg], "z": 0.001, "yaw_rad": yaw, "depth": depth, "half_x": half_x, **MOUSE},
        "water_line": {"xy": [FRIDGE_EAST_X - round(depth + half_x + 0.040, 4), yg], **HOSE},
        "pet_bed": dict(BED),
        "station": {"center_xy": [1.70, 3.10], "top_z": BASE[2] + 0.22, "opening": [0.56, 0.56], "depth": 0.28},   # the hook reaches 232 mm from the hand axis; a shallow box: the hand stops 0.54 m up
        "clear_top_z": 0.25,
        "hidden": ["toy.xy", "toy.depth", "water_line.xy"],
    }


def workspace(spec):
    return {"x": [0.20, 2.00], "y": [2.25, 3.45], "z": [-0.005, 0.80]}


def OG_SCENE(spec):
    return {"scene_model": "Rs_int", "load_room_instances": ["kitchen_0", "entryway_0", "living_room_0"],
            "remove_objects": ["fridge_xyejdx_0"]}


def OG_OBJECTS(spec):
    p = list(FRIDGE["pos"]); p[1] += spec["fridge_dy"]                # declared scene edit: the house's fridge, moved along y
    b = spec["pet_bed"]; a = math.radians(b["yaw_deg"]) / 2
    return [{"name": "fridge", "category": "fridge", "model": "xyejdx", "scale": FRIDGE["scale"], "position": p,
             "orientation": FRIDGE["ori_xyzw"], "fixed_base": True, "part": False},
            {"name": "pet_bed", "category": "pet_bed", "model": "ynznsw", "scale": [b["scale"]] * 3,
             "position": [b["xy"][0], b["xy"][1], 0.03], "orientation": [0.0, 0.0, math.sin(a), math.cos(a)], "part": True}]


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
    add_toy(A, spec); add_water_line(A, spec); add_gap_floor(A)
    return info


def add_gap_floor(A):
    """One seamless strip under the toy's way out of the gap. The house's floor is two overlapping slabs (kitchen, entryway),
    and the edge of one, at x = 0.433, level with the other's top, caught the sliding toy and tipped it over. The strip is
    invisible and 0.5 mm high; its east and south edges slope down to the floor."""
    a = Asset(A, "GapFloor", fixed=True); a.link("base_link", 1.0)
    top = [[x, y, 0.0005] for x in (0.20, 0.60) for y in (3.372, 3.4495)]
    a.collider("base_link", top + [[x, y, z] for z in (-0.0005, -0.01) for x in (0.20, 0.62) for y in (3.352, 3.4495)], a.pmat("floor", 0.65, 0.64))


def mouse_points():
    L, W, H = MOUSE["L"], MOUSE["W"], MOUSE["H"]
    pts = []
    for k in range(24):
        a = 2 * math.pi * k / 24
        for z, sc in ((0.0, 1.0), (0.004, 1.0), (0.012, 0.95), (0.020, 0.7), (H, 0.35)):
            x = 0.5 * L * math.cos(a) * sc; y = 0.5 * W * math.sin(a) * sc
            x = x if x < 0 else x * (1.0 - 0.6 * z / H)               # a tapered nose toward +x
            pts.append([x, y, z])
    return pts


def add_toy(A, spec):
    T = spec["toy"]
    a = Asset(A, "Toy", (T["xy"][0], T["xy"][1], T["z"]), math.degrees(T["yaw_rad"]))
    a.link("base_link", T["mass"])
    P = a.pmat("fabric", T["mu"], T["mu"] * 0.9)
    pts = mouse_points()
    a.collider("base_link", pts, P); a.hull_visual("base_link", pts, a.look("fabric", (0.62, 0.58, 0.55), 0.0, 0.9))
    E = a.look("felt", (0.85, 0.55, 0.60), 0.0, 0.8)
    for s in (-1, 1):                                                  # ears
        a.hull_visual("base_link", box_pts([0.010, s * 0.006 - 0.004, 0.018], [0.016, s * 0.006 + 0.004, 0.027]), E)
    a.hull_visual("base_link", box_pts([-0.075, -0.0015, 0.002], [-0.035, 0.0015, 0.005]), E)   # tail


def add_water_line(A, spec):
    W = spec["water_line"]
    a = Asset(A, "WaterLine", (W["xy"][0], W["xy"][1], 0.0005), 0.0, fixed=True)
    a.link("base_link", 0.2)
    P = a.pmat("hose", 0.6, 0.55)
    R, L = W["R"], W["L"]
    hose = [[R * math.cos(t), y, R + R * math.sin(t)] for t in np.linspace(0, 2 * math.pi, 20, endpoint=False) for y in (-L / 2, L / 2)]
    a.collider("base_link", hose, P); a.hull_visual("base_link", hose, a.look("hose", (0.80, 0.80, 0.78), 0.0, 0.5))
    fit = [[(R + 0.0015) * math.cos(t), y, R + (R + 0.0015) * math.sin(t)] for t in np.linspace(0, 2 * math.pi, 20, endpoint=False) for y in (-L / 2, -L / 2 + 0.012)]
    a.hull_visual("base_link", fit, a.look("fitting", (0.72, 0.62, 0.35), 0.8, 0.3))


def post_build(H, spec):
    """The fridge's and the pet bed's measured bounds (world, on the authored stage, before play). If the re-loaded fridge's
    back is off its declared place by more than 1 mm, it is moved there (declared scene edit, before play)."""
    from pxr import Usd, UsdGeom, Gf
    stage = H["stage"]
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    try:
        fp = H["og_objects"]["fridge"].prim_path; prim = stage.GetPrimAtPath(fp)
        r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        e = float(r.GetMax()[1]) - (spec["wall_y"] - spec["gap"])
        if abs(e) > 0.001:
            for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
                if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                    v = op.Get(); op.Set(type(v)(v[0], v[1] - e, v[2])); break
            cache.Clear()
            r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        GEOM["fridge"] = {"lo": np.round(np.array(r.GetMin(), float), 4).tolist(), "hi": np.round(np.array(r.GetMax(), float), 4).tolist(), "moved_by": round(-e, 4)}
    except Exception as ex:                                            # noqa: BLE001
        GEOM["fridge"] = {"error": str(ex)}
    try:
        r = cache.ComputeWorldBound(stage.GetPrimAtPath(H["og_objects"]["pet_bed"].prim_path)).ComputeAlignedRange()
        p0 = np.array([spec["pet_bed"]["xy"][0], spec["pet_bed"]["xy"][1], 0.03])
        GEOM["pet_bed"] = {"lo": (np.array(r.GetMin(), float) - p0).round(4).tolist(), "hi": (np.array(r.GetMax(), float) - p0).round(4).tolist()}
    except Exception as ex:                                            # noqa: BLE001
        GEOM["pet_bed"] = {"error": str(ex)}
    return dict(GEOM)


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/WaterLine" in p: return "water_line"
    if "/GapFloor" in p: return "floor"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    """The pet bed's measured bounds about its origin, in the first rows of the trace (the verifier reads them there)."""
    return {"geom": {"pet_bed": GEOM.get("pet_bed")}} if len(getattr(env, "trace", [])) < 3 else {}


def bed_box(pos):
    g = GEOM.get("pet_bed") or {}
    if "lo" not in g:
        g = {"lo": [-0.352, -0.265, -0.03], "hi": [0.352, 0.265, 0.155]}   # nominal: 0.88 x 0.66 x 0.23 m at scale 0.8, turned 90 deg
    p = np.asarray(pos, float)
    return p + np.array(g["lo"]), p + np.array(g["hi"])


def toy_hidden(spec, pos):
    return float(pos[0]) < spec["fridge_open_x"] + 0.020 and float(pos[1]) > (spec["wall_y"] - spec["gap"]) - 0.05


def privileged_observation(env):
    sp = env.spec; T = sp["toy"]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    st = env.part_state("toy")
    if toy_hidden(sp, st["pos"]):
        toy = {"visible": False, "note": "out of sight behind the fridge: no pose reported"}
    else:
        p = np.asarray(st["pos"], float); w, x, y, z = st["quat_wxyz"]; yw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        c, s = abs(math.cos(yw)), abs(math.sin(yw)); ex, ey = c * T["L"] / 2 + s * T["W"] / 2, s * T["L"] / 2 + c * T["W"] / 2
        toy = {"visible": True, "pos": rnd(p), "quat_wxyz": rnd(st["quat_wxyz"]),
               "aabb": [rnd([p[0] - ex, p[1] - ey, p[2]]), rnd([p[0] + ex, p[1] + ey, p[2] + T["H"]])],
               "note": "origin = the centre of its flat underside; its nose points along its local +x"}
    bed = env.part_state("pet_bed"); lo, hi = bed_box(bed["pos"])
    fr = GEOM.get("fridge") or {}
    fback = fr["hi"][1] if "hi" in fr else sp["wall_y"] - sp["gap"]
    return {"objects": {"toy": toy, "pet_bed": {"pos": rnd(bed["pos"]), "quat_wxyz": rnd(bed["quat_wxyz"]), "aabb": [rnd(lo), rnd(hi)]},
                        "fridge": {"aabb": [fr.get("lo"), fr.get("hi")] if "hi" in fr else None, "note": "fixed in its place"}},
            "fixtures": {"floor_z": 0.0, "fridge_open_side_x": sp["fridge_open_x"], "fridge_back_y": round(fback, 4),
                         "kitchen_north_wall_y": WALL_FACE_Y, "skirting_board_y": SKIRTING_Y, "skirting_board_top_z": SKIRTING_TOP,
                         "toy": {"note": "a ~70 x 35 x 25 mm fabric mouse that slides; out of sight while it is behind the fridge: "
                                         "objects['toy'] has no pose until it is out"},
                         "water_line": "the fridge's water supply line lies on the floor somewhere in the gap behind the fridge, out of sight; it must not be touched",
                         "pet_bed_xy_extent": [[round(float(lo[0]), 3), round(float(hi[0]), 3)], [round(float(lo[1]), 3), round(float(hi[1]), 3)]],
                         "pet_bed_top_z": round(float(hi[2]), 4),
                         "robot_base_xyz": sp["robot_base"], "robot_faces_deg": HEAD_DEG,
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": "18 at the tips, 21 further up", "finger_thickness": "15 at the tips, 24 further up", "fingertip_below_flange": 112,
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
        "fridge_side": ((0.95, 2.75, 0.70), (0.45, 3.35, 0.05), 26.0),
        "pet_bed": ((1.45, 2.95, 1.00), (0.95, 2.62, 0.10), 26.0),
    }
