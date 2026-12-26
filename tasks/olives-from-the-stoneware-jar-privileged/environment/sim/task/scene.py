"""Scene module of the RoboDIY Exam task olives-from-the-stoneware-jar (OmniGibson: a BEHAVIOR-1K house): get three
olives out of the narrow-neck stoneware jar into the bowl, then close the jar again with its lid.

Coordinates: metres, Z up, the house's frame (Ihlen_1_int; its kitchen, living room, dining room and corridor are loaded).
The arm stands on its pedestal in the kitchen aisle north of the peninsula (counter top z 0.900), facing -y. On the
counter: the task's own opaque stoneware jar (88 mm body, 177 mm tall, a narrow neck; a free body) closed by a loose cork
lid (plug, flange, knob; a free body), six BEHAVIOR-1K olives inside the jar (in the dark: observe() gives no pose for
an olive while it is inside), and a BEHAVIOR-1K bowl. Hidden: the neck's inner diameter (38-44 mm) and the olives'
friction (mu 0.08-0.13, bound to them before the simulation plays) and which olive models and sizes are in the jar.
Dynamic parts: the jar, the lid, the bowl and the olives.
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "olives-from-the-stoneware-jar"
TITLE = "Olives from the stoneware jar"
GOAL = "Get three olives out of the narrow-neck stoneware jar into the bowl, then close the jar again with its lid."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K kitchen (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · the olives lie in the dark inside the opaque jar"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The neck's width and the olives' slipperiness are not reported."
COUNTER_Z = 0.900                             # kitchen peninsula top (countertop_tpuwys_5: x -2.72..-1.02, y 3.17..3.87)
BASE = [-1.85, 4.15, 0.86]
JAR_XY, BOWL_XY = (-1.85, 3.60), (-2.13, 3.58)
STATION_XY = (-1.25, 4.25)                    # near enough that the arm lifts the longest printed tool over the jar's height and into the station
# jar geometry (m; jar frame: origin at the centre of its base on the counter, z up)
BODY_RI, WALL, BASE_T = 0.040, 0.004, 0.008
BODY_H, SHOULDER_H, NECK_L, NECK_WALL, LIP_H, LIP_WALL = 0.115, 0.025, 0.025, 0.0035, 0.004, 0.0055
Z_BODY_TOP = BASE_T + BODY_H                  # 0.123
Z_NECK0 = Z_BODY_TOP + SHOULDER_H             # 0.148
Z_NECK1 = Z_NECK0 + NECK_L                    # 0.173
Z_TOP = Z_NECK1 + LIP_H                       # 0.177
STONEWARE_RHO = 2300.0
LID = dict(plug_len=0.012, plug_clear=0.00075, flange_t=0.005, flange_extra=0.002, knob_d=0.018, knob_h=0.040, mass=0.05, mu=0.5)
OLIVE_MODELS = {"ghjddf": (27.2, 21.7), "gtitsg": (27.3, 21.8), "mhnfdr": (24.2, 19.0), "npbtjs": (24.0, 19.1),
                "rstwkd": (26.2, 18.8), "rzktwr": (24.0, 17.1)}
N_OLIVES = 6
OLIVES = [f"olive_{i:02d}" for i in range(N_OLIVES)]
BOWL_MODEL = "hitnkv"
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((-1.20, 4.55, 1.55), (-1.98, 3.62, 0.95), 24.0)
PIP_OFF = (0.16, 0.18, 0.12)
PIP_FOCAL = 40.0
PARTS = {"jar": ROOT + "/Jar/base_link", "lid": ROOT + "/Lid/base_link"}     # + "bowl", "olive_00".. (BEHAVIOR; og_backend adds them)
SEALABLE = {"jar": False, "lid": True, "bowl": False, **{n: False for n in OLIVES}}
DECLARED_JOINTS = []
IK_SMOOTH = True
GEOM = {}                                     # measured at build time (post_build): BEHAVIOR objects' bounds about their origin


def make_spec(seed, variant=None):
    """The scene of a seed. Hidden: the neck's inner diameter (38-44 mm) and the olives' friction (mu 0.08-0.13). Varies:
    which olive models, their scales (0.94-1.02) and masses (4.5-6 g), where they are spawned in the jar (they settle in a
    pile), the jar's and the bowl's places (+-20 mm)."""
    rng = np.random.default_rng(17000 + 3 * int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    D = U(0.038, 0.044); mu = U(0.08, 0.13)
    models = [str(rng.choice(sorted(OLIVE_MODELS))) for _ in range(N_OLIVES)]
    scales = [round(U(0.94, 1.02), 4) for _ in range(N_OLIVES)]
    masses = [round(U(0.0045, 0.0060), 5) for _ in range(N_OLIVES)]
    jx, jy = JAR_XY[0] + U(-0.02, 0.02), JAR_XY[1] + U(-0.02, 0.02)
    bx, by = BOWL_XY[0] + U(-0.02, 0.02), BOWL_XY[1] + U(-0.015, 0.015)
    spawn, tries, rmax = [], 0, BODY_RI - 0.0145
    while len(spawn) < N_OLIVES and tries < 20000:            # non-overlapping, 3 per layer, 29 mm apart; they settle at reset
        tries += 1
        z = BASE_T + 0.0125 + 0.029 * (len(spawn) // 3)
        a, rr = U(0.0, 2 * math.pi), rmax * math.sqrt(U(0.0, 1.0))
        p = (rr * math.cos(a), rr * math.sin(a), z)
        if all((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2 > 0.0285 ** 2 for q, _ in spawn):
            spawn.append((p, U(-math.pi, math.pi)))
    W = {"x": [round(BOWL_XY[0] - 0.35, 2), round(STATION_XY[0] - 0.10, 2)],      # the same for every seed: it is reported to the agent
         "y": [round(BOWL_XY[1] - 0.36, 2), round(STATION_XY[1] + 0.10, 2)],
         "z": [round(COUNTER_Z + 0.012, 3), round(COUNTER_Z + 0.70, 3)]}
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "counter_z": COUNTER_Z,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [math.cos(-math.pi / 4), 0.0, 0.0, math.sin(-math.pi / 4)],   # facing -y
        "jar": {"xy": [jx, jy], "z": COUNTER_Z + 0.0005, "neck_D": D, "body_ri": BODY_RI, "height": Z_TOP},
        "lid": dict(LID, plug_d=D - 2 * LID["plug_clear"]),
        "olives": {"mu": mu, "models": models, "scales": scales, "masses": masses,
                   "spawn": [{"xyz": [round(v, 5) for v in p], "yaw": round(y, 4)} for p, y in spawn]},
        "bowl": {"xy": [bx, by], "z": COUNTER_Z + 0.040},
        "workspace": W,
        "station": {"center_xy": list(STATION_XY), "top_z": BASE[2] + 0.22, "opening": [0.25, 0.15], "depth": 0.34},
        "clear_top_z": COUNTER_Z + Z_TOP + 0.06,
        "hidden": ["jar.neck_D", "lid.plug_d", "olives.mu"],
    }


def workspace(spec):
    return spec["workspace"]


def OG_SCENE(spec):
    return {"scene_model": "Ihlen_1_int", "load_room_instances": ["kitchen_0", "living_room_0", "dining_room_0", "corridor_0"],
            "remove_objects": ["bookcase_njwsoa_0"]}    # it stands where the tool station is (the hand could not enter it)


def OG_OBJECTS(spec):
    jx, jy = spec["jar"]["xy"]; O = spec["olives"]
    out = [{"name": "bowl", "category": "bowl", "model": BOWL_MODEL, "position": [spec["bowl"]["xy"][0], spec["bowl"]["xy"][1], spec["bowl"]["z"]],
            "part": True}]
    for i, n in enumerate(OLIVES):
        sp = O["spawn"][i]; x, y, z = sp["xyz"]; sc = O["scales"][i]
        out.append({"name": n, "category": "olive", "model": O["models"][i], "scale": [sc, sc, sc], "mass": O["masses"][i],
                    "position": [jx + x, jy + y, COUNTER_Z + z], "orientation": [0.0, 0.0, math.sin(sp["yaw"] / 2), math.cos(sp["yaw"] / 2)],
                    "part": True})
    return out


def _sector(r_in0, r_out0, z0, r_in1, r_out1, z1, a0, a1, k=3):
    pts = []
    for a in np.linspace(a0, a1, k):
        c, s = math.cos(a), math.sin(a)
        for r, z in ((r_in0, z0), (r_out0, z0), (r_in1, z1), (r_out1, z1)):
            pts.append([r * c, r * s, z])
    return np.array(pts)


def _ring(n, r_in0, r_out0, z0, r_in1, r_out1, z1, ov=math.radians(0.6)):
    da = 2 * math.pi / n
    return [_sector(r_in0, r_out0, z0, r_in1, r_out1, z1, i * da - ov, (i + 1) * da + ov) for i in range(n)]


def _profile(D):
    """(r, z) polyline of the jar's section, counter-clockwise: outer surface up, lip, inner surface down to the floor."""
    rn = D / 2
    ro_body, ro_neck = BODY_RI + WALL, rn + NECK_WALL
    outer = [(0.0, 0.0), (ro_body - 0.004, 0.0), (ro_body, 0.004), (ro_body, Z_BODY_TOP)]
    for t in np.linspace(0, 1, 9)[1:]:
        u = 0.5 - 0.5 * math.cos(math.pi * t)
        outer.append((ro_body + (ro_neck - ro_body) * u, Z_BODY_TOP + SHOULDER_H * t))
    outer += [(ro_neck, Z_NECK1), (rn + LIP_WALL, Z_NECK1 + 0.0008), (rn + LIP_WALL, Z_TOP - 0.0008), (rn + LIP_WALL - 0.0012, Z_TOP)]
    inner = [(rn + 0.0006, Z_TOP), (rn, Z_TOP - 0.0012), (rn, Z_NECK0)]
    for t in np.linspace(0, 1, 9)[1:]:
        u = 0.5 - 0.5 * math.cos(math.pi * t)
        inner.append((rn + (BODY_RI - rn) * u, Z_NECK0 - SHOULDER_H * t))
    inner += [(BODY_RI, BASE_T + 0.003), (BODY_RI - 0.003, BASE_T), (0.0, BASE_T)]
    return outer + inner


def _revolve(prof, n=96):
    pts, faces = [], []
    m = len(prof)
    for i in range(n):
        a = 2 * math.pi * i / n
        for r, z in prof:
            pts.append([r * math.cos(a), r * math.sin(a), z])
    for i in range(n):
        j = (i + 1) % n
        for k in range(m - 1):
            a, b, c, d = i * m + k, i * m + k + 1, j * m + k + 1, j * m + k
            faces += [[a, d, c], [a, c, b]]
    return pts, faces


def _volume(prof):
    P = np.array(prof + [prof[0]])
    a = P[:-1, 0] * P[1:, 1] - P[1:, 0] * P[:-1, 1]
    A = 0.5 * a.sum()
    cr = ((P[:-1, 0] + P[1:, 0]) * a).sum() / (6 * A)
    return abs(2 * math.pi * cr * A)


def _cyl(r, z0, z1, n=32):
    return np.array([[r * math.cos(a), r * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, n, endpoint=False) for z in (z0, z1)])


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
    add_jar(A, spec); add_lid(A, spec)
    return info


def add_jar(A, spec):
    J = spec["jar"]; D = J["neck_D"]; rn = D / 2
    prof = _profile(D)
    a = Asset(A, "Jar", (J["xy"][0], J["xy"][1], J["z"]), 0.0)
    a.link("base_link", round(STONEWARE_RHO * _volume(prof), 4))
    P = a.pmat("stoneware", 0.5, 0.5, combine="min")              # the olive's own mu decides
    a.collider("base_link", np.array([[r * math.cos(t), r * math.sin(t), z] for t in np.linspace(0, 2 * math.pi, 48, endpoint=False)
                                      for r, z in ((BODY_RI + WALL, 0.0), (BODY_RI + WALL, BASE_T))]), P)
    parts = _ring(32, BODY_RI, BODY_RI + WALL, BASE_T - 0.001, BODY_RI, BODY_RI + WALL, Z_BODY_TOP)
    parts += _ring(32, BODY_RI, BODY_RI + WALL, Z_BODY_TOP - 0.0005, rn, rn + NECK_WALL, Z_NECK0 + 0.0005)
    parts += _ring(24, rn, rn + NECK_WALL, Z_NECK0, rn, rn + NECK_WALL, Z_NECK1)
    parts += _ring(24, rn, rn + LIP_WALL, Z_NECK1 - 0.0005, rn, rn + LIP_WALL, Z_TOP)
    for pts in parts:
        a.collider("base_link", pts, P)
    vp, vf = _revolve(prof)
    a.n += 1
    A.mesh(a.path("base_link") + f"/v{a.n}", vp, vf, a.look("stoneware_glaze", (0.42, 0.24, 0.13), 0.0, 0.32), double=True)


def add_lid(A, spec):
    J, L = spec["jar"], spec["lid"]
    a = Asset(A, "Lid", (J["xy"][0], J["xy"][1], J["z"] + Z_TOP + 0.0006), 0.0)
    a.link("base_link", L["mass"])
    P = a.pmat("cork", L["mu"], L["mu"] * 0.9)
    cork = a.look("cork", (0.66, 0.50, 0.33), 0.0, 0.85); wood = a.look("knob_wood", (0.45, 0.30, 0.18), 0.0, 0.6)
    rp = L["plug_d"] / 2
    plug = np.vstack([_cyl(rp - 0.002, -L["plug_len"], -L["plug_len"] + 0.0005), _cyl(rp, -L["plug_len"] + 0.003, 0.0)])   # 2 mm lead-in
    rf = J["neck_D"] / 2 + LIP_WALL + L["flange_extra"]
    for pts, lk in ((plug, cork), (_cyl(rf, 0.0, L["flange_t"]), cork),
                    (_cyl(L["knob_d"] / 2, L["flange_t"] - 0.001, L["flange_t"] + L["knob_h"], n=24), wood)):
        a.collider("base_link", pts, P); a.hull_visual("base_link", pts, lk)


def post_build(H, spec):
    """1. The olives' declared skin friction (BEHAVIOR-1K olives load without a physics material): one material per olive
    (static = dynamic = the scene's mu, restitution 0, combine min) bound to its collision meshes before the simulation
    plays. 2. Bounds of the BEHAVIOR objects about their origin (the bowl's rim and bottom, each olive's local box)."""
    from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema
    stage = H["stage"]; mu = float(spec["olives"]["mu"])
    for n in OLIVES:
        try:
            root = H["og_objects"][n].prim_path
            mp = root + "/Looks/skin_phys"
            m = UsdShade.Material.Define(stage, mp)
            pa = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
            pa.CreateStaticFrictionAttr(mu); pa.CreateDynamicFrictionAttr(mu); pa.CreateRestitutionAttr(0.0)
            px = PhysxSchema.PhysxMaterialAPI.Apply(m.GetPrim())
            px.CreateFrictionCombineModeAttr().Set("min"); px.CreateRestitutionCombineModeAttr().Set("min")
            for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdShade.MaterialBindingAPI.Apply(prim).Bind(m, UsdShade.Tokens.strongerThanDescendants, "physics")
        except Exception as e:                                       # noqa: BLE001
            GEOM.setdefault("errors", []).append(f"{n}: {e}")
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    try:
        r = cache.ComputeWorldBound(stage.GetPrimAtPath(H["og_objects"]["bowl"].prim_path)).ComputeAlignedRange()
        p0 = np.array([spec["bowl"]["xy"][0], spec["bowl"]["xy"][1], spec["bowl"]["z"]])
        GEOM["bowl"] = {"lo": (np.array(r.GetMin(), float) - p0).round(5).tolist(), "hi": (np.array(r.GetMax(), float) - p0).round(5).tolist()}
    except Exception as e:                                           # noqa: BLE001
        GEOM["bowl"] = {"error": str(e)}
    for n in OLIVES:
        try:
            r = cache.ComputeUntransformedBound(stage.GetPrimAtPath(H["og_objects"][n].prim_path)).ComputeAlignedRange()
            lo, hi = np.array(r.GetMin(), float), np.array(r.GetMax(), float)
            GEOM[n] = {"c": ((lo + hi) / 2).round(5).tolist(), "h": ((hi - lo) / 2).round(5).tolist()}
        except Exception as e:                                       # noqa: BLE001
            GEOM[n] = {"error": str(e)}
    return dict(GEOM)


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    """The bowl's measured bounds about its origin, in the first rows of the trace (the verifier reads them there)."""
    return {"geom": {"bowl": GEOM.get("bowl")}} if len(getattr(env, "trace", [])) < 3 else {}


def _rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def bowl_geom(spec, pos):
    g = GEOM.get("bowl") or {}
    if "lo" not in g:                                               # nominal (bowl hitnkv) if the measurement is missing
        g = {"lo": [-0.075, -0.075, -0.040], "hi": [0.075, 0.075, 0.020]}
    lo, hi = np.array(g["lo"]), np.array(g["hi"]); p = np.asarray(pos, float)
    return {"centre_xy": [round(float(p[0] + (lo[0] + hi[0]) / 2), 4), round(float(p[1] + (lo[1] + hi[1]) / 2), 4)],
            "rim_diameter_m": round(float(min(hi[0] - lo[0], hi[1] - lo[1])), 4),
            "rim_top_z": round(float(p[2] + hi[2]), 4), "bottom_z": round(float(p[2] + lo[2]), 4)}


def olive_hidden(spec, jar_pos, c):
    return math.hypot(c[0] - jar_pos[0], c[1] - jar_pos[1]) < BODY_RI + WALL + 0.002 and c[2] < jar_pos[2] + Z_TOP + 0.003


def privileged_observation(env):
    sp = env.spec; J, L = sp["jar"], sp["lid"]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    jar = env.part_state("jar"); lid = env.part_state("lid"); bowl = env.part_state("bowl")
    objs = {"jar": {"pos": rnd(jar["pos"]), "quat_wxyz": rnd(jar["quat_wxyz"]), "note": "origin = the centre of its base"},
            "lid": {"pos": rnd(lid["pos"]), "quat_wxyz": rnd(lid["quat_wxyz"]), "note": "origin = the centre of the flange's underside"},
            "bowl": {"pos": rnd(bowl["pos"]), "quat_wxyz": rnd(bowl["quat_wxyz"]), **bowl_geom(sp, bowl["pos"])}}
    for n in OLIVES:
        st = env.part_state(n); g = GEOM.get(n) or {"c": [0, 0, 0], "h": [0.013, 0.010, 0.010]}
        R = _rot(st["quat_wxyz"]); c = np.asarray(st["pos"], float) + R @ np.asarray(g["c"], float)
        if olive_hidden(sp, jar["pos"], c):
            objs[n] = {"visible": False, "note": "inside the opaque jar: its pose is not reported"}
        else:
            e = np.abs(R) @ np.asarray(g["h"], float)
            objs[n] = {"visible": True, "pos": rnd(st["pos"]), "quat_wxyz": rnd(st["quat_wxyz"]), "aabb": [rnd(c - e), rnd(c + e)],
                       "note": "its local x axis is its long axis"}
    j0 = [J["xy"][0], J["xy"][1], J["z"]]
    return {"objects": objs,
            "fixtures": {"counter_top_z": COUNTER_Z,
                         "jar": {"base_centre_xyz": rnd(j0), "height_m": Z_TOP, "body_outer_diameter_m": 2 * (BODY_RI + WALL),
                                 "body_inner_diameter_m": 2 * BODY_RI, "inner_floor_z": round(j0[2] + BASE_T, 4),
                                 "shoulder_from_z": round(j0[2] + Z_BODY_TOP, 4), "neck_from_z": round(j0[2] + Z_NECK0, 4),
                                 "lip_top_z": round(j0[2] + Z_TOP, 4),
                                 "neck_inner_diameter_m": "not reported: narrow, differs between scenes (measure it by contact)",
                                 "neck_wall_m": NECK_WALL, "lip_outer_extra_m": LIP_WALL,
                                 "note": "opaque glazed stoneware; a free body standing on the counter (not fixed)"},
                         "lid": {"note": "loose cork stopper: a plug in the neck, a flange resting on the lip (a little wider than the lip) "
                                         "and a wooden knob on top; a free body",
                                 "knob_diameter_m": L["knob_d"], "knob_top_above_flange_underside_m": round(L["flange_t"] + L["knob_h"], 4),
                                 "flange_thickness_m": L["flange_t"], "plug_length_m": L["plug_len"],
                                 "origin": "centre of the flange's underside (on the lip when the jar is closed)"},
                         "bowl": bowl_geom(sp, bowl["pos"]),
                         "olives": "olive_00 .. olive_%02d (each reported only while outside the jar)" % (N_OLIVES - 1),
                         "workspace": sp["workspace"],
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "-y",
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15,
                         "finger_from_35_mm_above_the_tip": "21 wide, 24 thick", "fingertip_below_flange": 112,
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
    jx, jy = JAR_XY                                # the nominal place: the cameras do not follow the seed
    return {
        "overview": MAIN_CAM,
        "counter": ((-1.95, 4.05, 1.40), (-1.98, 3.60, 0.95), 26.0),
        "jar": ((jx + 0.25, jy + 0.30, 1.20), (jx, jy, COUNTER_Z + 0.10), 40.0),
    }
