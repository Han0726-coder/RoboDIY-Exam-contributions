"""Scene module of the RoboDIY Exam task open-the-paint-can (OmniGibson: a BEHAVIOR-1K house): open the paint can and put
the lid on the newspaper.

Coordinates: metres, Z up, the house's frame (Ihlen_0_int; only its garage is loaded). The arm stands on a pedestal in
front of the task's own workbench (top z 0.90), facing +y. On the bench: a rubber mat with a steel paint can held in a
bench clamp (fixed), its lid pressed into the can's chime, and a newspaper beside it. The lid sits on an inner ledge; the
outer bead is lower, which leaves a 3 mm slot under the lid's outer edge. Declared mechanism: the lid's press fit is
3-5 one-sided snap spots (breakable PhysX D6 joints that resist only pull-off) at hidden angles round the rim, 15-25 N
each: a pry breaks the spots near it, the far ones keep holding, and the lid hinges about them. Hidden: the number and
angles of the spots, their strength, the can's diameter (64-72 mm), the newspaper's offset. Dynamic parts: the lid and
the newspaper. The can and the bench are fixed.
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "open-the-paint-can"
TITLE = "Open the paint can"
GOAL = "Open the paint can and put the lid on the newspaper."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K garage (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · press fit = declared breakable snap joints"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The press fit's spots and strength are not reported."
BENCH = [3.20, 3.70]
BASE = [3.20, 3.02, 0.86]
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((4.35, 2.30, 1.75), (3.15, 3.70, 0.95), 24.0)
PIP_OFF = (0.18, -0.20, 0.14)
PIP_FOCAL = 40.0
PARTS = {"lid": ROOT + "/Lid/base_link", "paper": ROOT + "/Paper/base_link"}
SEALABLE = {"lid": True, "paper": False}
DECLARED_JOINTS = [ROOT + "/PressFit"]
IK_SMOOTH = True
P0 = dict(
    can=dict(R=0.034, H=0.085, wall=0.003, bottom=0.004, mass=0.95, com_z=0.035, mu=0.45),
    chime=dict(ledge_w=0.0045, bead_out=0.0015, step=0.003, depth=0.008),
    lid=dict(overhang=0.001, t=0.003, plug_h=0.006, plug_w=0.0027, plug_gap=0.0003, mass=0.035, mu=0.20),
    press_fit=dict(n=4, angles_deg=[30.0, 125.0, 215.0, 300.0], r_off=0.003, break_force_N=20.0, break_torque_Nm=1.0e7, mode="snap"),
    bench=dict(hx=0.70, hy=0.35, z_top=0.90, t=0.04, mu=0.6),
    mat=dict(hx=0.15, hy=0.15, t=0.004, cx=-0.10, cy=-0.12, mu=1.0),
    paper=dict(hx=0.21, hy=0.15, t=0.002, mass=0.06, mu=0.5),
)


def make_spec(seed, variant=None):
    """The scene of a seed. Hidden: the press fit (3-5 snap spots at irregular angles round the rim, 15-25 N each), the
    can's diameter (64-72 mm), the newspaper's offset (up to 25 mm)."""
    import copy
    rng = np.random.default_rng(1100 + 11 * int(seed))
    P = copy.deepcopy(P0)
    P["can"]["R"] = float(rng.uniform(0.032, 0.036))
    n = int(rng.integers(3, 6)); a0 = float(rng.uniform(0.0, 360.0))
    P["press_fit"].update(n=n, break_force_N=float(rng.uniform(15.0, 25.0)),
                          angles_deg=[round((a0 + k * 360.0 / n + float(rng.uniform(-18.0, 18.0))) % 360.0, 1) for k in range(n)])
    C, MT, BN = P["can"], P["mat"], P["bench"]
    zt = BN["z_top"] + MT["t"]
    can = [BENCH[0] + MT["cx"], BENCH[1] + MT["cy"], zt + 0.0002]
    paper = [BENCH[0] + 0.28 + float(rng.uniform(-0.025, 0.025)), BENCH[1] - 0.10 + float(rng.uniform(-0.02, 0.02)), BN["z_top"] + 0.0002]
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BN["z_top"],
        "robot_base": list(BASE), "robot_base_quat_wxyz": [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)],   # facing +y
        "p": P, "can_xyz": can, "lid_xyz": [can[0], can[1], can[2] + C["H"]], "paper_xyz": paper,
        "station": {"center_xy": [3.82, 3.05], "top_z": BASE[2] + 0.22, "opening": [0.25, 0.15], "depth": 0.34},
        "clear_top_z": zt + C["H"] + 0.06,
        "hidden": ["p.press_fit", "p.can.R"],
    }
    return spec


def workspace(spec):
    return {"x": [2.70, 3.97], "y": [2.95, 4.00], "z": [0.90, 1.50]}


def OG_SCENE(spec):
    return {"scene_model": "Ihlen_0_int", "load_room_instances": ["garage_0"]}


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
    add_can(A, spec); add_lid(A, spec); add_bench(A, spec); add_paper(A, spec)
    return info


def add_can(A, spec):
    P = spec["p"]; C, CH = P["can"], P["chime"]; R, H = C["R"], C["H"]
    a = Asset(A, "Can", spec["can_xyz"], 0.0, fixed=True)            # held in the bench clamp (a fixture)
    a.link("base_link", C["mass"])
    CP = a.pmat("can", C["mu"], C["mu"] * 0.9)
    TIN = a.look("tin", (0.62, 0.63, 0.66), 1.0, 0.25); LABEL = a.look("label", (0.80, 0.14, 0.10), 0.0, 0.5)
    PAINTRIM = a.look("paint_rim", (0.15, 0.32, 0.62), 0.0, 0.4)
    a.collider("base_link", [[R * math.cos(t), R * math.sin(t), z] for t in np.linspace(0, 2 * math.pi, 32, endpoint=False) for z in (0.0, C["bottom"])], CP)
    r_ledge_in = R - 0.001 - CH["ledge_w"]
    for k in range(24):
        a0, a1 = 2 * math.pi * k / 24, 2 * math.pi * (k + 1) / 24
        a.collider("base_link", sector_pts(R - C["wall"], R, a0, a1, C["bottom"], H - CH["depth"]), CP)
        a.collider("base_link", sector_pts(r_ledge_in, R - 0.001, a0, a1, H - CH["depth"], H), CP)
        a.collider("base_link", sector_pts(R - 0.001, R + CH["bead_out"], a0, a1, H - CH["depth"], H - CH["step"]), CP)
    a.sweep_visual("base_link", [(0.0, R), (H - CH["depth"], R)], TIN, outline=lambda lv: circ(lv[1], 64), cap_bottom=True)
    a.sweep_visual("base_link", [(0.012, R + 0.0002), (H - 0.018, R + 0.0002)], LABEL, outline=lambda lv: circ(lv[1], 64))
    a.sweep_visual("base_link", [(H - CH["depth"], R + CH["bead_out"]), (H - CH["step"], R + CH["bead_out"]), (H - CH["step"], R - 0.001),
                                 (H, R - 0.001), (H, r_ledge_in), (H - CH["depth"], r_ledge_in)], TIN, outline=lambda lv: circ(lv[1], 64))
    a.sweep_visual("base_link", [(H - CH["depth"] - 0.002, r_ledge_in), (H - CH["depth"] - 0.002, 0.0005)], PAINTRIM, outline=lambda lv: circ(lv[1], 48))


def add_lid(A, spec):
    P = spec["p"]; C, CH, L = P["can"], P["chime"], P["lid"]; R = C["R"]
    a = Asset(A, "Lid", spec["lid_xyz"], 0.0)
    a.link("base_link", L["mass"])
    LP = a.pmat("lid", L["mu"], L["mu"] * 0.9, combine="min")          # painted, slightly oily
    LTIN = a.look("lid_tin", (0.70, 0.71, 0.74), 1.0, 0.22)
    r_lid = R + L["overhang"]; r_ledge_in = R - 0.001 - CH["ledge_w"]; r_plug_out = r_ledge_in - L["plug_gap"]
    a.collider("base_link", [[r_lid * math.cos(t), r_lid * math.sin(t), z] for t in np.linspace(0, 2 * math.pi, 48, endpoint=False) for z in (0.0, L["t"])], LP)
    for k in range(24):
        a0, a1 = 2 * math.pi * k / 24, 2 * math.pi * (k + 1) / 24
        a.collider("base_link", sector_pts(r_plug_out - L["plug_w"], r_plug_out, a0, a1, -L["plug_h"], 0.0), LP)
    a.sweep_visual("base_link", [(0.0, r_lid), (L["t"], r_lid)], LTIN, outline=lambda lv: circ(lv[1], 64), cap_top=True)
    a.sweep_visual("base_link", [(0.0, r_lid), (0.0, r_plug_out), (-L["plug_h"], r_plug_out), (-L["plug_h"], r_plug_out - L["plug_w"]),
                                 (0.0, r_plug_out - L["plug_w"]), (0.0, 0.0005)], LTIN, outline=lambda lv: circ(lv[1], 64))


def add_bench(A, spec):
    P = spec["p"]; BN, MT, C = P["bench"], P["mat"], P["can"]; R = C["R"]
    a = Asset(A, "Bench", (BENCH[0], BENCH[1], 0.0), 0.0, fixed=True)
    a.link("base_link", 40.0)
    WP = a.pmat("wood", BN["mu"], BN["mu"] * 0.9); MP = a.pmat("rubber", MT["mu"], MT["mu"] * 0.9)
    WOOD = a.look("wood", (0.55, 0.38, 0.22), 0.0, 0.6); LEG = a.look("leg", (0.20, 0.20, 0.22), 0.6, 0.4)
    RUB = a.look("rubber", (0.08, 0.08, 0.08), 0.0, 0.9); CLP = a.look("clamp", (0.85, 0.55, 0.10), 0.3, 0.5)
    zt, t = BN["z_top"], BN["t"]
    for pts, lk, pm in [(box_pts([-BN["hx"], -BN["hy"], zt - t], [BN["hx"], BN["hy"], zt]), WOOD, WP),
                        (box_pts([-BN["hx"] + 0.04, -BN["hy"] + 0.04, 0.15], [BN["hx"] - 0.04, BN["hy"] - 0.04, 0.17]), WOOD, WP),
                        (box_pts([MT["cx"] - MT["hx"], MT["cy"] - MT["hy"], zt], [MT["cx"] + MT["hx"], MT["cy"] + MT["hy"], zt + MT["t"]]), RUB, MP)]:
        a.collider("base_link", pts, pm); a.hull_visual("base_link", pts, lk)
    for sx in (-1, 1):
        for sy in (-1, 1):
            lg = box_pts([sx * (BN["hx"] - 0.06) - 0.025, sy * (BN["hy"] - 0.05) - 0.025, 0.0], [sx * (BN["hx"] - 0.06) + 0.025, sy * (BN["hy"] - 0.05) + 0.025, zt - t])
            a.collider("base_link", lg, WP); a.hull_visual("base_link", lg, LEG)
    zc0, zc1 = zt + MT["t"], zt + MT["t"] + 0.035                      # the bench clamp's padded V-jaws on the can
    for sx in (-1, 1):
        jaw = box_pts([MT["cx"] + sx * (R + 0.0005), MT["cy"] - 0.022, zc0], [MT["cx"] + sx * (R + 0.016), MT["cy"] + 0.022, zc1])
        a.collider("base_link", jaw, WP); a.hull_visual("base_link", jaw, CLP)
    a.hull_visual("base_link", box_pts([MT["cx"] - R - 0.045, MT["cy"] - 0.006, zc0 + 0.012], [MT["cx"] + R + 0.045, MT["cy"] + 0.006, zc0 + 0.024]), LEG)


def add_paper(A, spec):
    PP = spec["p"]["paper"]
    a = Asset(A, "Paper", spec["paper_xyz"], 0.0)
    a.link("base_link", PP["mass"])
    NP = a.pmat("paper", PP["mu"], PP["mu"] * 0.9)
    pb = box_pts([-PP["hx"], -PP["hy"], 0.0], [PP["hx"], PP["hy"], PP["t"]])
    a.collider("base_link", pb, NP)
    a.hull_visual("base_link", pb, a.look("news", (0.86, 0.85, 0.82), 0.0, 0.85))
    ink = a.look("ink", (0.20, 0.20, 0.20), 0.0, 0.9); prt = a.look("print", (0.55, 0.55, 0.53), 0.0, 0.9)
    A.box(a.path("base_link") + "/Masthead", (0.0, PP["hy"] - 0.025, PP["t"] + 0.0002), (2 * PP["hx"] - 0.03, 0.025, 0.0003), ink, .0001)
    for k in range(9):                                                 # columns of print
        A.box(a.path("base_link") + f"/Line{k}", (-PP["hx"] + 0.06 + 0.035 * k, -0.02, PP["t"] + 0.0002), (0.025, 2 * PP["hy"] - 0.09, 0.0002), prt, .0001)


def post_build(H, spec):
    """Declared mechanism: the lid's press fit = one-sided snap spots, breakable D6 joints between the world (the can is
    fixed) and the lid at points on the chime's ledge: each resists only pull-off (transZ upper limit 0); tilt and push-in
    are free (compression goes through the ledge contact); PhysX breaks a spot when its constraint force exceeds the limit."""
    from pxr import UsdGeom, UsdPhysics, PhysxSchema, Gf, Sdf
    stage = H["stage"]; P = spec["p"]; PF, C = P["press_fit"], P["can"]
    cx, cy, cz = spec["can_xyz"]; rr = C["R"] - 0.001 - PF["r_off"]; ztop = cz + C["H"]
    UsdGeom.Scope.Define(stage, ROOT + "/PressFit")
    out = []
    for k, ang in enumerate(PF["angles_deg"][:PF["n"]]):
        a = math.radians(ang)
        pw = [cx + rr * math.cos(a), cy + rr * math.sin(a), ztop]          # the spot in the world
        pl = [rr * math.cos(a), rr * math.sin(a), 0.0]                      # the same point in the seated lid's frame
        j = UsdPhysics.Joint.Define(stage, ROOT + f"/PressFit/spot_{k}")
        j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
        prim = j.GetPrim()
        la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(-0.02); la.CreateHighAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(prim)
        j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pw))); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        j.CreateLocalPos1Attr(Gf.Vec3f(*map(float, pl))); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        j.CreateBreakForceAttr(float(PF["break_force_N"])); j.CreateBreakTorqueAttr(float(PF["break_torque_Nm"]))
        j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
        out.append(str(prim.GetPath()))
    return {"press_fit": out}


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/Can" in p: return "can"
    if "/Bench" in p: return "bench"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    return {}


def privileged_observation(env):
    sp = env.spec; P = sp["p"]; C, L, PP = P["can"], P["lid"], P["paper"]
    lid, paper = env.part_state("lid"), env.part_state("paper")
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    r_lid = C["R"] + L["overhang"]; lp = np.asarray(lid["pos"], float)
    return {"objects": {"lid": {"pos": rnd(lid["pos"]), "quat_wxyz": rnd(lid["quat_wxyz"]),
                                "aabb": [rnd([lp[0] - r_lid, lp[1] - r_lid, lp[2]]), rnd([lp[0] + r_lid, lp[1] + r_lid, lp[2] + L["t"]])],
                                "note": "origin = on the lid's axis at its bottom face (= the can's top when seated)"},
                        "paper": {"pos": rnd(paper["pos"]), "quat_wxyz": rnd(paper["quat_wxyz"])}},
            "fixtures": {"workbench_top_z": P["bench"]["z_top"], "bench_xy": list(BENCH), "bench_size_m": [2 * P["bench"]["hx"], 2 * P["bench"]["hy"]],
                         "can": {"axis_xy": rnd(sp["can_xyz"][:2]), "top_z": round(sp["can_xyz"][2] + C["H"], 4),
                                 "note": ("steel paint can held in a bench clamp (fixed); its diameter differs between scenes (see the lid's "
                                          "bounding box). Chime: the lid rests on an inner ledge; the outer bead is lower, which leaves a narrow "
                                          "slot under the lid's outer edge")},
                         "lid": {"origin": "lid axis at its bottom face (= can top when seated)", "thickness_m": L["t"],
                                 "note": "closed: pressed into the chime (where and how tight differs between scenes, not reported)"},
                         "newspaper": {"center_xy": rnd(paper["pos"][:2]), "size_m": [2 * PP["hx"], 2 * PP["hy"]], "top_z": round(paper["pos"][2] + PP["t"], 4)},
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "+y",
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15,
                         "finger_width_further_up": 21, "finger_thickness_further_up": 24, "fingertip_below_flange": 112,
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
        "bench": ((3.20, 3.20, 1.40), (3.15, 3.65, 0.92), 30.0),
        "can_side": ((3.45, 3.35, 1.05), (3.10, 3.58, 0.97), 36.0),
    }
