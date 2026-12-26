"""Scene module of the RoboDIY Exam task ring-out-of-sink-drain (OmniGibson: a BEHAVIOR-1K house): a ring fell into
the bathroom sink drain; get it out and put it in the ring dish.

Coordinates: metres, Z up, the house's frame (Wainscott_1_int; only its bathroom is loaded, without the house's pedestal
sinks). The arm stands on a pedestal in front of the task's own pedestal sink, facing -y (the sink and the wall). The
sink's drain is a vertical pipe (bore 38 mm) below the basin's opening; at its bottom it turns into a horizontal trap arm
of the same bore running toward the wall, closed by a cleanout cap 58 mm from the drain axis, with a slip-joint groove
across it. A gold ring (outer 24 mm, inner 18 mm, 3 mm) stands on edge in that groove, out of sight and beyond any
straight line through the opening. A glazed ring dish stands on the cabinet top beside the sink, on the robot's left (+x).
Hidden: the drain's depth from its opening to the top of the trap arm (88-100 mm; the arm's floor is 38 mm lower),
the groove's distance along the trap (33.5-37 mm), the ring's mass and friction. Dynamic parts: the ring,
the dish. The sink is fixed. No declared mechanism.
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "ring-out-of-sink-drain"
TITLE = "Ring out of the sink drain"
GOAL = "A ring fell into the bathroom sink drain. Get it out and put it in the ring dish."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K bathroom (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · drain depth and ring place hidden"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The ring is out of sight in the drain trap."
SINK = [4.09, 8.58]
DISH = [4.55, 8.68, 0.895]
BASE = [4.09, 9.20, 0.86]
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((4.80, 9.45, 1.75), (4.15, 8.62, 0.85), 24.0)
PIP_OFF = (0.20, 0.22, 0.14)
PIP_FOCAL = 36.0
PARTS = {"ring": ROOT + "/Ring/base_link", "dish": ROOT + "/Dish/base_link"}
SEALABLE = {"ring": False, "dish": False}
DECLARED_JOINTS = []
DRAIN_REST = 0.0005       # rest offset of the basin's and the drain's colliders, m (see add_sink)
IK_SMOOTH = True
P0 = dict(
    deck=dict(hx=0.27, hy=0.22, rc=0.07, z0=0.830, z1=0.860),
    bowl=dict(r_open=0.170, shell=0.015,
              profile=[[0.170, 0.850], [0.167, 0.818], [0.158, 0.790], [0.140, 0.764], [0.115, 0.742], [0.085, 0.725],
                       [0.058, 0.713], [0.036, 0.705]]),
    drain=dict(r=0.019, wall=0.004, depth=0.094, z_top=0.700, flange_w=0.008, mu=0.4),
    pedestal=dict(r_base=0.11, r_col=0.065, z_top=0.540),
    ceramic_mu=0.5,
    trap=dict(groove_y=0.035, groove_w=0.004, groove_d=0.003, end_y=0.058),
    ring=dict(r_in=0.0090, r_out=0.0120, h=0.0030, mass=0.006, mu=0.4, tilt_deg=8.0),
    dish=dict(r_in=0.044, r_out=0.050, h=0.016, floor=0.004, mass=0.08, mu=0.5),
)


def make_spec(seed, variant=None):
    """The scene of a seed. Hidden: the drain's depth (88-100 mm), the groove's distance along the trap arm (33.5-37 mm),
    the ring's mass (5-8 g) and friction (0.36-0.44)."""
    import copy
    rng = np.random.default_rng(700 + int(seed))
    P = copy.deepcopy(P0)
    P["drain"]["depth"] = float(rng.uniform(0.088, 0.100))
    P["trap"]["groove_y"] = float(rng.uniform(0.0335, 0.037))
    P["ring"]["mass"] = float(rng.uniform(0.005, 0.008)); P["ring"]["mu"] = float(rng.uniform(0.36, 0.44))
    D = P["drain"]; D["z_bottom"] = D["z_top"] - D["depth"]
    rt = D["r"]; P["trap"]["z_axis"] = D["z_bottom"] - rt; P["trap"]["z_floor"] = P["trap"]["z_axis"] - rt
    tp, rg = P["trap"], P["ring"]; th = math.radians(rg["tilt_deg"])
    zl = tp["z_floor"] - tp["groove_d"] + 0.0005                 # the ring stands on edge in the groove, top leaning to -y
    rg["pos"] = [SINK[0], SINK[1] - tp["groove_y"] - rg["r_out"] * math.sin(th), zl + rg["r_out"] * math.cos(th) + rg["h"] / 2 * math.sin(th)]
    rg["quat_wxyz"] = [math.cos((math.pi / 2 + th) / 2), math.sin((math.pi / 2 + th) / 2), 0.0, 0.0]
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": P["deck"]["z1"],
        "robot_base": list(BASE), "robot_base_quat_wxyz": [math.cos(-math.pi / 4), 0.0, 0.0, math.sin(-math.pi / 4)],   # facing -y
        "sink": {"xy": list(SINK)}, "dish_xyz": list(DISH), "p": P,
        "station": {"center_xy": [4.70, 9.62], "top_z": BASE[2] + 0.22, "opening": [0.25, 0.15], "depth": 0.34},
        "clear_top_z": P["deck"]["z1"] + 0.08,
        "hidden": ["p.drain.depth", "p.drain.z_bottom", "p.trap", "p.ring.mass", "p.ring.mu", "p.ring.pos", "p.ring.quat_wxyz"],
    }
    return spec


def workspace(spec):
    return {"x": [3.85, 4.85], "y": [8.38, 9.72], "z": [0.54, 1.40]}


def OG_SCENE(spec):
    return {"scene_model": "Wainscott_1_int", "load_room_instances": ["bathroom_0"], "not_load_object_categories": ["pedestal_sink"]}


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


def rrect_radius(hx, hy, rc, ang):
    """distance from the centre to a rounded rectangle boundary along direction ang"""
    lo, hi = 0.0, 1.0
    c, s = math.cos(ang), math.sin(ang)
    for _ in range(40):
        m = (lo + hi) / 2; x, y = abs(m * c), abs(m * s)
        dx, dy = max(x - (hx - rc), 0.0), max(y - (hy - rc), 0.0)
        inside = (x <= hx and y <= hy) and (dx * dx + dy * dy <= rc * rc)
        lo, hi = (m, hi) if inside else (lo, m)
    return lo


def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    ped = A.mat("PedestalGrey", (.40, .42, .44), .45, .4)
    A.box(ROOT + "/Pedestal/Body", (bx, by, bz / 2), (0.24, 0.24, bz), ped, .004)
    A.collider_box(ROOT + "/Pedestal/Col", (bx, by, bz / 2), (0.24, 0.24, bz), A.pmat("pedestal", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    add_sink(A, spec); add_ring(A, spec); add_dish(A, spec)
    return info


def add_sink(A, spec):
    from pxr import PhysxSchema
    P = spec["p"]; D = P["drain"]; BW = P["bowl"]; DK = P["deck"]; TR = P["trap"]
    prof = [list(p) for p in BW["profile"]] + [[D["r"], D["z_top"]]]
    a = Asset(A, "Sink", (SINK[0], SINK[1], 0.0), 0.0, fixed=True)
    CER = a.look("ceramic", (0.93, 0.93, 0.92), 0.0, 0.18); CHR = a.look("chrome", (0.80, 0.81, 0.83), 1.0, 0.14)
    DRK = a.look("drain_dark", (0.30, 0.30, 0.32), 0.5, 0.45)
    CP = a.pmat("ceramic", P["ceramic_mu"], P["ceramic_mu"]); DP = a.pmat("drain", D["mu"], D["mu"])
    a.link("base_link", 30.0)
    NS = 32
    for k in range(NS):                    # deck slab with a circular opening
        a0 = 2 * math.pi * k / NS; a1 = 2 * math.pi * (k + 1) / NS
        rin = BW["r_open"] / math.cos((a1 - a0) / 2); pts = []
        for an in (a0, a1):
            for z in (DK["z0"], DK["z1"]):
                pts.append([rin * math.cos(an), rin * math.sin(an), z])
        for i in range(5):
            an = a0 + (a1 - a0) * i / 4; rr = rrect_radius(DK["hx"], DK["hy"], DK["rc"], an)
            for z in (DK["z0"], DK["z1"]):
                pts.append([rr * math.cos(an), rr * math.sin(an), z])
        a.collider("base_link", pts, CP)
    # The drain is searched by touch. Where a thin tool pressed a few micrometres into these hulls (the basin's lip at the
    # opening, the pipe, the trap), PhysX now and then reported a depth of 4 mm and threw the tool 10 mm away (5000 N and
    # more in one step). With a rest offset the contact comes to rest before the hulls overlap; the colliders' faces stand
    # back by as much, so the surface that a tool or the ring feels is where P0 says.
    RO = DRAIN_REST; n_before = a.n
    for b in range(len(prof) - 1):         # bowl shell
        (r0, z0), (r1, z1) = prof[b], prof[b + 1]
        t = np.array([r1 - r0, z1 - z0]); t /= np.linalg.norm(t); nrm = np.array([t[1], -t[0]])
        if nrm[1] > 0:
            nrm = -nrm
        r0, z0, r1, z1 = r0 + RO * nrm[0], z0 + RO * nrm[1], r1 + RO * nrm[0], z1 + RO * nrm[1]
        if b == len(prof) - 2:
            r1 = D["r"] + RO               # the lip: flush with the pipe
        for k in range(NS):
            a0 = 2 * math.pi * k / NS; a1 = 2 * math.pi * (k + 1) / NS; pts = []
            for (rr, zz) in ((r0, z0), (r1, z1)):
                for an in (a0, a1):
                    ri = rr / math.cos((a1 - a0) / 2)
                    pts.append([ri * math.cos(an), ri * math.sin(an), zz])
                    ro = rr + BW["shell"] * abs(nrm[0]) + 0.004; zo = zz + BW["shell"] * nrm[1]
                    pts.append([ro * math.cos(an), ro * math.sin(an), zo])
            a.collider("base_link", pts, CP)
    rt, wt = D["r"] + RO, D["wall"]; zax = TR["z_axis"]
    gy, gw, gd, ye = TR["groove_y"], TR["groove_w"] + 2 * RO, TR["groove_d"], TR["end_y"] + RO
    for k in range(24):                    # the vertical pipe ends on the trap arm's inner surface
        a0 = 2 * math.pi * k / 24; a1 = 2 * math.pi * (k + 1) / 24
        xmin = min(abs(rt * math.cos(a0)), abs(rt * math.cos(a1))) if math.cos(a0) * math.cos(a1) > 0 else 0.0
        zlo = zax + math.sqrt(max(rt * rt - xmin * xmin, 0.0))
        a.collider("base_link", sector_pts(rt, rt + wt, a0, a1, zlo, D["z_top"] + 0.001, n=2), DP)

    def ysector(r0, r1, b0, b1, y0, y1):   # a sector of the trap arm's wall about the y axis
        rc = r0 / math.cos((b1 - b0) / 2)
        return [[rr * math.sin(bb), yy, zax + rr * math.cos(bb)] for rr in (rc, r1) for bb in (b0, b1) for yy in (y0, y1)]
    yback = rt + wt
    for k in range(24):
        b0 = 2 * math.pi * k / 24; b1 = 2 * math.pi * (k + 1) / 24
        spans = [(-ye, yback)]
        if math.cos((b0 + b1) / 2) > 0:    # upper half: the opening under the vertical pipe stays free
            xs = [abs(rt * math.sin(bb)) for bb in (b0, b1)]
            xmin = 0.0 if math.sin(b0) * math.sin(b1) < 0 else min(xs)
            if xmin < rt:
                yc = math.sqrt(rt * rt - xmin * xmin) + 0.0005
                spans = [(-ye, -yc), (yc, yback)]
        for (y0, y1) in spans:             # the slip-joint groove: wall pieces stop at the seam, a deeper ring piece inside it
            for (u0, u1) in ((y0, min(y1, -gy - gw / 2)), (max(y0, -gy + gw / 2), y1)):
                if u1 - u0 > 1e-4:
                    a.collider("base_link", ysector(rt, rt + wt, b0, b1, u0, u1), DP)
            if y0 < -gy - gw / 2 and y1 > -gy + gw / 2:
                a.collider("base_link", ysector(rt + gd, rt + gd + wt, b0, b1, -gy - gw / 2, -gy + gw / 2), DP)
    cc, _ = circ(rt + wt + 0.001, 24)
    for (y0, y1) in ((-ye - wt, -ye), (rt, yback)):          # the cleanout cap and the closed elbow back
        a.collider("base_link", [[c[0], yy, zax + c[1]] for c in cc for yy in (y0, y1)], DP)
    for k in range(n_before + 1, a.n + 1):
        PhysxSchema.PhysxCollisionAPI.Apply(A.stage.GetPrimAtPath(f"{a.path('base_link')}/c{k}")).CreateRestOffsetAttr(RO)
    PD = P["pedestal"]
    cb, _ = circ(PD["r_base"], 24); cc, _ = circ(PD["r_col"], 24)
    a.collider("base_link", np.vstack([np.c_[cb, np.zeros(len(cb))], np.c_[cc, np.full(len(cc), PD["z_top"])]]), CP)
    for pp in (box_pts([-0.018, -0.205, DK["z1"]], [0.018, -0.170, DK["z1"] + 0.07]),
               box_pts([-0.012, -0.200, DK["z1"] + 0.05], [0.012, -0.110, DK["z1"] + 0.07])):     # the faucet
        a.collider("base_link", pp, CP); a.hull_visual("base_link", pp, CHR)
    a.sweep_visual("base_link", [(z, r) for r, z in prof[::-1]][::-1], CER, outline=lambda lv: circ(lv[1], 96))

    def deck_outline(lv):
        z, sc = lv; pts = []; nn = []
        for i in range(96):
            an = 2 * math.pi * i / 96; rr = rrect_radius(DK["hx"], DK["hy"], DK["rc"], an) * sc
            pts.append([rr * math.cos(an), rr * math.sin(an)]); nn.append([math.cos(an), math.sin(an)])
        return np.array(pts), np.array(nn)
    a.sweep_visual("base_link", [(DK["z0"] - 0.03, 0.80), (DK["z0"], 0.97), (DK["z1"] - 0.004, 1.0), (DK["z1"], 0.985)], CER, outline=deck_outline)
    ring_o, _ = deck_outline((DK["z1"], 0.985)); ring_i, _ = circ(BW["r_open"], 96)
    pts = [[p[0], p[1], DK["z1"]] for p in ring_o] + [[p[0], p[1], DK["z1"]] for p in ring_i]
    A.mesh(a.path("base_link") + "/deck_top", pts, [[i, 96 + i, 96 + (i + 1) % 96, (i + 1) % 96] for i in range(96)], CER, double=True)
    a.sweep_visual("base_link", [(DK["z0"] - 0.03, 0.20), (PD["z_top"] + 0.05, 0.11), (PD["z_top"], PD["r_col"] + 0.01)], CER, outline=lambda lv: circ(lv[1], 64))
    a.sweep_visual("base_link", [(0.0, PD["r_base"]), (0.03, PD["r_base"] - 0.01), (0.06, PD["r_col"] + 0.004), (PD["z_top"], PD["r_col"])], CER, outline=lambda lv: circ(lv[1], 64))
    a.sweep_visual("base_link", [(D["z_top"] + 0.0012, D["r"] + D["flange_w"]), (D["z_top"] + 0.0012, D["r"])], CHR, outline=lambda lv: circ(lv[1], 64))
    a.sweep_visual("base_link", [(D["z_top"] + 0.0010, D["r"]), (zax, D["r"])], DRK, outline=lambda lv: circ(lv[1], 48))


def add_ring(A, spec):
    from pxr import UsdGeom, PhysxSchema
    RG = spec["p"]["ring"]; w, x, y, z = RG["quat_wxyz"]
    ang = 2 * math.degrees(math.acos(max(-1.0, min(1.0, w))))
    a = Asset(A, "Ring", RG["pos"], 0.0)
    xf = UsdGeom.XformCommonAPI(A.stage.GetPrimAtPath(a.root)); xf.SetRotate((ang, 0.0, 0.0))     # on edge: about x
    GOLD = a.look("gold", (0.86, 0.66, 0.26), 1.0, 0.22); RP = a.pmat("ring", RG["mu"], RG["mu"])
    prim = a.link("base_link", RG["mass"]).GetPrim()
    h2 = RG["h"] / 2
    for k in range(16):
        a0 = 2 * math.pi * k / 16; a1 = 2 * math.pi * (k + 1) / 16
        c = a.collider("base_link", sector_pts(RG["r_in"], RG["r_out"], a0, a1, -h2, h2, n=2), RP)
        PhysxSchema.PhysxCollisionAPI.Apply(c).CreateContactOffsetAttr(0.0006)
    ro, ri = RG["r_out"], RG["r_in"]
    for lv in ([(-h2, ro - 0.0006), (-h2 + 0.0006, ro), (h2 - 0.0006, ro), (h2, ro - 0.0006)], [(h2, ro - 0.0006), (h2, ri + 0.0006)],
               [(h2, ri + 0.0006), (h2 - 0.0006, ri), (-h2 + 0.0006, ri), (-h2, ri + 0.0006)], [(-h2, ri + 0.0006), (-h2, ro - 0.0006)]):
        a.sweep_visual("base_link", lv, GOLD, outline=lambda l: circ(l[1], 64))
    PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateEnableCCDAttr(True)


def add_dish(A, spec):
    DS = spec["p"]["dish"]
    a = Asset(A, "Dish", spec["dish_xyz"], 0.0)
    GLZ = a.look("glaze", (0.30, 0.48, 0.66), 0.0, 0.22); GLZW = a.look("glaze_in", (0.92, 0.93, 0.95), 0.0, 0.18)
    DSP = a.pmat("dish", DS["mu"], DS["mu"])
    a.link("base_link", DS["mass"], (0.0, 0.0, 0.0005))
    cd, _ = circ(DS["r_in"] + 0.002, 32)
    a.collider("base_link", np.vstack([np.c_[cd, np.zeros(len(cd))], np.c_[cd, np.full(len(cd), DS["floor"])]]), DSP)
    for k in range(24):
        a0 = 2 * math.pi * k / 24; a1 = 2 * math.pi * (k + 1) / 24
        a.collider("base_link", sector_pts(DS["r_in"], DS["r_out"], a0, a1, 0.0, DS["h"], n=2), DSP)
    for lv, lk in (([(0.0, DS["r_out"] - 0.006), (0.004, DS["r_out"] - 0.001), (DS["h"] - 0.002, DS["r_out"]), (DS["h"], DS["r_out"] - 0.002)], GLZ),
                   ([(DS["h"], DS["r_out"] - 0.002), (DS["h"], DS["r_in"] + 0.001)], GLZ),
                   ([(DS["h"], DS["r_in"] + 0.001), (DS["floor"] + 0.002, DS["r_in"]), (DS["floor"], DS["r_in"] - 0.004)], GLZW),
                   ([(DS["floor"], DS["r_in"] - 0.004), (DS["floor"], 0.0005)], GLZW), ([(0.0, 0.0005), (0.0, DS["r_out"] - 0.006)], GLZ)):
        a.sweep_visual("base_link", lv, lk, outline=lambda l: circ(l[1], 64))


def post_build(H, spec):
    """The thin ring needs continuous collision detection: turn it on for the scene (only bodies that ask for it use it)."""
    from pxr import UsdPhysics, PhysxSchema
    for prim in H["stage"].Traverse():
        if prim.IsA(UsdPhysics.Scene):
            PhysxSchema.PhysxSceneAPI.Apply(prim).CreateEnableCCDAttr(True)
    return {"ccd": True}


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/Sink" in p: return "sink"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    return {}


def privileged_observation(env):
    sp = env.spec; P = sp["p"]; dish = env.part_state("dish")
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    return {"objects": {"dish": {"pos": rnd(dish["pos"]), "quat_wxyz": rnd(dish["quat_wxyz"]), "note": "origin = centre of its bottom face"}},
            "fixtures": {"sink": {"drain_xy": list(SINK), "drain_opening_diameter_m": 2 * P["drain"]["r"], "drain_top_z": P["drain"]["z_top"],
                                  "basin_opening_diameter_m": 2 * P["bowl"]["r_open"], "deck_top_z": P["deck"]["z1"],
                                  "trap_direction": [0.0, -1.0], "trap_bore_diameter_m": 2 * P["drain"]["r"],
                                  "note": ("pedestal sink, round ceramic basin; the drain is a vertical pipe (bore = the opening) whose depth "
                                           "differs between scenes; at its bottom it turns into a horizontal trap arm of the "
                                           "same bore running toward -y (the wall), closed by a cleanout cap ~58 mm from the drain axis. The "
                                           "ring stands on edge somewhere in the trap arm; its pose is not reported")},
                         "ring_dish": {"xy": rnd(dish["pos"][:2]), "base_z": round(dish["pos"][2] - 0.0005, 4), "inner_diameter_m": 2 * P["dish"]["r_in"],
                                       "height_m": P["dish"]["h"], "floor_thickness_m": P["dish"]["floor"]},
                         "ring": {"outer_diameter_m": 2 * P["ring"]["r_out"], "inner_diameter_m": 2 * P["ring"]["r_in"], "height_m": P["ring"]["h"]},
                         "cabinet_top_z": DISH[2], "robot_base_xyz": sp["robot_base"], "robot_faces": "-y",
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
        "sink_top": ((4.09, 8.95, 1.35), (4.09, 8.58, 0.80), 30.0),
        "dish": ((4.75, 9.00, 1.20), (4.55, 8.68, 0.90), 34.0),
    }
