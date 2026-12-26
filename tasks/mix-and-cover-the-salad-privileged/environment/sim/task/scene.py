"""Scene module of the RoboDIY Exam task mix-and-cover-the-salad (OmniGibson: a BEHAVIOR-1K house): stir the salad in
the deep bowl until the tomato and the cucumber are well mixed, without spilling any, then cover the bowl with its lid.
The kitchen is busy: someone may bump the bowl while the robot works.

Coordinates: metres, Z up, the house's frame (Beechwood_0_int; only its kitchen is loaded). The arm stands on its pedestal
north of the kitchen island, facing -y over it. On the island: the task's own deep salad bowl (straight inner wall, inner
diameter 190 mm, 200 mm deep inside, its inner floor 22 mm above its base, 6 mm wall; 5 kg stoneware on rubber feet,
mu 1.0; a free body) holding 24 red tomato cubes (17 mm, 4.5 g) and 24 green cucumber chunks (22 x 22 x 10 mm, 4 g),
rigid, mu 0.35, that start unmixed (one colour on each side of a line through the bowl's axis); the bowl's lid (a
stoneware disc 224 mm across with a knob and a tapered lip ring that fits just inside the rim; 450 g) lies on the island
to the robot's left (+x).

Declared disturbance (the hidden property): a padded block (orange, 0.12 x 0.08 x 0.07 m, 60 kg, gravity disabled: it
floats at the island's height) parked out of sight below the house. Once the robot's tool or hand has touched the salad
and a hidden delay (8-30 s) has passed, at the first moment the tool's working point is out of the bowl (above its rim or
away from it) and nothing of the robot touches the bowl, the block appears 30 mm clear of the bowl's wall on one side
(+-x, +-20 deg, hidden) and is driven by velocity (5 cm/s, re-set every 1/30 s) against the bowl until it has pushed
40-70 mm (hidden), then withdraws the way it came and is parked again. It acts only through contact (its momentum bounds
the push; never a pose write on the bowl or the salad), at most once per episode, and it stops pushing as soon as the bowl
meets the robot or its tool. Events bump_start / bump_blocked / bump_end are logged; every trace row carries its phase.
Dynamic parts: the bowl, the lid and the block (gravity disabled: declared); the 48 salad pieces are rigid bodies too
(contact name "salad"; their poses are in the trace rows, see extra_state).
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "mix-and-cover-the-salad"
TITLE = "Mix and cover the salad"
GOAL = ("Stir the salad in the deep bowl until the tomato and the cucumber are well mixed, without spilling any, then cover "
        "the bowl with its lid. The kitchen is busy: someone may bump the bowl while you work.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K kitchen (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints)."
BASE = [-0.78, -6.50, 0.86]
HEADING = -90.0
ISLAND_TOP_Z = 0.880                       # nominal, for the bounds and cameras; the built island measures 0.870 (countertop_tpuwys_4)
BOWL_XY = (-0.78, -7.10)
LID_XY = (-0.32, -7.04)
STATION_XY = (-0.25, -6.45)               # near enough that the hand gets over it with a tool that reaches the bowl's floor
PARK = (-0.78, -4.50, -2.50)               # the block's parking place, below the house (out of sight, touching nothing)
BOWL = dict(r_in=0.095, depth=0.200, wall=0.006, base_t=0.022, mass=5.0, mu=1.0)
WALL_K = (1.0e5, 100.0)                     # the bowl's wall gives way like a very stiff spring (N/m, N s/m): see k_deep_bowl
LID = dict(r_disc=0.112, t_disc=0.006, r_lip_in=0.088, r_lip_out=0.093, h_lip=0.008, taper=0.008, r_knob=0.016, h_knob=0.035,
           mass=0.45, mu=0.5)
NUDGER = dict(size=[0.12, 0.08, 0.07], mass=60.0, mu=0.6, speed=0.05, clear=0.030)
PIECE = {"red": dict(size=[0.017, 0.017, 0.017], mass=0.0045, mu=0.35, round_mm=2.5, rgb=(0.82, 0.10, 0.08)),
         "green": dict(size=[0.022, 0.022, 0.010], mass=0.0040, mu=0.35, round_mm=1.5, rgb=(0.30, 0.62, 0.18))}
N_EACH = 24
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((-2.05, -5.70, 1.95), (-0.80, -7.00, 0.95), 22.0)
PIP_OFF = (0.22, 0.20, 0.20)
PIP_FOCAL = 30.0
PARTS = {"bowl": ROOT + "/Bowl/base_link", "lid": ROOT + "/Lid/base_link", "nudger": ROOT + "/Nudger/base_link"}
SEALABLE = {"bowl": False, "lid": False, "nudger": False}
DECLARED_JOINTS = []
IK_SMOOTH = True
GEOM = {}                                   # measured at build time: the island's top under the bowl


def _spawn(rng, n, side, ca, sa):
    """Spawn points of one colour (the scene generator's grid): this colour's half of the bowl, 24 mm grid, 24 mm layers."""
    pts, g = [], 0.024
    for lay in range(6):
        cand = []
        for ix in range(-4, 5):
            for iy in range(-4, 5):
                u, v = ix * g + (0.012 if lay % 2 else 0.0), iy * g
                if u * u + v * v > (BOWL["r_in"] - 0.016) ** 2:
                    continue
                x, y = u * ca - v * sa, u * sa + v * ca
                if side * (x * (-sa) + y * ca) < 0.006:
                    continue
                cand.append((x, y))
        rng.shuffle(cand)
        for (x, y) in cand:
            if len(pts) >= n:
                break
            pts.append((x, y, 0.024 * lay))
        if len(pts) >= n:
            break
    return pts


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the bowl's place on the island (+-30 mm, +-15 mm), the direction of the line that
    separates the tomato from the cucumber (any), the pieces' spawn grid (and so how they settle). Hidden: the bump (its
    delay after the tool first touches the salad 8-30 s, its side +-x with +-20 deg, its distance 40-70 mm)."""
    rng = np.random.default_rng(2300 + 101 + int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    bx, by = BOWL_XY[0] + U(-0.03, 0.03), BOWL_XY[1] + U(-0.015, 0.015)
    split = U(-math.pi, math.pi)
    side = 1 if rng.uniform() < 0.5 else -1
    ang = (0.0 if side > 0 else math.pi) + U(-0.35, 0.35)
    bump = {"delay_s": round(U(8.0, 30.0), 2), "angle": round(ang, 4), "dist": round(U(0.040, 0.070), 4)}
    prng = np.random.default_rng(7 * int(seed) + 3)
    ca, sa = math.cos(split), math.sin(split)
    pieces, k = [], 0
    for col, side_c in (("red", 1), ("green", -1)):
        for (x, y, z) in _spawn(prng, N_EACH, side_c, ca, sa):
            pieces.append({"name": f"pc_{col}_{k:02d}", "colour": col, "off": [round(x, 5), round(y, 5), round(z, 5)],
                           "yaw_deg": round(float(prng.uniform(-180.0, 180.0)), 2)})
            k += 1
    isl = ISLAND_TOP_Z
    # reported to the agent, so the same for every seed: 0.40 / 0.30 m round the bowl's nominal place, plus its range
    W = {"x": [round(BOWL_XY[0] - 0.43, 2), round(BOWL_XY[0] + 0.81, 2)],
         "y": [round(BOWL_XY[1] - 0.31, 2), round(STATION_XY[1] + 0.25, 2)],
         "z": [round(isl + 0.012, 3), round(isl + 0.80, 3)]}
    h = math.radians(HEADING) / 2
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m",
        "robot_base": list(BASE), "robot_base_quat_wxyz": [math.cos(h), 0.0, 0.0, math.sin(h)],      # facing -y
        "island_top_z": isl,
        "bowl": {"xy": [round(bx, 4), round(by, 4)], **BOWL},
        "lid": {"xy": list(LID_XY), **LID},
        "split_angle": round(split, 4),
        "pieces": pieces, "piece_types": {c: {k2: v for k2, v in d.items() if k2 != "rgb"} for c, d in PIECE.items()},
        "mix_required": 0.30,
        "bump": bump, "nudger": dict(NUDGER, park=list(PARK)),
        "workspace": W,
        "station": {"center_xy": list(STATION_XY), "top_z": BASE[2] + 0.22, "opening": [0.25, 0.20], "depth": 0.34},
        "clear_top_z": isl + BOWL["base_t"] + BOWL["depth"] + 0.08,
        "hidden": ["bump.delay_s", "bump.angle", "bump.dist"],
    }


def workspace(spec):
    return spec["workspace"]


def OG_SCENE(spec):
    return {"scene_model": "Beechwood_0_int", "load_room_instances": ["kitchen_0"]}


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


# ------------------------------------------------------------------------------------------------ kitchen asset builders
# (the long-horizon kitchen assets: frying pan, disc, box, deep bowl, lid; collision = convex pieces, visual = revolved
#  shells; physics material friction combine "min"; origin at the centre of the object's base unless stated)
def k_sector(r_in0, r_out0, z0, r_in1, r_out1, z1, a0, a1, k=3):
    pts = []
    for a in np.linspace(a0, a1, k):
        c, s = math.cos(a), math.sin(a)
        for r, z in ((r_in0, z0), (r_out0, z0), (r_in1, z1), (r_out1, z1)):
            pts.append([r * c, r * s, z])
    return np.array(pts)


def k_ring(n, r_in0, r_out0, z0, r_in1, r_out1, z1, ov=math.radians(0.6)):
    da = 2 * math.pi / n
    return [k_sector(r_in0, r_out0, z0, r_in1, r_out1, z1, i * da - ov, (i + 1) * da + ov) for i in range(n)]


def k_revolve(prof, n=96):
    pts, faces = [], []
    m = len(prof)
    for i in range(n):
        a = 2 * math.pi * i / n
        for r, z in prof:
            pts.append([r * math.cos(a), r * math.sin(a), z])
    for i in range(n):
        j = (i + 1) % n
        for k in range(m - 1):
            a, b, c, d = i * m + k, i * m + k + 1, j * m + k, j * m + k + 1
            faces += [[a, c, b], [b, c, d]]
    return pts, faces


def k_mesh(a, lname, prof, look, n=96):
    pts, faces = k_revolve(prof, n)
    a.n += 1
    return a.A.mesh(a.path(lname) + f"/v{a.n}", pts, faces, look, double=True)


def k_frying_pan(A, name, pos, yaw_deg, floor_r=0.110, lip_h=0.045, top_r=0.135, wall=0.003, base_t=0.004, handle_len=0.20,
                 handle_dir=0.0, mass=1.4, mu=0.35, n_wall=40, handle_low=False, fixed=False):
    """Flat-bottom frying pan: floor disc (top at z = base_t), flared wall up to lip_h, a straight handle along handle_dir
    (rad, in the pan frame)."""
    a = Asset(A, name, pos, yaw_deg, fixed=fixed)
    a.link("base_link", mass)
    P = a.pmat("pan", mu, mu, combine="min")
    PAN_OUT = a.look("pan_out", (0.30, 0.30, 0.32), 0.9, 0.35); NONSTICK = a.look("nonstick", (0.045, 0.045, 0.05), 0.2, 0.35)
    HANDLE = a.look("handle", (0.03, 0.03, 0.03), 0.0, 0.6)
    a.collider("base_link", [[floor_r * math.cos(t), floor_r * math.sin(t), z] for t in np.linspace(0, 2 * math.pi, 64, endpoint=False) for z in (0.0, base_t)], P)
    for pts in k_ring(n_wall, floor_r - 0.001, floor_r - 0.001 + wall, 0.0, top_r, top_r + wall, lip_h):
        a.collider("base_link", pts, P)
    c, s = math.cos(handle_dir), math.sin(handle_dir)

    def hb(r0, r1, z0, z1, w):
        Q = []
        for r, z in ((r0, z0), (r1, z1)):
            for dw in (-w / 2, w / 2):
                for dz in (-0.009, 0.009):
                    Q.append([r * c - dw * s, r * s + dw * c, z + dz])
        return Q
    if handle_low:
        h1 = hb(top_r - 0.002, top_r + 0.06, lip_h - 0.018, lip_h - 0.012, 0.028)
        h2 = hb(top_r + 0.05, top_r + handle_len, lip_h - 0.010, lip_h + 0.018, 0.026)
    else:
        h1 = hb(top_r - 0.005, top_r + 0.06, lip_h - 0.006, lip_h + 0.004, 0.028)
        h2 = hb(top_r + 0.05, top_r + handle_len, lip_h + 0.002, lip_h + 0.030, 0.026)
    a.collider("base_link", h1, P); a.hull_visual("base_link", h1, PAN_OUT)
    a.collider("base_link", h2, P); a.hull_visual("base_link", h2, HANDLE)
    prof = [(0.0, 0.0), (floor_r - 0.004, 0.0), (floor_r, 0.002), (top_r + wall, lip_h - 0.002), (top_r + wall * 0.5, lip_h),
            (top_r, lip_h - 0.001), (floor_r - 0.001, base_t + 0.002), (floor_r - 0.005, base_t), (0.0, base_t)]
    k_mesh(a, "base_link", prof[:5], PAN_OUT)
    k_mesh(a, "base_link", prof[4:], NONSTICK)
    return a


def k_disc(A, name, pos, yaw_deg, D, t, bevel_bot, bevel_top, mass, mu, top_rgb, bot_rgb, side_rgb, n=64):
    """Thick disc: one convex hull with chamfered edges; origin at the base centre; the top and bottom faces look different."""
    a = Asset(A, name, pos, yaw_deg)
    a.link("base_link", mass)
    P = a.pmat("disc", mu, mu, combine="min")
    R_ = D / 2
    prof = [(R_ - bevel_bot, 0.0), (R_, bevel_bot), (R_, t - bevel_top), (R_ - bevel_top, t)]
    a.collider("base_link", [[r * math.cos(q), r * math.sin(q), z] for q in np.linspace(0, 2 * math.pi, n, endpoint=False) for r, z in prof], P)
    for nm, pr, rgb in (("top", [(0.0, t), (R_ - bevel_top, t)], top_rgb),
                        ("rim", [(R_ - bevel_top, t), (R_, t - bevel_top), (R_, bevel_bot), (R_ - bevel_bot, 0.0)], side_rgb),
                        ("bottom", [(R_ - bevel_bot, 0.0), (0.0, 0.0)], bot_rgb)):
        k_mesh(a, "base_link", pr, a.look(nm, rgb, 0.0, 0.75), n=n)
    return a


def k_box_body(A, name, pos, yaw_deg, size, mass, mu, rgb, rough=0.7, fixed=False, round_mm=0.0):
    """Rigid box (origin at the base centre), optionally chamfered."""
    a = Asset(A, name, pos, yaw_deg, fixed=fixed)
    a.link("base_link", mass)
    P = a.pmat("box", mu, mu, combine="min")
    sx, sy, sz = size; rr = round_mm / 1000.0
    if rr > 0:
        Q = []
        for x in (-sx / 2, sx / 2):
            for y in (-sy / 2, sy / 2):
                for z in (0.0, sz):
                    for dx, dy, dz in ((rr, 0, 0), (0, rr, 0), (0, 0, rr)):
                        Q.append([x - math.copysign(dx, x), y - math.copysign(dy, y), z - math.copysign(dz, z - sz / 2)])
    else:
        Q = [[x, y, z] for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (0.0, sz)]
    a.collider("base_link", Q, P); a.hull_visual("base_link", Q, a.look("c", rgb, 0.0, rough))
    return a


def k_deep_bowl(A, name, pos, yaw_deg, r_in, depth, wall, base_t, mass, mu, rgb_out, rgb_in, n=40, flare=0.0, fixed=False):
    """Deep round bowl: base disc (inner floor at z = base_t), n wall staves up to base_t + depth (top radius r_in + flare)."""
    a = Asset(A, name, pos, yaw_deg, fixed=fixed)
    a.link("base_link", mass)
    P = a.pmat("bowl", mu, mu, combine="min")
    a.collider("base_link", [[(r_in + wall) * math.cos(q), (r_in + wall) * math.sin(q), z] for q in np.linspace(0, 2 * math.pi, 48, endpoint=False) for z in (0.0, base_t)], P)
    # The wall is a compliant contact. As a rigid one, a 4 g piece pressed by the arm against the 5 kg bowl sank into it (the
    # solver does not converge between such masses) and came out through the 6 mm wall at a push of 25 N.
    from pxr import PhysxSchema
    P = a.pmat("wall", mu, mu, combine="min"); px = PhysxSchema.PhysxMaterialAPI(P.GetPrim())
    px.CreateCompliantContactStiffnessAttr(WALL_K[0]); px.CreateCompliantContactDampingAttr(WALL_K[1])
    Hh = base_t + depth
    for pts in k_ring(n, r_in, r_in + wall, base_t - 0.001, r_in + flare, r_in + flare + wall, Hh):
        a.collider("base_link", pts, P)
    k_mesh(a, "base_link", [(0.0, 0.0), (r_in + wall - 0.004, 0.0), (r_in + wall, 0.004), (r_in + flare + wall, Hh - 0.002), (r_in + flare + wall * 0.5, Hh)],
           a.look("bowl_out", rgb_out, 0.0, 0.35))
    k_mesh(a, "base_link", [(r_in + flare + wall * 0.5, Hh), (r_in + flare, Hh - 0.002), (r_in, base_t + 0.004), (r_in - 0.004, base_t), (0.0, base_t)],
           a.look("bowl_in", rgb_in, 0.0, 0.3))
    return a


def k_bowl_lid(A, name, pos, yaw_deg, r_disc, t_disc, r_lip_in, r_lip_out, h_lip, r_knob, h_knob, mass, mu, rgb, n=24, taper=0.0):
    """Flat lid with a centred knob and an inner lip ring underneath (origin = the centre of the disc's underside)."""
    a = Asset(A, name, pos, yaw_deg)
    a.link("base_link", mass)
    P = a.pmat("lid", mu, mu, combine="min")
    a.collider("base_link", [[r_disc * math.cos(q), r_disc * math.sin(q), z] for q in np.linspace(0, 2 * math.pi, 48, endpoint=False) for z in (0.0, t_disc)], P)
    for pts in k_ring(n, r_lip_in - taper, r_lip_out - taper, -h_lip, r_lip_in, r_lip_out, 0.001):
        a.collider("base_link", pts, P)
    a.collider("base_link", [[r_knob * math.cos(q), r_knob * math.sin(q), z] for q in np.linspace(0, 2 * math.pi, 24, endpoint=False) for z in (t_disc - 0.001, t_disc + h_knob)], P)
    prof = [(0.0, -0.0005), (r_lip_in, -0.0005), (r_lip_in - taper, -h_lip), (r_lip_out - taper, -h_lip), (r_lip_out, 0.0), (r_disc, 0.0),
            (r_disc, t_disc), (r_knob, t_disc), (r_knob, t_disc + h_knob), (0.0, t_disc + h_knob)]
    k_mesh(a, "base_link", prof, a.look("c", rgb, 0.0, 0.4))
    return a


# ------------------------------------------------------------------------------------------------ the scene
def _island_top(A, x, y):
    """The top of the house's kitchen island under (x, y): the highest bound of a countertop object there (BEHAVIOR-1K
    countertops are flat slabs). None if no countertop of plausible height covers the point."""
    from pxr import Usd, UsdGeom
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    best = None
    for prim in A.stage.Traverse():
        p = str(prim.GetPath())
        if not p.startswith("/World/scene_") or p.count("/") != 3 or "countertop" not in prim.GetName():
            continue
        r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        lo, hi = r.GetMin(), r.GetMax()
        if lo[0] - 0.01 <= x <= hi[0] + 0.01 and lo[1] - 0.01 <= y <= hi[1] + 0.01 and 0.80 <= hi[2] <= 0.95:
            best = float(hi[2]) if best is None else max(best, float(hi[2]))
    return best


def _box_pts(size, round_mm, centred=True):
    sx, sy, sz = size; rr = round_mm / 1000.0
    z0, z1 = (-sz / 2, sz / 2) if centred else (0.0, sz)
    zc = (z0 + z1) / 2
    Q = []
    for x in (-sx / 2, sx / 2):
        for y in (-sy / 2, sy / 2):
            for z in (z0, z1):
                for dx, dy, dz in ((rr, 0, 0), (0, rr, 0), (0, 0, rr)):
                    Q.append([x - math.copysign(dx, x), y - math.copysign(dy, y), z - math.copysign(dz, z - zc)])
    return np.array(Q)


def _salad(A, spec, z_floor):
    """The 48 salad pieces: rigid chamfered boxes (one convex hull each), their body origin at their centre. A declared
    solver setting: max depenetration velocity 0.3 m/s (a piece pinched between the tool and its neighbours is squeezed
    out, not shot out of the bowl). They do not ask for contact reports (a pair is reported when either body asks: what
    touches the bowl, the lid, the robot or a tool is still seen; piece-piece and piece-house pairs are not)."""
    from pxr import UsdGeom, UsdPhysics, PhysxSchema
    root = ROOT + "/Salad"
    A.xform(root, (0.0, 0.0, 0.0), 0.0)
    pm = A.pmat("salad_skin", PIECE["red"]["mu"], PIECE["red"]["mu"], "min")
    looks = {c: A.mat(f"Salad_{c}", d["rgb"], 0.55, 0.0) for c, d in PIECE.items()}
    bx, by = spec["bowl"]["xy"]
    for pc in spec["pieces"]:
        d = PIECE[pc["colour"]]; ox, oy, oz = pc["off"]
        path = f"{root}/{pc['name']}"
        x = A.xform(path, (bx + ox, by + oy, z_floor + 0.002 + oz + d["size"][2] / 2), float(pc["yaw_deg"]))
        prim = x.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(float(d["mass"]))
        rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        rb.CreateSolverPositionIterationCountAttr(32); rb.CreateSolverVelocityIterationCountAttr(8)
        rb.CreateSleepThresholdAttr(0.0); rb.CreateMaxDepenetrationVelocityAttr(0.3)
        Q = _box_pts(d["size"], d["round_mm"])
        c = A.hull(path + "/c", Q, None)
        A.make_collider(c, pm, .0012)
        UsdGeom.Imageable(c).CreatePurposeAttr("guide")
        A.hull(path + "/v", Q, looks[pc["colour"]])


def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    ped = A.mat("PedestalGrey", (.40, .42, .44), .45, .4)
    A.box(ROOT + "/Pedestal/Body", (bx, by, bz / 2), (0.24, 0.24, bz), ped, .004)
    A.collider_box(ROOT + "/Pedestal/Col", (bx, by, bz / 2), (0.24, 0.24, bz), A.pmat("pedestal", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    B, L, N = spec["bowl"], spec["lid"], spec["nudger"]
    try:
        top = _island_top(A, B["xy"][0], B["xy"][1])
    except Exception as e:                                       # noqa: BLE001
        top = None; GEOM["island_error"] = str(e)[:200]
    isl = top if top is not None and abs(top - spec["island_top_z"]) < 0.03 else spec["island_top_z"]
    GEOM["island_top_z"] = round(isl, 5); GEOM["island_measured_z"] = None if top is None else round(top, 5)
    info["geom"] = dict(GEOM)
    zb = isl + 0.0005
    k_deep_bowl(A, "Bowl", (B["xy"][0], B["xy"][1], zb), 0.0, r_in=B["r_in"], depth=B["depth"], wall=B["wall"], base_t=B["base_t"],
                mass=B["mass"], mu=B["mu"], rgb_out=(0.16, 0.30, 0.52), rgb_in=(0.93, 0.92, 0.88), n=48, flare=0.0)
    k_bowl_lid(A, "Lid", (L["xy"][0], L["xy"][1], isl + L["h_lip"] + 0.0005), 0.0, r_disc=L["r_disc"], t_disc=L["t_disc"],
               r_lip_in=L["r_lip_in"], r_lip_out=L["r_lip_out"], h_lip=L["h_lip"], r_knob=L["r_knob"], h_knob=L["h_knob"],
               mass=L["mass"], mu=L["mu"], rgb=(0.16, 0.30, 0.52), taper=L["taper"])
    _salad(A, spec, zb + B["base_t"])
    # the declared disturbance: a padded block, gravity disabled, parked below the house until it acts
    k_box_body(A, "Nudger", tuple(N["park"]), 0.0, tuple(N["size"]), N["mass"], N["mu"], (0.85, 0.55, 0.20), rough=0.9, round_mm=6.0)
    from pxr import PhysxSchema
    PhysxSchema.PhysxRigidBodyAPI.Apply(A.stage.GetPrimAtPath(PARTS["nudger"])).CreateDisableGravityAttr(True)
    return info


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Salad/" in p: return "salad"
    if "/Pedestal" in p: return "pedestal"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


_RT = {}                                    # this episode's runtime state (one Env per process)


def _rt(env):
    if _RT.get("env") is not env:
        _RT.clear()
        sp = env.spec
        _RT.update(env=env, names=[p["name"] for p in sp["pieces"]], red=np.array([p["colour"] == "red" for p in sp["pieces"]]),
                   view=None, prev=None, left={}, bump=dict(sp.get("bump") or {}), phase="idle", t_touch=None, p0=None, u=None,
                   d=0.0, t_phase=0.0, bowl0=None, rows=0, xyz=None)
    return _RT


def _make_view(env, paths):
    """Poses of the salad pieces (not parts: 48 of them would swell every trace row): one batched rigid-body view, or one
    view per piece if the batched one is not available."""
    try:
        from isaacsim.core.prims import RigidPrim
        try:
            v = RigidPrim(paths, name="salad_view", reset_xform_properties=False)
        except TypeError:
            v = RigidPrim(paths, name="salad_view")
        v = env.world.scene.add(v)
        p = np.asarray(v.get_world_poses()[0], float)
        if p.shape == (len(paths), 3):
            return ("batch", v)
    except Exception:                                            # noqa: BLE001
        pass
    from isaacsim.core.prims import SingleRigidPrim
    vs = []
    for i, p in enumerate(paths):
        try:
            r = SingleRigidPrim(prim_path=p, name=f"salad_{i}", reset_xform_properties=False)
        except TypeError:
            r = SingleRigidPrim(prim_path=p, name=f"salad_{i}")
        vs.append(env.world.scene.add(r))
    return ("single", vs)


def piece_xyz(env):
    """(48, 3) centres of the salad pieces, in the order of spec['pieces']."""
    R = _rt(env)
    if R["view"] is None:
        R["view"] = _make_view(env, [ROOT + "/Salad/" + n for n in R["names"]])
    kind, v = R["view"]
    if kind == "batch":
        return np.asarray(v.get_world_poses()[0], float).reshape(-1, 3)
    return np.array([np.asarray(x.get_world_pose()[0], float) for x in v])


def mix_index(P, red, k=6):
    """M: for every piece, the fraction of its k nearest pieces (3D, centre to centre) of the other colour; the mean."""
    P = np.asarray(P, float); red = np.asarray(red, bool)
    D = np.linalg.norm(P[:, None, :] - P[None, :, :], axis=-1); np.fill_diagonal(D, 9.0)
    nn = np.argsort(D, axis=1)[:, :k]
    return float(np.mean(red[nn] != red[:, None]))


def _robotish(k):
    return "tool:" in k or "robot:" in k


def _tool_out(env, bp, B):
    t = np.asarray(env.tcp(), float)
    rim = bp[2] + B["base_t"] + B["depth"]
    return float(t[2]) > rim + 0.01 or math.hypot(float(t[0] - bp[0]), float(t[1] - bp[1])) > B["r_in"] + 0.03


def _drive(nud, v):
    nud.set_linear_velocity(np.asarray(v, float)); nud.set_angular_velocity(np.zeros(3))


def _bump_tick(env, R, t, bp):
    """The declared disturbance, advanced once per trace row (30 Hz)."""
    b = R["bump"]
    if not b or R["phase"] == "done":
        return
    keys = [set(k.split("|")) for k in env.contact_tick]
    if R["t_touch"] is None:
        if any("salad" in k and any(_robotish(n) for n in k) for k in keys):
            R["t_touch"] = t
            env.event("tool_first_touches_salad")
        return
    B = env.spec["bowl"]; N = env.spec["nudger"]; nud = env.parts["nudger"]
    bowl_robot = any("bowl" in k and any(_robotish(n) for n in k) for k in keys)
    if R["phase"] == "idle":
        if t < R["t_touch"] + float(b["delay_s"]) or bowl_robot or not _tool_out(env, bp, B):
            return
        a = float(b["angle"]); u = np.array([math.cos(a), math.sin(a), 0.0])
        start = bp - u * (B["r_in"] + B["wall"] + N["clear"] + N["size"][0] / 2)
        start[2] = bp[2] + 0.0015
        nud.set_world_pose(position=start, orientation=np.array([math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)]))
        _drive(nud, u * N["speed"])
        R.update(phase="push", p0=start, u=u, d=0.0, t_phase=t, bowl0=bp[:2].copy())
        env.event("bump_start", label="declared disturbance: a padded block pushes the bowl along the island",
                  bowl_xy=[round(float(bp[0]), 4), round(float(bp[1]), 4)])
        return
    p = np.asarray(nud.get_world_pose()[0], float)
    R["d"] = float(np.dot(p - R["p0"], R["u"]))
    if R["phase"] == "push":
        if bowl_robot:
            env.event("bump_blocked", label="declared disturbance stops: the bowl met the robot or its tool",
                      bowl_xy=[round(float(bp[0]), 4), round(float(bp[1]), 4)])
            R.update(phase="back", t_phase=t); _drive(nud, -R["u"] * N["speed"]); return
        if R["d"] >= N["clear"] + float(b["dist"]) or t - R["t_phase"] > (N["clear"] + float(b["dist"])) / N["speed"] + 4.0:
            R.update(phase="back", t_phase=t); _drive(nud, -R["u"] * N["speed"]); return
        _drive(nud, R["u"] * N["speed"])
        return
    if R["phase"] == "back":
        if R["d"] <= 0.0 or t - R["t_phase"] > 8.0:
            nud.set_world_pose(position=np.asarray(N["park"], float), orientation=np.array([1.0, 0.0, 0.0, 0.0]))
            _drive(nud, np.zeros(3))
            R["phase"] = "done"
            env.event("bump_end", bowl_xy=[round(float(bp[0]), 4), round(float(bp[1]), 4)],
                      pushed_mm=round(1000 * float(np.linalg.norm(bp[:2] - R["bowl0"])), 1))
            return
        _drive(nud, -R["u"] * N["speed"])


def extra_state(env):
    """Per trace row: the salad (mixing index M, pieces in the bowl, the fastest piece, pieces that ever left the bowl's
    footprint; every 3rd row the pieces' centres in mm, in spec['pieces'] order) and the bump's phase; the measured island
    height in the first rows."""
    R = _rt(env); sp = env.spec; B = sp["bowl"]
    t = float(env.world.current_time)
    bp = np.asarray(env.parts["bowl"].get_world_pose()[0], float)
    out = {}
    try:
        P = piece_xyz(env)
        floor = bp[2] + B["base_t"]; rim = floor + B["depth"]
        r = np.hypot(P[:, 0] - bp[0], P[:, 1] - bp[1])
        inside = (r <= B["r_in"] + 0.003) & (P[:, 2] >= floor - 0.003) & (P[:, 2] <= rim)
        for i in np.nonzero(r > B["r_in"] + B["wall"] + 0.010)[0]:
            R["left"].setdefault(R["names"][i], round(t, 3))
        vmax = 0.0
        if R["prev"] is not None and t > R["prev"][0]:
            vmax = float(np.max(np.linalg.norm(P - R["prev"][1], axis=1))) / (t - R["prev"][0])
        R["prev"] = (t, P.copy())
        s = {"M": round(mix_index(P, R["red"]), 4), "n_in": int(inside.sum()), "vmax": round(vmax, 4), "left": dict(R["left"])}
        if R["rows"] % 3 == 0:
            s["xyz_mm"] = np.round(P * 1000.0).astype(int).tolist()
        out["salad"] = s
    except Exception as e:                                       # noqa: BLE001
        if "err" not in R:
            R["err"] = str(e)[:300]
            env.event("salad_read_error", error=R["err"])
    try:
        _bump_tick(env, R, t, bp)
    except Exception as e:                                       # noqa: BLE001
        if "bump_err" not in R:
            R["bump_err"] = str(e)[:300]
            env.event("bump_error", error=R["bump_err"])
    out["bump"] = R["phase"]
    R["rows"] += 1
    if len(getattr(env, "trace", [])) < 3:
        out["geom"] = dict(GEOM)
    return out


def privileged_observation(env):
    sp = env.spec; B, L = sp["bowl"], sp["lid"]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    bw = env.part_state("bowl"); ld = env.part_state("lid")
    objs = {"bowl": {"pos": rnd(bw["pos"]), "quat_wxyz": rnd(bw["quat_wxyz"]), "note": "origin = the centre of its base (a free body)"},
            "lid": {"pos": rnd(ld["pos"]), "quat_wxyz": rnd(ld["quat_wxyz"]), "note": "origin = the centre of the disc's underside"}}
    R = _rt(env)
    try:
        for n, p in zip(R["names"], piece_xyz(env)):
            objs[n] = {"pos": rnd(p)}
    except Exception as e:                                       # noqa: BLE001
        objs["salad_error"] = str(e)[:200]
    z0 = float(bw["pos"][2]); isl = GEOM.get("island_top_z", sp["island_top_z"])
    lz = float(ld["pos"][2])
    return {"objects": objs,
            "fixtures": {"bowl": {"centre_xy": list(B["xy"]), "inner_radius_m": B["r_in"], "inner_floor_z": round(z0 + B["base_t"], 4),
                                  "rim_top_z": round(z0 + B["base_t"] + B["depth"], 4), "wall_m": B["wall"], "mass_kg": B["mass"],
                                  "note": "straight inner wall; a free body standing on the island (its current pose is in objects)"},
                         "island_top_z": round(isl, 4),
                         "lid": {"centre_xy": list(L["xy"]), "disc_radius_m": L["r_disc"], "disc_thickness_m": L["t_disc"],
                                 "lip_outer_radius_m": L["r_lip_out"], "lip_outer_radius_at_bottom_m": round(L["r_lip_out"] - L["taper"], 3),
                                 "lip_height_m": L["h_lip"], "knob_radius_m": L["r_knob"], "knob_height_m": L["h_knob"], "mass_kg": L["mass"],
                                 "knob_top_z": round(lz + L["t_disc"] + L["h_knob"], 4),
                                 "note": "the pose of 'lid' is the centre of the disc's underside; the lip ring hangs 8 mm below it"},
                         "pieces": {c: {"n": N_EACH, "size_m": d["size"], "mass_kg": d["mass"]} for c, d in PIECE.items()},
                         "mix_required": sp["mix_required"],
                         "workspace": sp["workspace"], "robot_base_xyz": sp["robot_base"], "robot_faces": "-y",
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    bx, by = BOWL_XY; isl = spec["island_top_z"]
    floor = isl + BOWL["base_t"]; rim = floor + BOWL["depth"]
    return {                                                     # their poses are reported: aimed at the nominal place, not the seed's
        "overview": MAIN_CAM,
        "bowl": ((bx + 0.55, by + 0.40, isl + 0.55), (bx, by, isl + 0.10), 26.0),
        "into_bowl": ((bx, by - 0.15, rim + 0.60), (bx, by, floor), 26.0),
    }
