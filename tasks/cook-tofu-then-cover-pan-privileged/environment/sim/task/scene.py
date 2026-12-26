"""Scene module of the RoboDIY Exam task cook-tofu-then-cover-pan (OmniGibson: a BEHAVIOR-1K restaurant kitchen): tofu
dinner. Oil the frying pan on the stove, put the block of silken tofu from the cutting board into the pan without crushing
it, cut it in the pan into three equal pieces, and finally cover the pan with its lid (it lies on the prep table next to
the board). The kitchen is busy: a cook may bump the pan.

Coordinates: metres, Z up, the house's frame (restaurant_asian; only its kitchen is loaded). The arm stands on its
pedestal in the aisle between the six-burner range (on its left, +y) and the steel prep table (on its right, -y), facing
+x. On the front-middle burner: the task's own frying pan (a flat cooking floor 220 mm across, a 45 mm flared wall to
270 mm, the handle toward -x; 1.4 kg; a free body). On the prep table: the task's own cutting board (320 x 220 x 18 mm)
with a silken tofu block on it (120 x 55 x 30 mm, 200 g), and the pan's lid (a disc 290 mm across with a knob and a
tapered lip ring that sits inside the pan's rim; 0.70 kg). The tool station stands on the floor 0.71 m ahead of the robot.
Declared models (tofu = 12 bonded slices, crush, cut, oil): see the kitchen models below. Declared disturbance: a padded
block (0.12 x 0.08 x 0.07 m, 60 kg, gravity disabled) parked below the house; 2-8 s (hidden) after the whole tofu first
rests in the pan (nothing of the robot touching the pan or the tofu), at the first trace row at which the TCP is away from
the pan (more than 0.30 m sideways or 0.25 m above its rim) and nothing of the robot touches it, the block appears 30 mm
clear of the pan's rim on its +x side and is driven by velocity (5 cm/s, re-set every row) toward -x (+-25 deg, hidden)
until it has pushed the pan 30-50 mm (hidden), then withdraws and is parked; it stops if the pan meets the robot or its
tool. Once; only through contact. Events tofu_rests_in_pan, bump_start / bump_blocked / bump_end; every row carries its
phase. Hidden: the tofu's wetness and crush strength, the bump. Dynamic parts: the pan, the board, the lid and the block
(gravity disabled: declared); the tofu's slices are bodies too (their state is in the trace rows).
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "cook-tofu-then-cover-pan"
TITLE = "Tofu dinner"
GOAL = ("Oil the frying pan on the stove, put the block of silken tofu from the cutting board into the pan without "
        "crushing it, cut it in the pan into three equal pieces, and finally cover the pan with its lid (it lies on the prep "
        "table next to the board). The kitchen is busy: a cook may bump the pan.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K restaurant kitchen (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · tofu, oil, cut and the bump are declared models"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The tofu's wetness and strength, and the bump, are not reported."
BASE = [3.61, 16.66, 0.86]
HEADING = 0.0
DT_PHYS = 1.0 / 240.0
TABLE_Z = 0.8715                     # the prep table's top
STOVE_GRATE_Z = 0.9031               # the pan's base on the front-middle burner's grate
PAN_XY = (3.61, 17.40)
BOARD_XY = (3.55, 15.98)
LID_XY = (3.905, 15.975)
STATION_XY = (4.32, 16.64)
PAN = dict(floor_r=0.110, lip_h=0.045, top_r=0.135, wall=0.003, base_t=0.004, mass=1.4, mu=0.35)
BOARD = dict(size=[0.32, 0.22, 0.018], mass=1.2, mu=0.6)
LID = dict(r_disc=0.145, t_disc=0.005, r_lip_in=0.122, r_lip_out=0.128, h_lip=0.010, taper=0.008, r_knob=0.016, h_knob=0.035,
           mass=0.70, mu=0.5)
BUMPER = dict(size=[0.12, 0.08, 0.07], mass=60.0, mu=0.6, speed=0.05, clear=0.030, park=[3.0, 14.4, -2.5])
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((2.30, 15.40, 2.00), (3.70, 16.70, 0.90), 22.0)
PIP_OFF = (0.20, -0.22, 0.18)
PIP_FOCAL = 32.0
PARTS = {"pan": ROOT + "/Pan/base_link", "board": ROOT + "/Board/base_link", "lid": ROOT + "/Lid/base_link",
         "bumper": ROOT + "/Bumper/base_link"}
SEALABLE = {"pan": False, "board": False, "lid": False, "bumper": False}
DECLARED_JOINTS = [ROOT + "/TofuBonds"]
IK_SMOOTH = True


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the pan's place on the burner (+-15 mm, +-10 mm), the board's on the table (+-30 mm,
    +-12 mm), the tofu's on the board (+-30 mm, +-20 mm) and its turn (+-15 deg). Hidden: the tofu's wetness (friction) and
    crush strength (a wetter block is weaker; every block has a grip window, no single grip works on all); the bump (its
    delay after the tofu first rests in the pan, 2-8 s; its direction, -x +-25 deg; its distance, 30-50 mm). Varies: the
    lid's place on the table (+-12 mm, +-8 mm)."""
    rng = np.random.default_rng(2700 + int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    px, py = PAN_XY[0] + U(-0.015, 0.015), PAN_XY[1] + U(-0.010, 0.010)
    bx, by = BOARD_XY[0] + U(-0.03, 0.03), BOARD_XY[1] + U(-0.012, 0.012)
    tx, ty, tyaw = bx + U(-0.03, 0.03), by + U(-0.02, 0.02), 90.0 + U(-15.0, 15.0)   # it lies along y
    lx, ly = LID_XY[0] + U(-0.012, 0.012), LID_XY[1] + U(-0.008, 0.008)
    mu = U(0.12, 0.26)
    sigma = 17000.0 - (mu - 0.12) / 0.14 * 8700.0 + U(-300.0, 300.0)
    bump = {"delay_s": round(U(2.0, 8.0), 2), "angle": round(math.pi + U(-0.44, 0.44), 4), "dist": round(U(0.030, 0.050), 4)}
    W = {"x": [3.05, 4.45], "y": [15.65, 17.65], "z": [0.875, 1.60]}
    board_top = TABLE_Z + 0.0005 + BOARD["size"][2]
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m",
        "robot_base": list(BASE), "robot_base_quat_wxyz": [1.0, 0.0, 0.0, 0.0],                 # facing +x
        "pan": {"xy": [round(px, 4), round(py, 4)], "z": STOVE_GRATE_Z + 0.001, **PAN},
        "board": {"xy": [round(bx, 4), round(by, 4)], "z": TABLE_Z + 0.0005, **BOARD},
        "tofu": {"xy": [round(tx, 4), round(ty, 4)], "z": board_top + 0.0004, "yaw_deg": round(tyaw, 2),
                 "size": [0.120, 0.055, 0.030], "mass": 0.200, "mu": round(mu, 4), "crush_pa": round(sigma, 1)},
        "lid": {"xy": [round(lx, 4), round(ly, 4)], "z": TABLE_Z + LID["h_lip"] + 0.0005, **LID},
        "bump": bump, "bumper": dict(BUMPER),
        "oil_required": 0.90, "cuts_required": [3, 7],
        "workspace": W,
        "station": {"center_xy": list(STATION_XY), "top_z": BASE[2] + 0.22, "opening": [0.25, 0.20], "depth": 0.34},
        "clear_top_z": STOVE_GRATE_Z + 0.10,
        "hidden": ["tofu.mu", "tofu.crush_pa", "bump.delay_s", "bump.angle", "bump.dist"],
    }


def workspace(spec):
    return spec["workspace"]


def OG_SCENE(spec):
    return {"scene_model": "restaurant_asian", "load_room_instances": ["kitchen_0"]}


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


# ------------------------------------------------------------------------------------------------ tofu and oil models
# The declared kitchen models shared by the tofu tasks (documented in the card, the instruction and the README; every
# event is logged):
#  - TOFU: one silken tofu block = 12 rigid 10 mm slices (10 x 55 x 30 mm each) bonded by declared fixed joints (the
#    block's discretisation). The slices are not parts: their centres (mm) and tilts are in the trace rows (extra_state).
#    Its friction (wetness) and crush strength are the scene's.
#  - CRUSH: the block crumbles where the contact pressure of the robot or a tool on it stays above its crush strength for
#    >= 0.2 s (6 trace rows). Pressure = the normal force of one tool body on one side of the block (summed over the
#    slices it touches) / the area of the faces it touches on that side (the touched slices' faces: a long side
#    10 mm x 30 mm per slice, the top 10 x 55 mm per slice, an end 55 x 30 mm). A crushed piece loses its bonds. A slice falling faster than 0.55 m/s crumbles too.
#  - CUT: a printed edge (the contact points of a printed tool on the tops of a slice and its two neighbours together
#    narrower than 3 mm along the block, square to an edge that may lie up to 2 deg from square across the block)
#    pressing >= 1 N down on the top across >= 40 mm of its 55 mm width cuts the block at the slice boundary nearest to
#    the edge: that bond is disabled, and until the tool is lifted 10 mm clear of the block, its contacts with the two
#    slices beside the cut do not count toward crushing (the blade passes through the cut).
#  - OIL: the tool station oils the TPU95A surfaces of a printed tool (TPU stands in for a silicone brush). Oil is
#    deposited on the pan's cooking floor where such a surface touches it (contact points touching it, within
#    3 mm of the floor and 100 mm of the pan's axis): the hull of the touching points (+3 mm) is marked oiled on a 4 mm
#    grid; 12 mm tiles of oil sheen, just above the floor, show where all of their cells are oiled.
N_SLAB, SLAB_W, TOFU_W, TOFU_H, TOFU_MASS = 12, 0.010, 0.055, 0.030, 0.200
COVER_R, OIL_CELL, OIL_TILE = 0.100, 0.004, 0.012
_g = np.arange(-COVER_R, COVER_R + 1e-9, OIL_CELL)
OIL_G = np.array([[x, y] for x in _g for y in _g if x * x + y * y <= COVER_R * COVER_R])
_t = np.arange(-COVER_R, COVER_R + 1e-9, OIL_TILE)
OIL_TILES = [(float(x), float(y)) for x in _t for y in _t if x * x + y * y <= (COVER_R + 0.004) ** 2]
FAST_CONTACTS = True


def tofu_slab_path(i):
    return f"{ROOT}/Tofu/slab_{i}"


def add_tofu(A, spec):
    """The block: 12 slices along its local x, each a rigid body (origin at its centre) with the block's friction
    (combine min, so the tofu's own wetness decides every contact). No contact reports of their own (what touches them is
    reported by the robot, the tools, the board and the pan)."""
    from pxr import UsdGeom, UsdPhysics, PhysxSchema
    T = spec["tofu"]
    A.xform(ROOT + "/Tofu", (0.0, 0.0, 0.0), 0.0)
    pm = A.pmat("tofu_skin", T["mu"], T["mu"], "min")
    look = A.mat("Tofu", (0.96, 0.94, 0.86), 0.45, 0.0)
    A.mat("TofuCrumbled", (0.78, 0.70, 0.46), 0.9, 0.0)
    c, s = math.cos(math.radians(T["yaw_deg"])), math.sin(math.radians(T["yaw_deg"]))
    Q = np.array([[x, y, z] for x in (-SLAB_W / 2, SLAB_W / 2) for y in (-TOFU_W / 2, TOFU_W / 2) for z in (-TOFU_H / 2, TOFU_H / 2)])
    for i in range(N_SLAB):
        d = (i - (N_SLAB - 1) / 2) * SLAB_W
        x = A.xform(tofu_slab_path(i), (T["xy"][0] + c * d, T["xy"][1] + s * d, T["z"] + TOFU_H / 2), float(T["yaw_deg"]))
        prim = x.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(TOFU_MASS / N_SLAB)
        rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        rb.CreateSolverPositionIterationCountAttr(32); rb.CreateSolverVelocityIterationCountAttr(8)
        rb.CreateSleepThresholdAttr(0.0); rb.CreateMaxDepenetrationVelocityAttr(0.3)
        col = A.hull(tofu_slab_path(i) + "/c", Q, None)
        A.make_collider(col, pm, .0012)
        UsdGeom.Imageable(col).CreatePurposeAttr("guide")
        A.hull(tofu_slab_path(i) + "/v", Q, look)


def tofu_bonds(stage):
    """post_build: the declared bonds, fixed joints between neighbouring slices at their shared face (collisions between
    the two bodies of a bond are off while it holds)."""
    from pxr import UsdGeom, UsdPhysics, PhysxSchema, Gf, Sdf
    UsdGeom.Scope.Define(stage, ROOT + "/TofuBonds")
    out = []
    for i in range(N_SLAB - 1):
        j = UsdPhysics.FixedJoint.Define(stage, f"{ROOT}/TofuBonds/bond_{i}")
        j.CreateBody0Rel().SetTargets([Sdf.Path(tofu_slab_path(i))]); j.CreateBody1Rel().SetTargets([Sdf.Path(tofu_slab_path(i + 1))])
        j.CreateLocalPos0Attr(Gf.Vec3f(SLAB_W / 2, 0.0, 0.0)); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        j.CreateLocalPos1Attr(Gf.Vec3f(-SLAB_W / 2, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        j.CreateCollisionEnabledAttr(False); j.CreateJointEnabledAttr(True)
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
        out.append(str(j.GetPath()))
    return out


def add_oil_tiles(A, pan_link, base_t):
    """The oil's visual: thin golden tiles on the pan's cooking floor (children of the pan's body), hidden until oiled;
    0.2 to 0.6 mm above the opaque floor (z = base_t), or nobody could see them."""
    from pxr import UsdGeom
    look = A.mat("OilSheen", (0.80, 0.62, 0.18), 0.05, 0.0, opacity=0.55)
    for k, (x, y) in enumerate(OIL_TILES):
        p = f"{pan_link}/oil/t{k}"
        A.hull(p, box_pts([x - OIL_TILE / 2, y - OIL_TILE / 2, base_t + 0.0002], [x + OIL_TILE / 2, y + OIL_TILE / 2, base_t + 0.0006]), look)
        UsdGeom.Imageable(A.stage.GetPrimAtPath(p)).MakeInvisible()


def name_of_tofu(p):
    if "/Tofu/slab_" in p:
        return "tofu_" + p.split("/Tofu/slab_")[1].split("/")[0]
    return None


def on_contact_wants(n0, n1):
    a, b = ("tofu_" in n0) or ("tofu_" in n1), (n0 == "pan") or (n1 == "pan")
    r = n0.startswith(("tool:", "robot:")) or n1.startswith(("tool:", "robot:"))
    return r and (a or b)


def on_contact(env, n0, n1, pts, friction=None):
    """Keep the contact points of the last physics step for the pairs the models need (tofu-robot, pan-tool). It is called
    once per pair of colliders: both jaws, and all convex pieces of a tool, come under one name, so every call is kept."""
    st = getattr(env, "_kitchen_contacts", None)
    if st is None:
        st = env._kitchen_contacts = {}
    k = env.world.current_time_step_index
    if (n0, n1) not in st or st[(n0, n1)][0] != k:
        st[(n0, n1)] = (k, [])
    st[(n0, n1)][1].append(pts)


def _last_contacts(env):
    st = getattr(env, "_kitchen_contacts", None) or {}
    if not st:
        return []
    k = max(v[0] for v in st.values())
    out = [(a, b, pts) for (a, b), (kk, calls) in st.items() if kk == k for pts in calls]
    st.clear()
    return out


def _rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _san_tid(tid):
    return str(tid).replace("-", "m").replace(".", "p").replace("+", "P").replace(":", "_")


def tool_material(env, name):
    """The material of the printed tool behind contact name 'tool:<X>' (None for the stock fingers or unknown)."""
    x = name.split(":", 1)[1] if ":" in name else name
    for tid, par in (getattr(env, "printed", {}) or {}).items():
        if x in (str(tid), _san_tid(tid)) or (par.get("name") and x.endswith(str(par["name"]))):
            return str(par.get("material", ""))
    return None


class TofuView:
    """Poses of the slices: one batched rigid-body view (or one view per slice)."""

    def __init__(self, env):
        paths = [tofu_slab_path(i) for i in range(N_SLAB)]
        self.kind, self.v = None, None
        try:
            from isaacsim.core.prims import RigidPrim
            try:
                v = RigidPrim(paths, name="tofu_view", reset_xform_properties=False)
            except TypeError:
                v = RigidPrim(paths, name="tofu_view")
            v = env.world.scene.add(v)
            p, q = v.get_world_poses()
            if np.asarray(p).shape == (N_SLAB, 3):
                self.kind, self.v = "batch", v
        except Exception:                                        # noqa: BLE001
            self.kind = None
        if self.kind is None:
            from isaacsim.core.prims import SingleRigidPrim
            vs = []
            for i, p in enumerate(paths):
                try:
                    r = SingleRigidPrim(prim_path=p, name=f"tofu_{i}", reset_xform_properties=False)
                except TypeError:
                    r = SingleRigidPrim(prim_path=p, name=f"tofu_{i}")
                vs.append(env.world.scene.add(r))
            self.kind, self.v = "single", vs

    def poses(self):
        if self.kind == "batch":
            p, q = self.v.get_world_poses()
            return np.asarray(p, float).reshape(-1, 3), np.asarray(q, float).reshape(-1, 4)
        P, Q = [], []
        for x in self.v:
            p, q = x.get_world_pose(); P.append(np.asarray(p, float)); Q.append(np.asarray(q, float))
        return np.array(P), np.array(Q)


def tofu_state(env):
    """The kitchen models' state of this episode (one Env per process)."""
    T = getattr(env, "_tofu", None)
    if T is None:
        T = env._tofu = dict(view=None, bond=[True] * (N_SLAB - 1), crushed=False, cuts=[], over=[0] * N_SLAB, passing=set(),
                             oil=np.zeros(len(OIL_G), bool), tiles=set(), oil_cov=0.0, p_now=0.0, p_max=0.0, prev=None, rows=0,
                             crush_events=0)
    return T


def tofu_pieces(T):
    out, cur = [], [0]
    for b in range(N_SLAB - 1):
        if T["bond"][b]:
            cur.append(b + 1)
        else:
            out.append(cur); cur = [b + 1]
    out.append(cur)
    return out


def _set_bond(env, T, b, on):
    from pxr import UsdPhysics
    UsdPhysics.Joint(env.stage.GetPrimAtPath(f"{ROOT}/TofuBonds/bond_{b}")).GetJointEnabledAttr().Set(bool(on))
    T["bond"][b] = bool(on)


def _crumble(env, T, i, why, **kw):
    piece = next(p for p in tofu_pieces(T) if i in p)
    for b in range(min(piece), max(piece)):
        if T["bond"][b]:
            _set_bond(env, T, b, False)
    try:
        from pxr import UsdShade
        mat = UsdShade.Material(env.stage.GetPrimAtPath(ROOT + "/Looks/TofuCrumbled"))
        for j in piece:
            UsdShade.MaterialBindingAPI.Apply(env.stage.GetPrimAtPath(tofu_slab_path(j) + "/v")).Bind(mat)
    except Exception:                                            # noqa: BLE001
        pass
    T["crushed"] = True; T["crush_events"] += 1
    env.event("tofu_crushed", slab=int(i), piece=[int(j) for j in piece], reason=why, label="declared crush model", **kw)


def _ext2(P, axis):
    u, v = [k for k in range(3) if k != axis]
    return float(P[:, u].max() - P[:, u].min()), float(P[:, v].max() - P[:, v].min())


def _edge_width(W):
    """How wide a contact is along the block (m), measured square to an edge that lies up to 2 deg from square across it."""
    return min(float(np.ptp(W[:, 0] * math.cos(a) + W[:, 1] * math.sin(a))) for a in np.radians(np.arange(-2.0, 2.01, 0.5)))


def tofu_tick(env, spec):
    """Advance the declared tofu and oil models once per trace row (30 Hz); returns the row's record."""
    T = tofu_state(env)
    if T["view"] is None:
        T["view"] = TofuView(env)
    P, Q = T["view"].poses()
    t = float(env.world.current_time)
    sigma = float(spec["tofu"]["crush_pa"])
    contacts = _last_contacts(env)
    c_blk = P.mean(axis=0)
    edge_hits, acc = {}, {}
    over_now = [False] * N_SLAB
    pan_pts = []
    top_pts = {}                                                  # all points of a tool on the tops of the slices: (tool, slice) -> world points
    for a, b, pts in contacts:
        sl, tool = (a, b) if a.startswith("tofu_") else (b, a)
        if sl.startswith("tofu_") and tool.startswith("tool:"):
            i = int(sl.split("_")[1]); X = np.array([p for p, imp in pts], float).reshape(-1, 3)
            top_pts.setdefault((tool, i), []).extend(X[((X - P[i]) @ _rot(Q[i]))[:, 2] > TOFU_H / 2 - 0.002])
    for a, b, pts in contacts:
        if "pan" in (a, b):
            tool = b if a == "pan" else a
            if tool.startswith("tool:") and str(tool_material(env, tool) or "").upper().startswith("TPU"):
                pan_pts += [p for p, imp in pts]          # touching (within the contact offset) is enough
            continue
        sl = a if a.startswith("tofu_") else b
        tool = b if sl == a else a
        if not sl.startswith("tofu_") or not tool.startswith(("tool:", "robot:")):
            continue
        i = int(sl.split("_")[1])
        X = np.array([p for p, imp in pts], float); I = np.array([imp for p, imp in pts], float)
        F = float(np.linalg.norm(I, axis=1).sum()) / DT_PHYS
        if F <= 1e-4 or len(X) == 0:
            continue
        n = I.sum(axis=0); n = n / (np.linalg.norm(n) + 1e-12)
        R = _rot(Q[i]); loc = (X - P[i]) @ R
        on_top = abs(float(n[2])) > math.cos(math.radians(35)) and float(X[:, 2].mean()) > P[i][2]
        if (tool, i) in T["passing"]:
            continue
        if on_top and tool.startswith("tool:") and tool != "tool:T00" and \
                _edge_width((np.array([p for j in (i - 1, i, i + 1) for p in top_pts.get((tool, j), [])] or X) - P[i]) @ R) <= 0.003:
            bnd = i if float(loc[:, 0].mean()) >= 0.0 else i - 1
            if 0 <= bnd < N_SLAB - 1:
                L = min(float(loc[:, 1].max()), TOFU_W / 2) - max(float(loc[:, 1].min()), -TOFU_W / 2)
                h = edge_hits.setdefault(bnd, [0.0, 0.0, tool]); h[0] += F; h[1] = max(h[1], L)
            continue
        la = int(np.argmax(np.abs(n @ R)))                         # the face it presses on (slice axes: length, width, height)
        side = 1 if float((X.mean(axis=0) - c_blk) @ R[:, la]) >= 0.0 else -1
        Fn = abs(float((I @ R[:, la]).sum())) / DT_PHYS            # the normal force on that face (friction is not pressure)
        e = acc.setdefault((tool, la, side), [0.0, [], set()])
        e[0] += Fn; e[1].append(X); e[2].add(i)
    p_now = 0.0
    for (tool, la, side), (Fs, Xs, sls) in acc.items():
        k = len(sls)                                               # the touched face = the faces of the slices it touches
        area = max((TOFU_W * TOFU_H, k * SLAB_W * TOFU_H, k * SLAB_W * TOFU_W)[la], 0.015 * 0.015)
        pr = Fs / area
        p_now = max(p_now, pr)
        if pr > sigma:
            for i in sls:
                over_now[i] = True
    T["p_now"] = p_now; T["p_max"] = max(T["p_max"], p_now)
    for bnd, (F, L, tool) in edge_hits.items():
        if T["bond"][bnd] and F >= 1.0 and L >= 0.040:
            _set_bond(env, T, bnd, False)
            T["passing"] |= {(tool, bnd), (tool, bnd + 1)}
            T["cuts"].append(int(bnd))
            env.event("tofu_cut", boundary=int(bnd), after_slice=int(bnd), tool=tool, force_N=round(F, 2), label="declared cut model")
    if T["passing"]:                                              # the blade is lifted 10 mm clear of the block: it collides again
        try:
            tz = float(np.asarray(env.tcp(), float)[2]); top = float(P[:, 2].max()) + TOFU_H / 2
            cur = "tool:" + _san_tid(env.tool)
            if tz > top + 0.010 or not any(tl == cur for tl, _ in T["passing"]):
                T["passing"] = set()
        except Exception:                                        # noqa: BLE001
            T["passing"] = set()
    hit = None
    for i in range(N_SLAB):
        T["over"][i] = T["over"][i] + 1 if over_now[i] else 0
        if T["over"][i] >= 6 and hit is None:
            hit = i
    if hit is not None:
        _crumble(env, T, hit, "contact pressure above the crush strength", pressure_Pa=round(p_now, 1))
        T["over"] = [0] * N_SLAB
    if T["prev"] is not None and t > T["prev"][0]:
        vz = (P[:, 2] - T["prev"][1][:, 2]) / (t - T["prev"][0])
        if float(vz.min()) < -0.55:
            _crumble(env, T, int(np.argmin(vz)), "dropped (falling faster than 0.55 m/s)", vz=round(float(vz.min()), 3))
    vmax = 0.0
    if T["prev"] is not None and t > T["prev"][0]:
        vmax = float(np.max(np.linalg.norm(P - T["prev"][1], axis=1))) / (t - T["prev"][0])
    T["prev"] = (t, P.copy())
    if pan_pts:
        _oil(env, T, spec, np.array(pan_pts, float))
    if T["rows"] % 12 == 0:
        _oil_tiles(env, T)
    rec = {"oil": round(T["oil_cov"], 4), "bonds": [int(b) for b in T["bond"]], "crushed": int(T["crushed"]), "cuts": list(T["cuts"]),
           "p": round(p_now, 1), "vmax": round(vmax, 4)}
    if T["rows"] % 3 == 0:
        rec["xyz_mm"] = np.round(P * 1000.0).astype(int).tolist()
        rec["tilt_deg"] = [round(math.degrees(math.acos(max(-1.0, min(1.0, _rot(q)[2, 2])))), 1) for q in Q]
    T["rows"] += 1
    return rec


def _pan_frame(env):
    st = env.part_state("pan")
    return np.asarray(st["pos"], float), _rot(st["quat_wxyz"])


def _oil(env, T, spec, X):
    pp, R = _pan_frame(env)
    L = (X - pp) @ R
    zf = spec["pan"]["base_t"]
    ok = (np.abs(L[:, 2] - zf) < 0.003) & (np.hypot(L[:, 0], L[:, 1]) <= COVER_R + 0.003)
    L = L[ok][:, :2]
    if len(L) == 0:
        return
    inside = np.zeros(len(OIL_G), bool)
    if len(L) >= 3:
        try:
            from scipy.spatial import ConvexHull
            h = ConvexHull(L); V = L[h.vertices]
            inside = np.ones(len(OIL_G), bool)
            for k in range(len(V)):                                # inside every edge of the (counter-clockwise) hull
                a, b = V[k], V[(k + 1) % len(V)]
                inside &= ((b[0] - a[0]) * (OIL_G[:, 1] - a[1]) - (b[1] - a[1]) * (OIL_G[:, 0] - a[0])) >= -1e-9
        except Exception:                                        # noqa: BLE001
            inside = np.zeros(len(OIL_G), bool)
    for p in L:
        inside |= np.hypot(OIL_G[:, 0] - p[0], OIL_G[:, 1] - p[1]) < 0.003
    if (inside & ~T["oil"]).any():
        T["oil"] |= inside
        T["oil_cov"] = float(T["oil"].mean())


def _oil_tiles(env, T):
    if not T["oil"].any():
        return
    from pxr import UsdGeom
    pan_link = PARTS["pan"]
    for k, (x, y) in enumerate(OIL_TILES):
        if k in T["tiles"]:
            continue
        m = (np.abs(OIL_G[:, 0] - x) <= OIL_TILE / 2) & (np.abs(OIL_G[:, 1] - y) <= OIL_TILE / 2)
        if m.any() and T["oil"][m].all():
            T["tiles"].add(k)
            try:
                UsdGeom.Imageable(env.stage.GetPrimAtPath(f"{pan_link}/oil/t{k}")).MakeVisible()
            except Exception:                                    # noqa: BLE001
                pass


def tofu_privileged(env, T=None):
    """The slices' poses for the privileged observe()."""
    T = tofu_state(env)
    if T["view"] is None:
        T["view"] = TofuView(env)
    P, Q = T["view"].poses()
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    return {f"tofu_{i}": {"pos": rnd(P[i]), "quat_wxyz": rnd(Q[i])} for i in range(N_SLAB)}, tofu_pieces(T)


# ------------------------------------------------------------------------------------------------ the scene
def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    ped = A.mat("PedestalGrey", (.40, .42, .44), .45, .4)
    A.box(ROOT + "/Pedestal/Body", (bx, by, bz / 2), (0.24, 0.24, bz), ped, .004)
    A.collider_box(ROOT + "/Pedestal/Col", (bx, by, bz / 2), (0.24, 0.24, bz), A.pmat("pedestal", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    Pn, Bd = spec["pan"], spec["board"]
    k_frying_pan(A, "Pan", (Pn["xy"][0], Pn["xy"][1], Pn["z"]), 0.0, floor_r=Pn["floor_r"], lip_h=Pn["lip_h"], top_r=Pn["top_r"],
                 wall=Pn["wall"], base_t=Pn["base_t"], handle_len=0.20, handle_dir=math.pi, mass=Pn["mass"], mu=Pn["mu"], n_wall=48)
    add_oil_tiles(A, PARTS["pan"], Pn["base_t"])
    k_box_body(A, "Board", (Bd["xy"][0], Bd["xy"][1], Bd["z"]), 0.0, tuple(Bd["size"]), Bd["mass"], Bd["mu"], (0.66, 0.47, 0.28), rough=0.7)
    add_tofu(A, spec)
    L, Bm = spec["lid"], spec["bumper"]
    k_bowl_lid(A, "Lid", (L["xy"][0], L["xy"][1], L["z"]), 0.0, r_disc=L["r_disc"], t_disc=L["t_disc"], r_lip_in=L["r_lip_in"],
               r_lip_out=L["r_lip_out"], h_lip=L["h_lip"], r_knob=L["r_knob"], h_knob=L["h_knob"], mass=L["mass"], mu=L["mu"],
               rgb=(0.80, 0.80, 0.82), taper=L["taper"])
    k_box_body(A, "Bumper", tuple(Bm["park"]), 0.0, tuple(Bm["size"]), Bm["mass"], Bm["mu"], (0.85, 0.55, 0.20), rough=0.9, round_mm=6.0)
    from pxr import PhysxSchema
    PhysxSchema.PhysxRigidBodyAPI.Apply(A.stage.GetPrimAtPath(PARTS["bumper"])).CreateDisableGravityAttr(True)
    return info


def post_build(H, spec):
    """The tofu's declared bonds (fixed joints between neighbouring slices)."""
    return {"joints": tofu_bonds(H["stage"])}


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    n = name_of_tofu(p)
    if n: return n
    if "/Pedestal" in p: return "pedestal"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def _robot_touches(env, names):
    for k in env.contact_tick:
        a, _, b = k.partition("|")
        if (a in names or b in names or (("tofu" in names) and (a.startswith("tofu_") or b.startswith("tofu_")))) and \
                any(n.startswith(("robot:", "tool:")) for n in (a, b)):
            return True
    return False


def _rests_in_pan(env, P):
    sp = env.spec; pan = env.part_state("pan"); floor = float(pan["pos"][2]) + sp["pan"]["base_t"]
    r = np.hypot(P[:, 0] - pan["pos"][0], P[:, 1] - pan["pos"][1])
    under = P[:, 2] - TOFU_H / 2 - floor
    return bool(np.all(r <= 0.080) and np.all(under >= -0.002) and np.all(under <= 0.004))


def _bdrive(b, v):
    b.set_linear_velocity(np.asarray(v, float)); b.set_angular_velocity(np.zeros(3))


def _bump_tick(env, B, t):
    """The declared disturbance, advanced once per trace row (30 Hz)."""
    sp = env.spec; bp = sp["bump"]; Bm = sp["bumper"]; blk = env.parts["bumper"]
    pan = env.part_state("pan"); pc = np.asarray(pan["pos"], float)
    if B["t_in"] is None:
        T = tofu_state(env)
        if T.get("prev") is not None and _rests_in_pan(env, T["prev"][1]) and not _robot_touches(env, {"pan", "tofu"}):
            B["t_in"] = t; env.event("tofu_rests_in_pan")
        return
    if B["phase"] == "idle":
        if t < B["t_in"] + float(bp["delay_s"]) or _robot_touches(env, {"pan"}):
            return
        tcp = np.asarray(env.tcp(), float)
        away = math.hypot(float(tcp[0] - pc[0]), float(tcp[1] - pc[1])) > 0.30 or float(tcp[2]) > pc[2] + sp["pan"]["lip_h"] + 0.25
        if not away:
            return
        a = float(bp["angle"]); u = np.array([math.cos(a), math.sin(a), 0.0])
        start = pc - u * (sp["pan"]["top_r"] + sp["pan"]["wall"] + Bm["clear"] + Bm["size"][0] / 2)
        start[2] = pc[2] + 0.008                                 # its underside 8 mm above the pan's base: it meets the pan's wall
        blk.set_world_pose(position=start, orientation=np.array([math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)]))
        _bdrive(blk, u * Bm["speed"])
        B.update(phase="push", p0=start, u=u, d=0.0, t_phase=t, pan0=pc[:2].copy())
        env.event("bump_start", label="declared disturbance: a padded block pushes the pan along the range",
                  pan_xy=[round(float(pc[0]), 4), round(float(pc[1]), 4)])
        return
    B["d"] = float(np.dot(np.asarray(blk.get_world_pose()[0], float) - B["p0"], B["u"]))
    if B["phase"] == "push":
        if _robot_touches(env, {"pan", "bumper"}):
            env.event("bump_blocked", label="declared disturbance stops: the pan met the robot or its tool")
            B.update(phase="back", t_phase=t); _bdrive(blk, -B["u"] * Bm["speed"]); return
        if B["d"] >= Bm["clear"] + float(bp["dist"]) or t - B["t_phase"] > (Bm["clear"] + float(bp["dist"])) / Bm["speed"] + 3.0:
            B.update(phase="back", t_phase=t); _bdrive(blk, -B["u"] * Bm["speed"]); return
        _bdrive(blk, B["u"] * Bm["speed"])
        return
    if B["phase"] == "back":
        if B["d"] <= 0.0 or t - B["t_phase"] > 8.0:
            blk.set_world_pose(position=np.asarray(Bm["park"], float), orientation=np.array([1.0, 0.0, 0.0, 0.0]))
            _bdrive(blk, np.zeros(3)); B["phase"] = "done"
            env.event("bump_end", pan_xy=[round(float(pc[0]), 4), round(float(pc[1]), 4)],
                      pushed_mm=round(1000 * float(np.linalg.norm(pc[:2] - B["pan0"])), 1))
            return
        _bdrive(blk, -B["u"] * Bm["speed"])


def extra_state(env):
    """Per trace row (30 Hz), after advancing the declared models: the tofu (bonds, crushed, cuts, the highest contact
    pressure now, the fastest slice; every 3rd row the slices' centres in mm and their tilts), the oil coverage and the
    bump's phase."""
    out = {}
    try:
        out["tofu"] = tofu_tick(env, env.spec)
    except Exception as e:                                       # noqa: BLE001
        T = tofu_state(env)
        if "err" not in T:
            T["err"] = str(e)[:300]; env.event("tofu_model_error", error=T["err"])
    B = getattr(env, "_bump", None)
    if B is None:
        B = env._bump = dict(phase="idle", t_in=None, p0=None, u=None, d=0.0, t_phase=0.0, pan0=None)
    if B["phase"] != "done":
        try:
            _bump_tick(env, B, float(env.world.current_time))
        except Exception as e:                                   # noqa: BLE001
            if "err" not in B:
                B["err"] = str(e)[:300]; env.event("bump_error", error=B["err"])
    out["bump"] = B["phase"]
    return out


def privileged_observation(env):
    sp = env.spec; Pn, Bd, Tf = sp["pan"], sp["board"], sp["tofu"]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    pan = env.part_state("pan"); bd = env.part_state("board"); ld = env.part_state("lid"); L = sp["lid"]
    objs, pieces = tofu_privileged(env)
    objs.update({"pan": {"pos": rnd(pan["pos"]), "quat_wxyz": rnd(pan["quat_wxyz"]), "note": "origin = the centre of its base"},
                 "board": {"pos": rnd(bd["pos"]), "quat_wxyz": rnd(bd["quat_wxyz"]), "note": "origin = the centre of its underside"},
                 "lid": {"pos": rnd(ld["pos"]), "quat_wxyz": rnd(ld["quat_wxyz"]), "note": "origin = the centre of the disc's underside"}})
    T = tofu_state(env)
    return {"objects": objs, "tofu_pieces": pieces, "oil_coverage": round(T["oil_cov"], 4),
            "fixtures": {"pan": {"centre_xy": list(Pn["xy"]), "cooking_floor_z": round(float(pan["pos"][2]) + Pn["base_t"], 4),
                                 "floor_radius_m": Pn["floor_r"], "oil_measured_within_radius_m": COVER_R, "wall_top_radius_m": Pn["top_r"],
                                 "wall_height_m": Pn["lip_h"], "handle": "toward -x", "mass_kg": Pn["mass"],
                                 "note": "a free body on the burner's grate (its current pose is in objects)"},
                         "board": {"top_z": round(float(bd["pos"][2]) + Bd["size"][2], 4), "size_m": Bd["size"], "note": "a free body on the prep table"},
                         "tofu": {"block_size_m": Tf["size"], "mass_kg": Tf["mass"],
                                  "slices": "12 slices tofu_0..tofu_11 of 10 mm along the block's local x (origin = each slice's centre)",
                                  "friction": "not reported (differs between blocks)", "crush_strength_Pa": "not reported (differs between blocks)"},
                         "lid": {"disc_radius_m": L["r_disc"], "disc_thickness_m": L["t_disc"], "lip_outer_radius_m": L["r_lip_out"],
                                 "lip_outer_radius_at_bottom_m": round(L["r_lip_out"] - L["taper"], 3), "lip_height_m": L["h_lip"],
                                 "knob_radius_m": L["r_knob"], "knob_height_m": L["h_knob"], "mass_kg": L["mass"],
                                 "note": "the lip ring hangs 10 mm below the disc and fits inside the pan's rim; a free body on the prep table"},
                         "pan_rim_top_above_base_m": Pn["lip_h"],
                         "stove_grate_z": STOVE_GRATE_Z, "prep_table_top_z": TABLE_Z, "workspace": sp["workspace"],
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "+x",
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width_at_tip": 18, "finger_thickness_at_tip": 15, "fingertip_below_flange": 112,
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
    """Fixed: aimed at the nominal places, not at the seed's (the poses are reported to the agent)."""
    return {
        "overview": MAIN_CAM,
        "pan": ((3.24, 17.02, 1.32), (*PAN_XY, 0.93), 30.0),
        "board": ((3.30, 16.45, 1.30), (*BOARD_XY, 0.90), 30.0),
        "lid": ((LID_XY[0] - 0.32, LID_XY[1] + 0.46, 1.28), (*LID_XY, 0.90), 30.0),
    }
