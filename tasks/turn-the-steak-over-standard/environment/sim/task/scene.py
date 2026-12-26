"""Scene module of the RoboDIY Exam task turn-the-steak-over (OmniGibson: a BEHAVIOR-1K house): turn the steak in the
skillet over, so that its seared side faces up, and leave it lying flat in the skillet.

Coordinates: metres, Z up, the house's frame (restaurant_brunch; only its kitchen is loaded). The arm stands on its
pedestal at the cooking island, facing +y. On a burner: the task's own skillet (a flat floor 280 mm across, a 40 mm flared
wall to 324 mm, the handle toward +x; 1.8 kg; a free body) with a thick round steak in it (the task's own: 110 mm across,
25 mm thick, 4 mm chamfers, 260 g), its seared (brown) side down. No declared mechanism: the turn is plain rigid-body
physics (grip friction, gravity). Varies: the skillet's place and the steak's place in it. Dynamic parts: the skillet and
the steak.
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "turn-the-steak-over"
TITLE = "Turn the steak over"
GOAL = "Turn the steak in the skillet over, so that its seared (brown) side faces up, and leave it lying flat in the skillet."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K restaurant kitchen (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints)."
BASE = [-3.60, -13.04, 0.86]
SKILLET_XY, SKILLET_Z = (-3.60, -12.36), 0.8845
STATION_XY = (-2.90, -13.20)
WORKSPACE = {"x": [-4.07, -2.80], "y": [-13.45, -12.00], "z": [0.89, 1.69]}      # the same for every seed: it is reported to the agent
SKILLET = dict(floor_r=0.140, lip_h=0.040, top_r=0.162, wall=0.003, base_t=0.004, mass=1.8, mu=0.35)
STEAK = dict(D=0.110, t=0.025, bevel=0.004, mass=0.26, mu=0.6)
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((-2.30, -13.90, 1.90), (-3.60, -12.40, 0.95), 24.0)
PIP_OFF = (0.20, -0.20, 0.16)
PIP_FOCAL = 34.0
PARTS = {"pan": ROOT + "/Pan/base_link", "steak": ROOT + "/Steak/base_link"}
SEALABLE = {"pan": False, "steak": False}
DECLARED_JOINTS = []
IK_SMOOTH = True


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the skillet's place on the burner (+-20 mm, +-15 mm) and the steak's place in it
    (+-25 mm). No hidden physical property."""
    rng = np.random.default_rng(2200 + 5 * int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    sx, sy = SKILLET_XY[0] + U(-0.02, 0.02), SKILLET_XY[1] + U(-0.015, 0.015)
    off = [U(-0.025, 0.025), U(-0.025, 0.025)]
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m",
        "robot_base": list(BASE), "robot_base_quat_wxyz": [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)],   # facing +y
        "pan": {"xy": [sx, sy], "z": SKILLET_Z, **SKILLET}, "steak": {"xy": [sx + off[0], sy + off[1]], "z": SKILLET_Z + SKILLET["base_t"] + 0.004, **STEAK},
        "workspace": WORKSPACE,
        "station": {"center_xy": list(STATION_XY), "top_z": BASE[2] + 0.22, "opening": [0.25, 0.20], "depth": 0.34},
        "clear_top_z": SKILLET_Z + 0.10,
        "hidden": [],
    }


def workspace(spec):
    return spec["workspace"]


def OG_SCENE(spec):
    return {"scene_model": "restaurant_brunch", "load_room_instances": ["kitchen_0"]}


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


def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    ped = A.mat("PedestalGrey", (.40, .42, .44), .45, .4)
    A.box(ROOT + "/Pedestal/Body", (bx, by, bz / 2), (0.24, 0.24, bz), ped, .004)
    A.collider_box(ROOT + "/Pedestal/Col", (bx, by, bz / 2), (0.24, 0.24, bz), A.pmat("pedestal", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    Pn, T = spec["pan"], spec["steak"]
    k_frying_pan(A, "Pan", (Pn["xy"][0], Pn["xy"][1], Pn["z"]), 90.0, floor_r=Pn["floor_r"], lip_h=Pn["lip_h"], top_r=Pn["top_r"],
                 wall=Pn["wall"], base_t=Pn["base_t"], handle_len=0.22, handle_dir=-math.pi / 2, mass=Pn["mass"], mu=Pn["mu"], n_wall=48)
    # the steak's bottom face is the seared (brown) one; it starts down
    k_disc(A, "Steak", (T["xy"][0], T["xy"][1], T["z"]), 0.0, D=T["D"], t=T["t"], bevel_bot=T["bevel"], bevel_top=T["bevel"],
           mass=T["mass"], mu=T["mu"], top_rgb=(0.72, 0.22, 0.24), bot_rgb=(0.36, 0.18, 0.09), side_rgb=(0.55, 0.24, 0.18))
    return info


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
    return {}


def _rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def privileged_observation(env):
    sp = env.spec; Pn, T = sp["pan"], sp["steak"]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    pan = env.part_state("pan"); st = env.part_state("steak")
    R = _rot(st["quat_wxyz"]); c = np.asarray(st["pos"], float) + R @ np.array([0.0, 0.0, T["t"] / 2])
    nz = float(R[2, 2]); r = T["D"] / 2
    e = np.array([r * math.sqrt(max(0.0, 1 - R[0, 2] ** 2)) + T["t"] / 2 * abs(R[0, 2]),
                  r * math.sqrt(max(0.0, 1 - R[1, 2] ** 2)) + T["t"] / 2 * abs(R[1, 2]),
                  r * math.sqrt(max(0.0, 1 - nz ** 2)) + T["t"] / 2 * abs(nz)])
    return {"objects": {"pan": {"pos": rnd(pan["pos"]), "quat_wxyz": rnd(pan["quat_wxyz"]), "note": "origin = the centre of its base (the skillet)"},
                        "steak": {"pos": rnd(st["pos"]), "quat_wxyz": rnd(st["quat_wxyz"]), "centre": rnd(c), "aabb": [rnd(c - e), rnd(c + e)],
                                  "raw_face_up_z": round(nz, 4),
                                  "note": "origin = the centre of its seared (brown) face; its local +z points to the raw face"}},
            "fixtures": {"skillet": {"centre_xy": rnd(pan["pos"][:2]), "floor_top_z": round(float(pan["pos"][2]) + Pn["base_t"], 4), "floor_radius_m": Pn["floor_r"],
                                     "rim_radius_m": Pn["top_r"], "wall_height_m": Pn["lip_h"], "mass_kg": Pn["mass"], "handle": "toward +x",
                                     "note": "a free body standing on the burner grate (not fixed)"},
                         "steak": {"diameter_m": T["D"], "thickness_m": T["t"], "mass_kg": T["mass"],
                                   "note": "round, 4 mm chamfered edges; its seared (brown) face is the bottom face at the start"},
                         "workspace": sp["workspace"],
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    px, py = SKILLET_XY                                    # the nominal place: the cameras' poses are reported, they must not follow the seed
    return {
        "overview": MAIN_CAM,
        "skillet": ((-3.02, -12.98, 1.33), (px, py, SKILLET_Z + 0.02), 30.0),
        "top": ((px, py - 0.12, 1.60), (px, py, SKILLET_Z), 28.0),      # in front of the hand's start pose and above it (nearer the robot it sat inside the hand)
    }
