"""Scene module of the RoboDIY Exam task pull-bushing-with-two-arms (Isaac Sim 5.1, two arms).

Pull the bronze bushing out of the loose aluminium hub and stand it upright in the parts tray; the hub stays on the bench.

A maintenance bay in a warehouse (concrete floor, block wall, steel shelving). Two Franka arms stand side by side on a
steel fitter's bench (right arm /World/Franka at y = -0.32, left arm /World/Franka2 at y = +0.32, both facing +x;
robodiy_sim.bimanual), each with its own tool station. Between them, in front, an aluminium hub (60 mm across, 56 mm
tall, 0.45 kg) stands loose on the bench. In its top face is a blind bore 22.6 mm across; a bronze bushing (22 mm outside,
12 mm inside, 16-22 mm long) is pressed into it, its top flush with the hub's face. Nothing sticks out to grip from
outside, and the 12 mm hole is narrower than the closed stock fingertips (2 x 15 mm thick, 18 mm wide). The press fit
holds harder than the hub weighs: pulled on its own, the bushing lifts the whole hub. How hard it holds is hidden. A
blue parts tray stands on the bench to the right.

Coordinates: metres, Z up; bench top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything a part can
touch is a real PhysX collider (bench, hub: a convex base under the bore and two rings of convex sectors around it, the
inner one the bore's wall with friction 0.05 (min-combined: the press fit is the declared joint, not friction), tray,
bushing: a ring of convex sectors); the bay around is visual only. The tray is static; the hub and the bushing are free
rigid bodies.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Retention/): the press fit is a D6 joint between the hub and the bushing:
along the hub's axis (transZ) a stiff spring (0.02 mm per newton) toward the pressed-in place, with a hard stop 1.5 mm
above it; the other axes free: the bore holds it sideways, its floor carries it. The spring's stretch is the pull on the
fit. extra_state switches the joint off once the pull has stayed above the hidden force (30-45 N; the hub weighs 4.4 N)
for 0.1 s with the whole underside clear of the bore's floor: a steady pull. A jerk or a blow is much shorter; a bushing
that is only levered askew keeps an edge on the floor; and a hub that nothing holds comes up long before (PhysX's own
break force let go at any jerk, with the hub still on the bench).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "pull-bushing-with-two-arms"
TITLE = "Pull the bushing with two arms"
GOAL = "Pull the bronze bushing out of the loose aluminium hub and stand it upright in the parts tray; the hub stays on the bench."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 33000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · press fit = declared joint (pull-out force hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: how hard the press fit holds the bushing."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.45, -0.80, 1.42), (0.40, 0.0, 0.88), 28.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"bushing": ROOT + "/Bushing", "hub": ROOT + "/Hub"}
SEALABLE = {"bushing": False, "hub": False}
DECLARED_JOINTS = [ROOT + "/Retention/"]
FIT_K, FIT_STOP, FIT_HOLD = 5.0e4, 0.0015, 0.1  # the press fit: spring (N/m), hard stop above the pressed-in place (m), how long the pull must last (s)
FIT_J = ROOT + "/Retention/press_fit"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

HUB_R, HUB_H, HUB_MASS = 0.030, 0.056, 0.45   # aluminium hub: 60 mm across, 56 mm tall
BORE_R = 0.0113                               # the bore (22.6 mm across)
BUSH_RO, BUSH_RI = 0.0110, 0.0060             # bushing: 22 mm outside, 12 mm inside
BRONZE = 8800.0                               # kg/m3
TRAY = (0.140, 0.100, 0.025)                  # parts tray outside: x, y, height
TRAY_WALL, TRAY_FLOOR = 0.004, 0.003


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    hx, hy, hyaw = 0.50 + j(0.015), 0.0 + j(0.020), j(180.0)
    length = float(rng.uniform(0.016, 0.022))
    tx, ty, tyaw = 0.40 + j(0.020), -0.26 + j(0.020), j(10.0)
    pull_N = float(rng.uniform(30.0, 45.0))   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + HUB_H
    mass = BRONZE * math.pi * (BUSH_RO ** 2 - BUSH_RI ** 2) * length
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": top + 0.05,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "hub": {"center_xy": r5([hx, hy]), "yaw_deg": round(hyaw, 3), "r": HUB_R, "height": HUB_H, "top_z": round(top, 5),
                "mass": HUB_MASS, "mu": 0.4},
        "bore": {"radius": BORE_R, "depth": round(length, 5)},
        "bushing": {"r_out": BUSH_RO, "r_in": BUSH_RI, "length": round(length, 5), "mass": round(mass, 5), "mu": 0.5,
                    "center_xy": r5([hx, hy]), "bottom_z": round(top - length, 5), "pull_out_force_N": round(pull_N, 4)},
        "tray": {"center_xy": r5([tx, ty]), "yaw_deg": round(tyaw, 3), "size": list(TRAY), "floor_z": round(BT + TRAY_FLOOR, 5)},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["bushing.pull_out_force_N (how hard the press fit holds the bushing)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]})
    finally:
        S.ROOT = saved_root
    info["task"] = add_task(A, spec)
    return info


# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only maintenance bay in a warehouse: concrete floor with yellow aisle markings, a painted block wall, steel
    shelving with totes and drums, a rack of spare gearboxes, high-bay lamp panels. No task collision."""
    P = "/World/Bay"; info = {"props": []}
    conc = S.TEX + "/concrete_floor_worn_001/concrete_floor_worn_001"
    floor = S.textured(A, "BayConcrete", conc + "_Diffuse_2k.jpg", conc + "_Rough_2k.jpg", conc + "_nor_gl_2k.jpg", uv=(6, 6), tint=(.92, .92, .9))
    A.box(P + "/Floor", (0.3, 0.0, -0.006), (8.0, 8.0, 0.012), floor, .001, 1.0)
    yellow = A.mat("AisleYellow", (.85, .62, .05), .6)
    for y in (-1.25, 1.45):
        A.box(P + f"/Aisle{y:+.2f}".replace(".", "p").replace("+", "P").replace("-", "M"), (0.6, y, 0.0005), (5.0, 0.08, 0.001), yellow, .0003)
    wall = S.textured(A, "BayWall", S.GENERATED + "/wall_paint.png", rough=0.85, tint=(.92, .95, .98))
    A.box(P + "/BackWall", (-1.86, 0.0, 2.0), (0.12, 8.0, 4.0), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.3, 3.2, 2.0), (8.0, 0.12, 4.0), wall, .002, 3.0)
    A.box(P + "/WallBand", (-1.795, 0.0, 1.10), (0.012, 8.0, 0.10), A.mat("WallBand", (.10, .32, .55), .5), .001)
    for name, asset, xy, yaw in [("ShelvingA", "industrialsteelshelving_a08", (-1.45, -1.30), 90.0),
                                 ("ShelvingB", "industrialsteelshelving_a08", (-1.45, 0.35), 90.0),
                                 ("ShelvingC", "industrialsteelshelving_a08", (-0.20, 2.75), 0.0),
                                 ("ToteA", "tote_b02", (1.20, -1.70), 10.0), ("ToteB", "tote_b02", (1.20, -1.70 + 0.45), -5.0),
                                 ("DrumA", "steeldrum_a03", (1.55, 1.25), 0.0), ("DrumB", "steeldrum_a03", (1.95, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    # rack of spare gearbox housings (visual)
    rack = A.mat("RackOrange", (.80, .36, .06), .45, .3); grey = A.mat("RackDeck", (.50, .52, .53), .5, .4)
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    rx, ry = 1.30, 0.95
    for sy in (-1, 1):
        A.box(P + f"/Rack/Post{'N' if sy < 0 else 'P'}", (rx, ry + sy * 0.54, 0.75), (0.06, 0.06, 1.50), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Deck{k}", (rx, ry, 0.30 + 0.50 * k), (0.50, 1.10, 0.03), grey, .002)
        for m in range(2):
            A.box(P + f"/Rack/Gearbox{k}_{m}", (rx - 0.02, ry - 0.25 + 0.50 * m, 0.30 + 0.50 * k + 0.075), (0.26, 0.30, 0.12), cast, .008)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, 0.0, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(P + "/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.64, 0.62
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True, inner=True, ends=True):
    """Visual tube (or bore wall) mesh about the local z axis: outer and inner walls and the two annular ends."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(n):
                a = 2 * math.pi * k / n
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        if outer: faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        if inner: faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        if ends:
            faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
            faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    return A.mesh(path, pts, faces, mat)


def _prism_hull(A, path, r, n, z0, z1, pm, offset=.0005):
    """Invisible convex n-gon prism collider in the parent body's frame (vertices on radius r)."""
    pts = [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z] for k in range(n) for z in (z0, z1)]
    h = A.hull(path, pts, None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
    return h


def add_task(A, spec):
    h = spec["hub"]; hx, hy = h["center_xy"]; yaw = h["yaw_deg"]
    b = spec["bushing"]; L = b["length"]; zf = HUB_H - L                    # the bore's floor: the bushing stands on it
    steel = A.mat("HubAlu", (.62, .64, .66), .30, .9)
    machined = A.mat("MachinedAlu", (.80, .81, .83), .18, .95)
    dark = A.mat("HubDark", (.08, .08, .09), .4, .7)
    pm_h = A.pmat("hub_alu", h["mu"], h["mu"] - .05)
    pm_b = A.pmat("bore_fit", .05, .05, combine="min")      # the bore's wall: the press fit is the declared joint, not friction
    # ---- the hub: a free aluminium body, its frame at the centre of its underside
    PH = PARTS["hub"]
    prim = S.rigid(A, PH, (hx, hy, BT), yaw, h["mass"])
    Iz = 0.5 * h["mass"] * HUB_R ** 2; Ix = h["mass"] * (3 * HUB_R ** 2 + HUB_H ** 2) / 12.0
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(Ix, Ix, Iz))
    UsdPhysics.MassAPI(prim).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, HUB_H / 2))
    A.prism(PH + "/Base", (0, 0, zf / 2), HUB_R, zf, steel, 48)
    _tube(A, PH + "/Body", HUB_R, BORE_R, zf, HUB_H, steel, n=48)
    _tube(A, PH + "/Face", HUB_R - 0.0008, BORE_R, HUB_H, HUB_H + 0.0001, machined, n=48, outer=False, inner=False)
    A.prism(PH + "/BoreFloor", (0, 0, zf + 0.0001), BORE_R, 0.0002, dark, 32)
    A.box(PH + "/Keyway", (BORE_R + 0.0012, 0, HUB_H - 0.012), (0.0026, 0.005, 0.024), dark, .0002)
    A.prism(PH + "/SetScrew", (HUB_R - 0.0004, 0.0, HUB_H * 0.62), 0.0035, 0.0012, dark, 6, axis="X")
    for k in range(3):                                                      # turned grooves on the body
        _tube(A, PH + f"/Groove{k}", HUB_R + 0.00015, HUB_R - 0.0005, 0.010 + 0.012 * k, 0.0112 + 0.012 * k, dark, n=48, inner=False)
    _prism_hull(A, PH + "/Col/Base", HUB_R, 24, 0.0, zf, pm_h)
    S.ring_colliders(A, PH + "/Col/Bore", (0.0, 0.0), BORE_R, BORE_R + 0.003, zf, HUB_H, pm_b, n=24)
    S.ring_colliders(A, PH + "/Col/Ring", (0.0, 0.0), BORE_R + 0.003, HUB_R, zf, HUB_H, pm_h, n=24)
    # ---- the bushing: a free bronze tube in the bore, pressed in (post_build), its top flush with the hub's top face
    cx, cy = b["center_xy"]
    I = 1.0e-5                                                              # raised for solver stability
    prim = S.rigid(A, PARTS["bushing"], (cx, cy, b["bottom_z"]), 0.0, b["mass"])
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(I, I, I))
    bronze = A.mat("Bronze", (.72, .50, .25), .3, .95)
    _tube(A, PARTS["bushing"] + "/Tube", BUSH_RO, BUSH_RI, 0.0, L, bronze)
    _tube(A, PARTS["bushing"] + "/Chamfer", BUSH_RI + 0.0006, BUSH_RI, L - 0.0001, L + 0.00005, A.mat("BronzeBright", (.86, .66, .38), .2, .95),
          outer=False, inner=False)
    S.ring_colliders(A, PARTS["bushing"] + "/Col", (0.0, 0.0), BUSH_RI, BUSH_RO, 0.0, L, A.pmat("bronze", b["mu"], b["mu"] - .1), n=24)
    # ---- the parts tray (static)
    t = spec["tray"]; tx, ty = t["center_xy"]; TX, TY, TZ = TRAY; w = TRAY_WALL
    blue = A.mat("TrayBlue", (.08, .30, .62), .55)
    pm_t = A.pmat("tray_pp", .5, .45)
    PT = ROOT + "/Tray"
    A.xform(PT, (tx, ty, BT), t["yaw_deg"])
    parts = [("Floor", (0, 0, TRAY_FLOOR / 2), (TX, TY, TRAY_FLOOR)),
             ("WallN", (0, -TY / 2 + w / 2, TZ / 2), (TX, w, TZ)), ("WallP", (0, TY / 2 - w / 2, TZ / 2), (TX, w, TZ)),
             ("WallL", (-TX / 2 + w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ)), ("WallR", (TX / 2 - w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ))]
    for nm_, c, sz in parts:
        A.box(PT + "/" + nm_, c, sz, blue, .0015)
        A.collider_box(PT + "/Col" + nm_, c, sz, pm_t)
    return {"hub": PH, "bushing": PARTS["bushing"], "tray": PT}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual); then the declared
    mechanism: the press fit = a D6 joint between the hub and the bushing: transZ (along the hub's axis) a
    stiff spring toward the pressed-in place with a hard stop above it, the other axes free (the bore holds the bushing
    sideways, its floor carries it). It never breaks by itself: extra_state switches it off."""
    from robodiy_sim import bimanual as BIM
    info = dict(BIM.add_second_arm(H, spec, None))
    stage = H["stage"]; b = spec["bushing"]; yaw = math.radians(spec["hub"]["yaw_deg"])
    UsdGeom.Scope.Define(stage, ROOT + "/Retention")
    j = UsdPhysics.Joint.Define(stage, FIT_J)
    j.GetBody0Rel().SetTargets([Sdf.Path(PARTS["hub"])]); j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["bushing"])])
    prim = j.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(FIT_STOP)   # downward the bore's floor stops it
    dr = UsdPhysics.DriveAPI.Apply(prim, "transZ"); dr.CreateTypeAttr("force"); dr.CreateTargetPositionAttr(0.0)
    dr.CreateStiffnessAttr(FIT_K); dr.CreateDampingAttr(100.0)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    j.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, float(HUB_H - b["length"])))
    j.CreateLocalRot0Attr(Gf.Quatf(float(math.cos(-yaw / 2)), 0.0, 0.0, float(math.sin(-yaw / 2))))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    info["press_fit"] = FIT_J
    return info


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _up_mm(env):
    """How far the bushing's underside is above its pressed-in place in the hub (mm, along the hub's axis)."""
    hs = env.part_state("hub"); bs = env.part_state("bushing")
    w, x, y, z = [float(v) for v in hs["quat_wxyz"]]
    axis = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
    d = np.asarray(bs["pos"], float) - np.asarray(hs["pos"], float)
    return 1000.0 * (float(d @ axis) - (HUB_H - env.spec["bushing"]["length"]))


def _low_mm(env, up):
    """How far the lowest edge of the bushing's underside is above the bore's floor (mm), its middle being up mm above it."""
    a, c = (np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
            for w, x, y, z in (env.part_state(k)["quat_wxyz"] for k in ("hub", "bushing")))
    return up - 1000.0 * BUSH_RO * float(np.linalg.norm(np.cross(a, c)))


def _lift_mm(env):
    return 1000.0 * (float(env.part_state("hub")["pos"][2]) - BT)


def extra_state(env):
    """30 Hz: how far the bushing has come up out of its seat in the hub (bushing_up_mm); the pull on the
    declared press fit (its spring's stretch): above the hidden force for FIT_HOLD, clear of the bore's floor, it lets go
    (event press_fit_released); how far the hub's underside is above the bench (hub_lift_mm)."""
    st = getattr(env, "_bs", None)
    if st is None:
        st = env._bs = {"freed": False, "lifted": False, "since": None}
    up = _up_mm(env); lift = _lift_mm(env)
    if not st["freed"]:
        t = float(env.world.current_time); pull = FIT_K * up / 1000.0
        if pull <= env.spec["bushing"]["pull_out_force_N"] or _low_mm(env, up) < 0.02: st["since"] = None
        elif st["since"] is None: st["since"] = t
        st["freed"] = st["since"] is not None and t - st["since"] >= FIT_HOLD - 0.001
    if st["freed"] and st["since"] is not None:
        st["since"] = None
        UsdPhysics.Joint(env.stage.GetPrimAtPath(FIT_J)).GetJointEnabledAttr().Set(False)
        env.event("press_fit_released", up_mm=round(up, 2), label="declared: the press fit let go of the bushing")
    if not st["lifted"] and lift > 3.0:
        st["lifted"] = True
        env.event("hub_lifted", lift_mm=round(lift, 2), label="the hub came up off the bench")
    return {"bushing_up_mm": round(up, 2), "bushing_freed": bool(st["freed"]), "hub_lift_mm": round(lift, 2)}


def hud(env):
    try:
        L = env.spec["bushing"]["length"]
        return (f"Measured: bushing {_up_mm(env):+.1f} mm from its seat ({L * 1000:.0f} mm long) · hub {_lift_mm(env):+.1f} mm "
                f"off the bench · active arm: {getattr(env, 'arm', 'right')}")
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    hx, hy = env.spec["hub"]["center_xy"]
    return np.array([hx, hy, BT + HUB_H])


def privileged_observation(env):
    sp = env.spec; b = sp["bushing"]; h = sp["hub"]; t = sp["tray"]
    bs = env.part_state("bushing"); hs = env.part_state("hub")
    objs = {"bushing": {"pos": np.round(bs["pos"], 5).tolist(), "quat_wxyz": np.round(bs["quat_wxyz"], 5).tolist(),
                        "outer_diameter_m": 2 * BUSH_RO, "inner_diameter_m": 2 * BUSH_RI, "length_m": b["length"], "mass_kg": b["mass"],
                        "note": "pos = the centre of the bushing's underside (its axis vertical); a bronze tube, pressed into the hub's "
                                "bore with its top flush with the hub's top face"},
            "hub": {"pos": np.round(hs["pos"], 5).tolist(), "quat_wxyz": np.round(hs["quat_wxyz"], 5).tolist(),
                    "diameter_m": 2 * HUB_R, "height_m": HUB_H, "mass_kg": h["mass"],
                    "note": "pos = the centre of the hub's underside (its axis vertical); turned aluminium (mu 0.4); it stands loose "
                            "on the bench and weighs less than the press fit holds"}}
    fx = {"bore": {"diameter_m": 2 * BORE_R, "note": "a blind bore in the middle of the hub's top face, as deep as the bushing is long"},
          "press_fit": {"note": "the bushing is pressed into the hub's bore: pulled straight out it lets go once a steady pull (0.1 s) exceeds a force that is "
                                "not reported, more than the hub's weight; the bore holds it sideways"},
          "tray": {"center_xy": t["center_xy"], "yaw_deg": t["yaw_deg"], "outer_size_m": list(TRAY), "wall_m": TRAY_WALL,
                   "floor_top_z": t["floor_z"]},
          "worktop_z": BT,
          "arms": {"right": {"base_xyz": sp["arms"]["right"]["base"], "tool_station_center_xy": sp["station"]["center_xy"]},
                   "left": {"base_xyz": sp["arms"]["left"]["base"], "tool_station_center_xy": sp["station_left"]["center_xy"]}},
          "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist cameras on the hands are added by the platform (wrist, wrist_left)."""
    t = BT + HUB_H
    return {
        "overview": MAIN_CAM,
        "hub": ((0.70, -0.16, t + 0.28), (0.50, 0.0, t - 0.02), 26.0),      # from the front, above: the hub and its top face
        "tray": ((0.58, -0.44, BT + 0.40), (0.40, -0.26, BT), 26.0),         # the parts tray
    }
