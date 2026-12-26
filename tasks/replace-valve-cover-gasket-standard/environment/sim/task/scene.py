"""Scene module of the RoboDIY Exam task replace-valve-cover-gasket: replace the gasket under a valve's bonnet cover. Put
the old gasket into the scrap bin and the new one into its groove, then put the cover back and screw it down.

A valve body is bolted to a maintenance bench. Its round bonnet cover (Ø 90 x 8 mm, steel, flush in a spigot recess: no
edge to grip, a paper label at a hidden spot) is held by two slotted cheese-head screws that sit in two open slots of
the cover. Under the cover an old gasket (black, flat ring 48.6/55.4 x 2.5 mm) lies in a groove of hidden depth
(2.6-3.0 mm) with a removal notch at one point. A new gasket (green) lies on three pins in a parts tray; a scrap bin
stands on the bench.

Coordinates: metres, Z up, robot base on the bench (top z = 0.80).
Declared mechanisms (true force limits via articulation drives; runtime switches in extra_state):
  * screws: links of fixed-base articulations, a revolute joint with a Coulomb friction torque (saturated damping
    drive) and a one-sided stop at the seat (the tightening direction). Each screw's thread hand is hidden: a
    right-hand screw loosens counter-clockwise seen from above, a left-hand one clockwise;
  * cover clamp: a fixed joint cover <-> world that holds the cover while it is screwed down. It is released when BOTH
    screws have been loosened >= 720 deg (two turns: the screws are then out of their threads; their axial travel and
    removal are not modelled) and re-created when the cover is seated again and both screws are tightened back to
    within 30 deg of their seat.
"""
import math

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "replace-valve-cover-gasket"
TITLE = "Replace a valve cover gasket"
GOAL = ("Replace the gasket under the valve cover: put the old gasket into the scrap bin, the new one into its groove, "
        "then put the cover back and screw it down.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = ("Tool change and 3D print = assumed black-box service · screws = declared joints (friction torque, seat stop) · "
          "cover clamp = declared, released/re-engaged by the measured screw turns")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Not reported: each screw's thread hand, the label spot, the groove depth, the screw torque."
BENCH_Z = 0.80
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.26, 0.92, 1.52), (0.40, 0.0, 0.90), 25.0)
PIP_OFF = (0.16, 0.17, 0.12)
PIP_FOCAL = 38.0
PARTS = {"cover": ROOT + "/Cover", "old_gasket": ROOT + "/OldGasket", "new_gasket": ROOT + "/NewGasket"}
SEALABLE = {"cover": True, "old_gasket": False, "new_gasket": False}
CLAMP = ROOT + "/Mech/CoverClamp"
DECLARED_JOINTS = [ROOT + "/Mech/CoverClamp", ROOT + "/Mech/Screw"]
HDRI = S.SKIES + "/Indoor/old_bus_depot_4k.hdr"
FAST_CONTACTS = True                  # gaskets in grooves give many shape pairs per step
IK_SMOOTH = True

COVER_R, COVER_T = 0.045, 0.008       # cover radius / thickness
RECESS_R, RECESS_D = 0.0453, 0.008    # spigot recess radius / depth (0.3 mm side play)
SCREW_R = 0.038                       # screw circle radius (body frame), screws at 90 / 270 deg
SLOT_HALF_DEG = 12.0                  # cover slot half-angle around each screw
HEAD_R, HEAD_H = 0.0050, 0.005        # slotted cheese-head screw head
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6   # screw link (head + shank) mass, diagonal inertia (kg m2)
SLOT_W, SLOT_D, SLOT_CH = 0.0020, 0.0025, 0.0003   # screwdriver slot width / depth / mouth chamfer (slot along head local y)
G_RI, G_RO, G_T = 0.0243, 0.0277, 0.0025   # gasket inner / outer radius, thickness (collision band 24.3-27.55, 24 segments)
G_RO_COL = 0.02755
GR_RI, GR_RO = 0.0240, 0.0280         # groove inner / outer radius
NOTCH_R0, NOTCH_R1, NOTCH_HALF_DEG, NOTCH_EXTRA = 0.0255, 0.036, 5.0, 0.0032   # (a 14 deg notch was tried: the new gasket then seated unreliably)
CH = 0.0005                           # 45 deg chamfer on both groove edges
LABEL_SPOTS = {"centre": (0.0, 0.0), "east": (0.024, 0.0), "west": (-0.024, 0.0)}   # label centre in the cover frame
LABEL_SIZE = (0.014, 0.040)           # paper strip (x, y): crosses the rim of any Ø30 cup put over it, misses the other two spots
LOOSE_DEG, TIGHT_DEG = 720.0, 30.0


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the valve's place and yaw, the screws' slot angles, the tray and bin places, the new
    gasket's yaw; hidden: the label spot, the groove depth, the screw friction torque and each screw's thread hand."""
    rng = np.random.default_rng(16000 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    vx, vy = 0.50 + j(0.012), 0.02 + j(0.012)
    yaw = j(10.0)
    z_top = BENCH_Z + 0.070
    gd = float(rng.uniform(0.0026, 0.0030))
    lab = ["centre", "east", "west"][int(rng.integers(0, 3))]
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012],
        "clear_top_z": z_top + 0.05,
        "valve": {"center_xy": [vx, vy], "yaw_deg": yaw, "top_z": z_top, "seat_z": z_top - RECESS_D, "recess_r": RECESS_R,
                  "groove": {"r_in": GR_RI, "r_out": GR_RO, "depth": gd, "floor_z": z_top - RECESS_D - gd,
                             "notch": {"r0": NOTCH_R0, "r1": NOTCH_R1, "half_deg": NOTCH_HALF_DEG, "extra_depth": NOTCH_EXTRA, "angle_deg": 0.0}}},
        "screws": {"r": SCREW_R, "angles_deg": [90.0, 270.0], "head_r": HEAD_R, "head_h": HEAD_H, "slot_width": SLOT_W, "slot_depth": SLOT_D,
                   "slot_yaw_deg": [j(90.0), j(90.0)], "friction_torque_Nm": float(rng.uniform(0.35, 0.60)), "loosen_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG},
        "cover": {"r": COVER_R, "t": COVER_T, "slot_half_deg": SLOT_HALF_DEG, "mass": 0.40, "mu": 0.35,
                  "label": {"spot": lab, "xy_local": list(LABEL_SPOTS[lab]), "size": list(LABEL_SIZE)}},
        "gasket": {"r_in": G_RI, "r_out": G_RO, "t": G_T, "mass": 0.006, "mu": 0.9},
        "tray": {"center_xy": [0.36 + j(0.01), -0.24 + j(0.01)], "top_z": BENCH_Z + 0.012, "pin_h": 0.008, "pin_r": 0.0015, "pin_angles_deg": [90.0, 210.0, 330.0],
                 "gasket_yaw_deg": j(30.0)},
        "bin": {"center_xy": [0.34 + j(0.01), 0.26 + j(0.01)], "inner": [0.12, 0.09], "wall_h": 0.045, "floor_z": BENCH_Z + 0.004},
        "station": {"center_xy": [-0.05, -0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cover.label.spot", "valve.groove.depth", "screws.friction_torque_Nm", "screws.thread_hand"],
    }
    spec["screws"]["thread_hand"] = ["left" if rng.random() < 0.5 else "right" for _ in range(2)]
    return spec


def hand_sign(spec, k):
    """+1: right-hand screw (loosens counter-clockwise from above = + head yaw), -1: left-hand."""
    return -1.0 if spec["screws"]["thread_hand"][k] == "left" else 1.0


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BENCH_Z, BENCH_Z + 0.70]}


def _rot(yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.array([[c, -s], [s, c]])


def body_to_world(spec, xy):
    v = spec["valve"]; return (np.array(v["center_xy"]) + _rot(v["yaw_deg"]) @ np.asarray(xy, float)).tolist()


def screw_xy(spec, k):
    a = math.radians(spec["screws"]["angles_deg"][k]); r = spec["screws"]["r"]
    return body_to_world(spec, [r * math.cos(a), r * math.sin(a)])


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _sector(cx, cy, yaw, r0, r1, a0, a1, n=2):
    """Annulus sector polygon (world xy) between radii r0..r1 and body-frame angles a0..a1 (deg)."""
    R = _rot(yaw); out = []
    for k in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * k / n); out.append([r1 * math.cos(a) / math.cos(math.radians((a1 - a0) / (2 * n))), r1 * math.sin(a) / math.cos(math.radians((a1 - a0) / (2 * n)))])
    for k in range(n, -1, -1):
        a = math.radians(a0 + (a1 - a0) * k / n); out.append([r0 * math.cos(a), r0 * math.sin(a)])
    return [(np.array([cx, cy]) + R @ np.array(p)).tolist() for p in out]


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


# ------------------------------------------------------------------------------------------------ backdrop
def add_backdrop(A, spec):
    """Visual-only valve repair shop: concrete floor, block wall with a pipe rack (pipes, flanges, red handwheels),
    a maintenance cart and SimReady shelving/drums. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("ShopConcrete", (.46, .45, .43), .8), .001, 2.0)
    wall = A.mat("BlockWall", (.66, .68, .64), .85)
    X0 = -1.15
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.55, 1.6), (6.0, 0.12, 3.2), A.mat("WallCream", (.80, .77, .68), .8), .002, 3.0)
    A.box(P + "/WainscotStripe", (X0 + 0.002, 0.0, 1.0), (0.004, 6.0, 0.08), A.mat("SafetyGreen", (.10, .42, .22), .5), .001)
    pipe = A.mat("PipeGrey", (.42, .45, .48), .4, .6); red = A.mat("HandwheelRed", (.70, .07, .05), .45, .2); fl = A.mat("FlangeDark", (.20, .21, .22), .4, .7)
    for i, (z, r) in enumerate(((1.25, 0.045), (1.55, 0.035), (1.85, 0.06))):
        A.prism(P + f"/Pipe{i}", (X0 + 0.12 + 0.1 * i, 0.0, z), r, 4.5, pipe, 28, axis="Y")
        for yy in (-1.2, 0.2, 1.4):
            A.prism(P + f"/Pipe{i}/Flange{yy:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (X0 + 0.12 + 0.1 * i, yy, z), r + 0.025, 0.03, fl, 28, axis="Y")
    for i, (yy, z) in enumerate(((-0.6, 1.25), (0.9, 1.55))):
        A.prism(P + f"/Valve{i}/Body", (X0 + 0.12 + 0.1 * i, yy, z), 0.07, 0.16, fl, 24, axis="Y")
        A.prism(P + f"/Valve{i}/Stem", (X0 + 0.12 + 0.1 * i, yy, z + 0.16), 0.012, 0.18, pipe, 16)
        A.prism(P + f"/Valve{i}/Wheel", (X0 + 0.12 + 0.1 * i, yy, z + 0.26), 0.10, 0.02, red, 32)
    cart = A.mat("CartBlue", (.10, .25, .55), .45, .2)
    A.box(P + "/Cart/Top", (1.05, -0.95, 0.85), (0.6, 0.45, 0.03), cart, .005)
    A.box(P + "/Cart/Shelf", (1.05, -0.95, 0.30), (0.6, 0.45, 0.03), cart, .005)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.box(P + f"/Cart/Leg_{sx}_{sy}".replace("-", "m"), (1.05 + sx * 0.28, -0.95 + sy * 0.20, 0.43), (0.025, 0.025, 0.85), pipe, .003)
    for name, asset, xy, yaw in [("Shelf", "industrialsteelshelving_a08", (X0 + 0.35, -1.0), 90.0), ("DrumA", "steeldrum_a03", (1.45, 1.05), 0.0),
                                 ("DrumB", "steeldrum_a03", (1.75, 0.95), 0.0), ("Tote", "tote_b02", (1.20, 1.15), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    lamp = A.mat("ShopLamp", (.95, .95, .95), .3, 0, emissive=(8.0, 8.4, 8.8))
    for x in (-0.1, 1.1):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.18, 0.04), lamp, .002)
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopConcrete", (.46, .45, .43), .8), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    top = S.textured(A, "BenchSteel", S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_Color.jpg", S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_Roughness.jpg",
                     S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_NormalGL.jpg", uv=(2, 2), tint=(.62, .66, .60))
    frame = A.mat("BenchGreen", (.12, .30, .18), .45, .2)
    x0, x1, y0, y1 = -0.30, 0.85, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.06, 0.06, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.32, .34, .30), stripe=(.10, .55, .25), cabinet=True)
    info["valve"] = add_valve(A, spec)
    info["screws"] = add_screws(A, spec)
    info["cover"] = add_cover(A, spec)
    info["gaskets"] = add_gaskets(A, spec)
    info["bin"] = add_bin(A, spec)
    return info


# ------------------------------------------------------------------------------------------------ valve body
def add_valve(A, spec):
    v = spec["valve"]; g = v["groove"]; cx, cy = v["center_xy"]; yaw = v["yaw_deg"]; R = _rot(yaw)
    zt, zs, zf = v["top_z"], v["seat_z"], g["floor_z"]
    body = A.mat("ValveBodyBlue", (.10, .22, .48), .45, .3); mach = A.mat("ValveMachined", (.68, .70, .72), .2, 1.)
    pm = A.pmat("valve_steel", .35, .30)
    P = ROOT + "/Valve"; A.xform(P)
    def W(lx, ly):
        return (np.array([cx, cy]) + R @ np.array([lx, ly])).tolist()
    # main block below the seat (visual + collider), pipe stubs and flanges (visual)
    bz0 = BENCH_Z
    # visual block: solid below the deepest groove/notch, then 36 wall sectors from the recess circle out to the square
    # outline up to the top face (a solid block up to the top hid the screw heads, the seat, the groove and the gaskets)
    zb_vis = zf - NOTCH_EXTRA - 0.004
    _prism_hull(A, P + "/Block", [W(-0.07, -0.06), W(0.07, -0.06), W(0.07, 0.06), W(-0.07, 0.06)], bz0, zb_vis, body)
    def _sq(a):                                           # ray from the valve centre at body angle a -> square outline point
        c, s_ = math.cos(a), math.sin(a); t = min(0.07 / abs(c) if abs(c) > 1e-9 else 1e9, 0.06 / abs(s_) if abs(s_) > 1e-9 else 1e9)
        return (t * c, t * s_)
    corners = [math.atan2(sy, sx) for sx, sy in ((0.07, 0.06), (-0.07, 0.06), (-0.07, -0.06), (0.07, -0.06))]
    for k in range(36):
        a0, a1 = 2 * math.pi * k / 36, 2 * math.pi * (k + 1) / 36
        loc = [(RECESS_R * math.cos(a0), RECESS_R * math.sin(a0)), (RECESS_R * math.cos(a1), RECESS_R * math.sin(a1)), _sq(a1), _sq(a0)]
        loc += [(0.07 * math.copysign(1, math.cos(cr)), 0.06 * math.copysign(1, math.sin(cr))) for cr in corners if a0 < (cr % (2 * math.pi)) < a1]
        _prism_hull(A, P + f"/WallVis/W{k:02d}", [W(*xy) for xy in loc], zb_vis, zt - 0.0002, body)
    for sx in (-1, 1):
        A.prism(P + f"/Stub{'P' if sx > 0 else 'M'}", (*W(0.0, sx * 0.085), BENCH_Z + 0.035), 0.022, 0.05, body, 24, axis="Y")
        A.prism(P + f"/Flange{'P' if sx > 0 else 'M'}", (*W(0.0, sx * 0.11), BENCH_Z + 0.035), 0.034, 0.012, mach, 24, axis="Y")
    # colliders: the block below the deepest groove/notch, the rim around the recess, the recess wall, the seat face
    zb_core = zf - NOTCH_EXTRA - 0.004
    _prism_hull(A, P + "/CoreCol", [W(-0.07, -0.06), W(0.07, -0.06), W(0.07, 0.06), W(-0.07, 0.06)], bz0, zb_core, None, pm, invisible=True)
    # rim outside the recess: 36 segments, each ONE hull of wall and 0.8 mm mouth chamfer. As two stacked hulls, the seam 0.8 mm
    # below the top kicked a cover that slid up along the wall sideways (up to 600 N, about one lift in five): the cup lost it
    half = math.pi / 36
    for k in range(36):
        am = 2 * math.pi * k / 36
        prof = [(RECESS_R / math.cos(half), zs), (RECESS_R / math.cos(half), zt - 0.0008), ((RECESS_R + 0.0008) / math.cos(half), zt), (0.075, zs), (0.075, zt)]
        h = A.hull(P + f"/RecessWall/Seg{k:02d}", [[cx + r * math.cos(a), cy + r * math.sin(a), z] for a in (am - half, am + half) for r, z in prof], None)
        A.make_collider(h, pm, .00015); UsdGeom.Imageable(h).MakeInvisible()
    # seat face (z_seat) from the groove outer radius to the recess wall, with the notch cut out (body angle 0)
    nh = g["notch"]["half_deg"]; n = 36; step = 360.0 / n
    for k in range(n):
        a0, a1 = -180.0 + k * step, -180.0 + (k + 1) * step
        in_notch = (a1 > -nh - 1e-6 and a0 < nh + 1e-6)
        r0 = NOTCH_R1 if in_notch else GR_RO
        lo = _sector(cx, cy, yaw, r0, RECESS_R + 0.002, a0, a1); hi = _sector(cx, cy, yaw, r0 + (0.0 if in_notch else CH), RECESS_R + 0.002, a0, a1)
        h = A.hull(P + f"/Seat/S{k:02d}", [[x, y, z] for x, y in lo for z in (zb_core, zs - CH)] + [[x, y, zs] for x, y in hi], None)
        A.make_collider(h, pm, .0002); UsdGeom.Imageable(h).MakeInvisible()
    # groove floor: one disc (r <= NOTCH_R0) at zf + 18 sectors NOTCH_R0..GR_RO+1 mm (the notch sector is NOTCH_EXTRA lower
    # and reaches NOTCH_R1)
    h = A.hull(P + "/GrooveFloor/Disc", [[cx + x, cy + y, z] for x, y in _poly(NOTCH_R0, 48) for z in (zb_core, zf)], None)
    A.make_collider(h, pm, .0003); UsdGeom.Imageable(h).MakeInvisible()
    for k in range(18):
        a0, a1 = -180.0 + 20.0 * k, -180.0 + 20.0 * (k + 1)
        if a1 > -nh - 1e-6 and a0 < nh + 1e-6:
            continue
        _prism_hull(A, P + f"/GrooveFloor/F{k:02d}", _sector(cx, cy, yaw, NOTCH_R0 - 0.0005, GR_RO + 0.001, a0, a1), zb_core, zf, None, pm, offset=.0003, invisible=True)
    for k, (a0, a1) in enumerate(((-10.0, -nh), (-nh, nh), (nh, 10.0))):
        notch = (a0, a1) == (-nh, nh)
        _prism_hull(A, P + f"/NotchFloor/F{k}", _sector(cx, cy, yaw, NOTCH_R0 - 0.0005, (NOTCH_R1 if notch else GR_RO + 0.001), a0, a1),
                    zb_core, zf - (NOTCH_EXTRA if notch else 0.0), None, pm, offset=.0003, invisible=True)
    # island inside the groove, up to the seat face: 12 wedges of 6 facets. As one 72-gon hull (216 points) PhysX simplified it
    # to 64, and at some valve yaws its top stood 0.15 mm proud: the closed cover rocked on that one point
    for k in range(12):
        arc = [math.radians(30.0 * k + 5.0 * i) for i in range(7)]
        h = A.hull(P + f"/Island/W{k:02d}", [[cx + r * math.cos(a), cy + r * math.sin(a), z] for a in arc for r, z in ((GR_RI, zb_core), (GR_RI, zs - CH), (GR_RI - CH, zs))] + [[cx, cy, zb_core], [cx, cy, zs]], None)
        A.make_collider(h, pm, .0002); UsdGeom.Imageable(h).MakeInvisible()
    # visuals of the machined seat: seat face ring, groove (dark), notch (dark), island face
    dark = A.mat("GrooveDark", (.08, .08, .09), .6, .3)
    _ring_visual(A, P + "/SeatFaceVis", cx, cy, NOTCH_R1, RECESS_R, zs + 0.0001, mach)
    _ring_visual(A, P + "/SeatFaceInnerVis", cx, cy, GR_RO, NOTCH_R1, zs + 0.0001, mach, span=(yaw + nh, yaw + 360.0 - nh))   # open over the notch
    _ring_visual(A, P + "/GrooveVis", cx, cy, GR_RI, NOTCH_R0, zf + 0.0001, dark)
    _ring_visual(A, P + "/GrooveOuterVis", cx, cy, NOTCH_R0, GR_RO, zf + 0.0001, dark, span=(yaw + nh, yaw + 360.0 - nh))
    _ring_visual(A, P + "/IslandVis", cx, cy, 0.0, GR_RI, zs + 0.0001, mach)
    _prism_hull(A, P + "/NotchVis", _sector(cx, cy, yaw, NOTCH_R0, NOTCH_R1, -nh, nh), zf - NOTCH_EXTRA, zf - NOTCH_EXTRA + 0.0002, dark)
    for nm, (r0, r1, a0, a1) in {"L": (GR_RO, NOTCH_R1, nh, nh + 0.3), "R": (GR_RO, NOTCH_R1, -nh - 0.3, -nh), "End": (NOTCH_R1, NOTCH_R1 + 0.0002, -nh, nh)}.items():
        _prism_hull(A, P + f"/NotchWallVis{nm}", _sector(cx, cy, yaw, r0, r1, a0, a1), zf - NOTCH_EXTRA, zs, dark)
    # the block's top face around the recess (visual)
    _ring_visual(A, P + "/TopFaceVis", cx, cy, RECESS_R + 0.0008, 0.0595, zt + 0.0001, body)
    return {"valve": P}


def _ring_visual(A, path, cx, cy, r0, r1, z, mat, n=72, span=(0.0, 360.0)):
    pts, faces = [], []; s0, s1 = map(math.radians, span)
    for k in range(n):
        a0, a1 = s0 + (s1 - s0) * k / n, s0 + (s1 - s0) * (k + 1) / n
        q = [[cx + r0 * math.cos(a0), cy + r0 * math.sin(a0)], [cx + r1 * math.cos(a0), cy + r1 * math.sin(a0)],
             [cx + r1 * math.cos(a1), cy + r1 * math.sin(a1)], [cx + r0 * math.cos(a1), cy + r0 * math.sin(a1)]]
        i0 = len(pts); pts += [[x, y, z] for x, y in q]; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    return A.mesh(path, pts, faces, mat, 0.05)


# ------------------------------------------------------------------------------------------------ screws (declared)
def _hex(af, n_phase=0.0):
    rc = af / 2 / math.cos(math.pi / 6)
    return [[rc * math.cos(math.radians(60 * k + n_phase)), rc * math.sin(math.radians(60 * k + n_phase))] for k in range(6)]


def add_screws(A, spec):
    """Two socket-head screws, each the link of a fixed-base articulation: revolute joint (z), angular drive with
    stiffness 0, damping, max torque = friction torque (Coulomb friction), one-sided stop at the seat (tightening)."""
    st = A.stage; sc = spec["screws"]; v = spec["valve"]; zt = v["top_z"]
    steel = A.mat("ScrewBlack", (.06, .06, .07), .35, .8)
    pm = A.pmat("screw_steel", .35, .30)
    out = []
    for k in range(2):
        sx, sy = screw_xy(spec, k)
        PM = ROOT + f"/Mech/Screw{k}"
        z_top = zt - 0.0005; z_bot = z_top - HEAD_H
        base = _fixed_base_articulation(A, PM, (sx, sy, z_bot - 0.004))
        PL = PM + "/Head"
        hy = sc["slot_yaw_deg"][k]
        hp = S._rigid(A, PL, (sx, sy, z_top), hy, SCREW_MASS)               # head frame yaw = slot yaw (slot along local y)
        # screw link = head + shank; explicit inertia: with the 4 g / 5e-8 kg m2 of the bare head, blade contacts on the
        # slot walls saturated at ~13 N (0.05 N m) against the heavy hand and the blade sank through the wall
        UsdPhysics.MassAPI(hp).CreateDiagonalInertiaAttr(Gf.Vec3f(SCREW_INERTIA, SCREW_INERTIA, SCREW_INERTIA))
        # head collider (head frame): two half-cheese pieces either side of the slot (0.3 mm chamfer at the slot mouth)
        # + the floor under the slot
        w2 = SLOT_W / 2
        for side in (-1, 1):
            arc = [[side * abs(HEAD_R * math.cos(a)), HEAD_R * math.sin(a)] for a in np.linspace(-math.pi / 2, math.pi / 2, 13)]
            arc = [[x, y] for x, y in arc if abs(x) >= w2]
            lo = [[side * w2, -math.sqrt(HEAD_R ** 2 - w2 ** 2)], [side * w2, math.sqrt(HEAD_R ** 2 - w2 ** 2)]] + arc
            hi = [[side * (w2 + SLOT_CH), -math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)], [side * (w2 + SLOT_CH), math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)]] + [[x, y] for x, y in arc if abs(x) >= w2 + SLOT_CH]
            pts = [[x, y, z] for x, y in lo for z in (-HEAD_H, -SLOT_CH)] + [[x, y, 0.0] for x, y in hi]
            h = A.hull(PL + f"/Col/Half{'P' if side > 0 else 'M'}", pts, None); A.make_collider(h, pm, .0003); UsdGeom.Imageable(h).MakeInvisible()
        fl = A.hull(PL + "/Col/Floor", [[x, y, z] for x, y in _poly(HEAD_R, 24) for z in (-HEAD_H, -SLOT_D)], None)
        A.make_collider(fl, pm, .0003); UsdGeom.Imageable(fl).MakeInvisible()
        # visual: cheese head with a dark slot
        A.prism(PL + "/Vis", (0, 0, -HEAD_H / 2), HEAD_R, HEAD_H, steel, 36)
        A.box(PL + "/VisSlot", (0, 0, -SLOT_D / 2 + 0.0001), (SLOT_W, 2 * HEAD_R - 0.0002, SLOT_D), A.mat("SlotDark", (.02, .02, .02), .7), .00005)
        PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(PL)).CreateEnableSpeculativeCCDAttr(True)
        jt = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
        jt.CreateBody0Rel().SetTargets([base]); jt.CreateBody1Rel().SetTargets([PL])
        jt.CreateAxisAttr("Z")
        qh = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(hy)).GetQuat()
        jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(HEAD_H + 0.004))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(float(qh.GetReal()), *map(float, qh.GetImaginary())))
        jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        jt.CreateCollisionEnabledAttr(False)
        lo, hi = (-0.3, 7200.0) if sc["thread_hand"][k] == "right" else (-7200.0, 0.3)
        jt.CreateLowerLimitAttr(float(lo)); jt.CreateUpperLimitAttr(float(hi))   # seated: no turning in the tightening direction
        drv = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
        drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(20.0)
        drv.CreateMaxForceAttr(float(sc["friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
        # visual shank stub below the cover slot
        A.prism(PM + "/ShankVis", (sx, sy, z_bot - 0.004), 0.0025, 0.008, steel, 16)
        out.append(PL)
    return out


# ------------------------------------------------------------------------------------------------ cover (part)
def add_cover(A, spec):
    """Bonnet cover: dynamic disc Ø90 x 8 with two open slots for the screw heads; collider = inner 64-gon disc +
    outer annulus sectors (slots left open). Paper label (collider named Label) at a hidden spot. Clamped at start."""
    st = A.stage; v = spec["valve"]; cv = spec["cover"]; cx, cy = v["center_xy"]; yaw = v["yaw_deg"]
    zs = v["seat_z"]; zc = zs + COVER_T / 2 + 0.0001
    PC = PARTS["cover"]
    S._rigid(A, PC, (cx, cy, zc), yaw, cv["mass"])
    PhysxSchema.PhysxRigidBodyAPI(st.GetPrimAtPath(PC)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("cover_steel", cv["mu"], cv["mu"] - .05)
    steel = A.mat("CoverSteel", (.62, .64, .66), .28, 1.)
    h2 = COVER_T / 2; r_in = SCREW_R - HEAD_R - 0.0012
    disc = A.hull(PC + "/Col/Core", [[x, y, z] for x, y in _poly(r_in, 48) for z in (-h2, h2)], steel)
    A.make_collider(disc, pm, .0002)
    sh = cv["slot_half_deg"]
    for nm, (a0, a1) in (("E", (-90.0 + sh, 90.0 - sh)), ("W", (90.0 + sh, 270.0 - sh))):
        arc = [[COVER_R * math.cos(math.radians(a)), COVER_R * math.sin(math.radians(a))] for a in np.linspace(a0, a1, 25)]
        h = A.hull(PC + f"/Col/{nm}", [[x, y, z] for x, y in arc + [[0.0, 0.0]] for z in (-h2, h2)], steel)
        A.make_collider(h, pm, .0002)
    lab = cv["label"]; lx, ly = lab["xy_local"]; sx_, sy_ = lab["size"]
    paper = A.mat("LabelPaper", (.93, .92, .86), .9)
    lb = A.box(PC + "/Label", (lx, ly, h2 + 0.0001), (sx_, sy_, 0.0002), paper, .00005)
    A.make_collider(A.stage.GetPrimAtPath(PC + "/Label"), A.pmat("paper", .5, .45), .0002)
    for i, yy in enumerate((0.012, 0.006, 0.0, -0.006)):
        A.box(PC + f"/LabelText{i}", (lx, ly + yy, h2 + 0.00022), (sx_ * (0.7 if i else 0.8), 0.0018, 0.00002), A.mat("LabelInk", (.1, .1, .12), .8), .00001)
    A.box(PC + "/LabelTextRed", (lx, ly - 0.013, h2 + 0.00022), (sx_ * 0.6, 0.004, 0.00002), A.mat("LabelInkRed", (.6, .06, .05), .8), .00001)
    # declared clamp: cover held to the world while the screws are tight
    cj = UsdPhysics.FixedJoint.Define(st, CLAMP)
    cj.CreateBody1Rel().SetTargets([PC])
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw)).GetQuat()
    cj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(cx), float(cy), float(zc))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return {"cover": PC, "clamp": CLAMP}


# ------------------------------------------------------------------------------------------------ gaskets (parts)
def _gasket(A, path, xyz, yaw, spec, mat):
    g = spec["gasket"]
    S._rigid(A, path, xyz, yaw, g["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(path)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("gasket_rubber", g["mu"], g["mu"] - .1)
    n = 24; h2 = g["t"] / 2
    for k in range(n):
        poly = _sector(0.0, 0.0, 0.0, g["r_in"] / math.cos(math.pi / n), G_RO_COL, 360.0 * k / n, 360.0 * (k + 1) / n, n=1)
        h = A.hull(path + f"/Col/S{k:02d}", [[x, y, z] for x, y in poly for z in (-h2, h2)], None)
        A.make_collider(h, pm, .00015); UsdGeom.Imageable(h).MakeInvisible()
    pts, faces = [], []
    m = 96
    for k in range(m):
        a0, a1 = 2 * math.pi * k / m, 2 * math.pi * (k + 1) / m
        for (ra, rb_, za, zb) in ((g["r_in"], g["r_out"], h2, h2), (g["r_out"], g["r_in"], -h2, -h2)):
            q = [[ra * math.cos(a0), ra * math.sin(a0), za], [rb_ * math.cos(a0), rb_ * math.sin(a0), zb],
                 [rb_ * math.cos(a1), rb_ * math.sin(a1), zb], [ra * math.cos(a1), ra * math.sin(a1), za]]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
        for r, sgn in ((g["r_out"], 1), (g["r_in"], -1)):
            q = [[r * math.cos(a0), r * math.sin(a0), -h2], [r * math.cos(a1), r * math.sin(a1), -h2], [r * math.cos(a1), r * math.sin(a1), h2], [r * math.cos(a0), r * math.sin(a0), h2]]
            if sgn < 0: q = q[::-1]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    A.mesh(path + "/Vis", pts, faces, mat, 0.05)


def add_gaskets(A, spec):
    v = spec["valve"]; g = spec["gasket"]; cx, cy = v["center_xy"]; zf = v["groove"]["floor_z"]
    _gasket(A, PARTS["old_gasket"], (cx, cy, zf + g["t"] / 2 + 0.0001), v["yaw_deg"], spec, A.mat("GasketOldBlack", (.04, .04, .045), .85))
    t = spec["tray"]; tx, ty = t["center_xy"]
    tray = A.mat("PartsTrayGrey", (.30, .32, .34), .55, .2); pin = A.mat("TrayPin", (.70, .70, .72), .3, 1.)
    pm = A.pmat("tray", .5, .45)
    A.box(ROOT + "/Tray/Base", (tx, ty, BENCH_Z + 0.006), (0.11, 0.11, 0.012), tray, .003)
    A.collider_box(ROOT + "/Tray/BaseCol", (tx, ty, BENCH_Z + 0.006), (0.11, 0.11, 0.012), pm)
    zt = t["top_z"]
    for k, a in enumerate(t["pin_angles_deg"]):
        ar = math.radians(a + t["gasket_yaw_deg"]); px, py = tx + 0.026 * math.cos(ar), ty + 0.026 * math.sin(ar)
        h = _prism_hull(A, ROOT + f"/Tray/Pin{k}", [(px + p[0], py + p[1]) for p in _poly(t["pin_r"], 12)], zt, zt + t["pin_h"], pin, pm)
    _gasket(A, PARTS["new_gasket"], (tx, ty, zt + t["pin_h"] + g["t"] / 2 + 0.0001), t["gasket_yaw_deg"], spec, A.mat("GasketNewGreen", (.10, .42, .18), .7))
    return {"old": PARTS["old_gasket"], "new": PARTS["new_gasket"]}


def add_bin(A, spec):
    b = spec["bin"]; bx, by = b["center_xy"]; ix, iy = b["inner"]; h = b["wall_h"]; w = 0.004
    red = A.mat("ScrapBinRed", (.62, .12, .08), .5, .2); pm = A.pmat("bin", .5, .45)
    A.box(ROOT + "/Bin/Floor", (bx, by, BENCH_Z + 0.002), (ix + 2 * w, iy + 2 * w, 0.004), red, .001)
    A.collider_box(ROOT + "/Bin/FloorCol", (bx, by, BENCH_Z + 0.002), (ix + 2 * w, iy + 2 * w, 0.004), pm)
    for nm, c, sz in (("N", (bx, by + iy / 2 + w / 2), (ix + 2 * w, w)), ("S", (bx, by - iy / 2 - w / 2), (ix + 2 * w, w)),
                      ("E", (bx + ix / 2 + w / 2, by), (w, iy)), ("W", (bx - ix / 2 - w / 2, by), (w, iy))):
        A.box(ROOT + f"/Bin/Wall{nm}", (c[0], c[1], BENCH_Z + 0.004 + h / 2), (sz[0], sz[1], h), red, .001)
        A.collider_box(ROOT + f"/Bin/Wall{nm}Col", (c[0], c[1], BENCH_Z + 0.004 + h / 2), (sz[0], sz[1], h), pm)
    A.box(ROOT + "/Bin/Sign", (bx, by - iy / 2 - w - 0.0005, BENCH_Z + 0.030), (0.05, 0.001, 0.018), A.mat("SignWhite", (.92, .92, .9), .6), .0003)
    return {"bin": ROOT + "/Bin"}


def add_lights(A, spec):
    rects = [("ShopA", (-0.1, 0.0, 2.9), (1.2, 0.3), 1700., 5600.), ("ShopB", (1.1, 0.0, 2.9), (1.2, 0.3), 1500., 5600.),
             ("KeyFront", (1.7, 1.3, 2.0), (1.0, 0.8), 600., 4600.), ("FillLeft", (0.6, -1.4, 1.6), (0.8, 0.6), 250., 6000.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 450., 140.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Mech/Screw" in p: return "screw" + p.split("/Mech/Screw")[1][0]
    if "/Valve/" in p or p.endswith("/Valve"): return "valve"
    if "/Tray/" in p: return "tray"
    if "/Bin/" in p: return "bin"
    if "/Bench/" in p: return "bench"
    return None


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _state(env):
    st = getattr(env, "_valve", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        heads = []
        for k in range(2):
            h = SingleRigidPrim(prim_path=ROOT + f"/Mech/Screw{k}/Head", name=f"valve_screw{k}"); h.initialize(); heads.append(h)
        y0 = [_yaw(np.asarray(h.get_world_pose()[1], float)) for h in heads]
        st = env._valve = {"heads": heads, "prev": y0, "acc": [0.0, 0.0], "max": [0.0, 0.0], "clamp": True, "clamp_path": CLAMP, "n_clamp": 0, "released_once": False}
    return st


def screw_angles(env):
    """Loosening progress per screw (deg, hand-aware: >= 720 = backed out, <= 30 = at the seat). st["acc"] keeps the
    raw head rotation (counter-clockwise from above positive), which is what observe() reports."""
    st = _state(env)
    for k, h in enumerate(st["heads"]):
        y = _yaw(np.asarray(h.get_world_pose()[1], float))
        st["acc"][k] += (y - st["prev"][k] + 180.0) % 360.0 - 180.0; st["prev"][k] = y
        st["max"][k] = max(st["max"][k], hand_sign(env.spec, k) * st["acc"][k])
    return [hand_sign(env.spec, k) * st["acc"][k] for k in range(2)]


def cover_seated(env, tol_mm=0.4, tol_deg=4.0):
    sp = env.spec; v = sp["valve"]; c = env.part_state("cover")
    p = np.array(c["pos"]); q = c["quat_wxyz"]
    lat = math.hypot(p[0] - v["center_xy"][0], p[1] - v["center_xy"][1]) * 1000
    dz = (p[2] - COVER_T / 2 - v["seat_z"]) * 1000
    w, x, y, z = q; tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
    dyaw = (_yaw(q) - v["yaw_deg"] + 180.0) % 360.0 - 180.0
    dyaw = min(abs(dyaw), abs(abs(dyaw) - 180.0))         # the cover is symmetric under a half turn
    return bool(lat <= 1.0 and abs(dz) <= tol_mm and tilt < 1.0 and dyaw <= tol_deg), {"lat_mm": lat, "dz_mm": dz, "tilt_deg": tilt, "dyaw_deg": dyaw}


def extra_state(env):
    """30 Hz: screw angles; declared clamp release (both screws loosened >= 720 deg) / re-engage (cover seated and both
    screws back within 30 deg of their seat)."""
    st = _state(env); acc = screw_angles(env)
    if st["clamp"] and all(a >= LOOSE_DEG for a in acc):
        UsdPhysics.Joint(env.stage.GetPrimAtPath(st["clamp_path"])).CreateJointEnabledAttr().Set(False)
        st["clamp"] = False; st["released_once"] = True
        env.event("cover_clamp_released", screws_deg=[round(a, 1) for a in acc], label="declared: both screws backed out (>= 2 turns)")
    elif (not st["clamp"]) and st["released_once"] and all(a <= TIGHT_DEG for a in acc):
        ok, d = cover_seated(env)
        if ok:
            c = env.part_state("cover"); st["n_clamp"] += 1
            path = CLAMP + f"_{st['n_clamp']}"
            cj = UsdPhysics.FixedJoint.Define(env.stage, path)
            cj.CreateBody1Rel().SetTargets([PARTS["cover"]])
            p = c["pos"]; q = c["quat_wxyz"]
            cj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, p))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q[0]), float(q[1]), float(q[2]), float(q[3])))
            cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
            st["clamp"] = True; st["clamp_path"] = path
            env.event("cover_clamp_engaged", screws_deg=[round(a, 1) for a in acc], seat={k: round(v, 3) for k, v in d.items()},
                      label="declared: cover seated and both screws tightened to their seat")
    return {"screw_deg": [round(a, 2) for a in acc], "screw_raw_deg": [round(a, 2) for a in st["acc"]], "screw_max_deg": [round(a, 2) for a in st["max"]], "clamp": bool(st["clamp"]),
            "clamp_released_once": bool(st["released_once"])}


def hud(env):
    try:
        st = getattr(env, "_valve", None)
        if st is None: return ""
        a = [hand_sign(env.spec, k) * st["acc"][k] for k in range(2)]; hh = "/".join(h[0].upper() for h in env.spec["screws"]["thread_hand"])
        return (f"Measured: screws loosened {a[0]:+.0f}° / {a[1]:+.0f}° ({hh}-hand; released at ≥ 720°, tight within 30° of the seat) · "
                f"cover clamp {'ON' if st['clamp'] else 'released'}")
    except Exception:
        return ""


def pip_focus(env):
    v = env.spec["valve"]; return np.array([v["center_xy"][0], v["center_xy"][1], v["top_z"] + 0.01])


def privileged_observation(env):
    sp = env.spec; v = sp["valve"]; sc = sp["screws"]; o = {"objects": {}, "fixtures": {}}
    for k in PARTS:
        s = env.part_state(k)
        o["objects"][k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist()}
    o["objects"]["cover"].update(size_m={"diameter": 2 * COVER_R, "thickness": COVER_T},
                                 note="pos = centre; local z up; two open slots for the screw heads along the cover's local +-y; a paper label is stuck on its top (position not reported)")
    for k in ("old_gasket", "new_gasket"):
        o["objects"][k].update(size_m={"inner_diameter": 2 * G_RI, "outer_diameter": 2 * G_RO, "thickness": G_T}, note="flat rubber ring; pos = centre, local z = ring axis")
    st = getattr(env, "_valve", None)
    heads = []
    for k in range(2):
        if st is not None:
            p, q = st["heads"][k].get_world_pose(); p = np.asarray(p, float); hy = _yaw(np.asarray(q, float))
        else:
            sx, sy = screw_xy(sp, k); p = np.array([sx, sy, v["top_z"] - 0.0005]); hy = sc["slot_yaw_deg"][k]
        heads.append({"head_top_center_xyz": np.round(p, 5).tolist(), "slot_yaw_deg": round(hy, 2), "head_diameter_m": 2 * HEAD_R,
                      "slot_width_m": SLOT_W, "slot_depth_m": SLOT_D, "turned_deg": round((st["acc"][k] if st else 0.0), 1),
                      "note": "turned_deg = head rotation since the start, counter-clockwise seen from above positive; the thread hand "
                              "(right: loosens counter-clockwise, left: clockwise) is not reported; the slot runs along slot_yaw_deg + 90 deg; turned the tightening way the screw is at its seat"})
    o["fixtures"] = {
        "valve": {"axis_xy": [round(x, 5) for x in v["center_xy"]], "yaw_deg": round(v["yaw_deg"], 3), "top_z": round(v["top_z"], 5),
                  "cover_seat_z": round(v["seat_z"], 5), "recess_diameter_m": 2 * RECESS_R,
                  "groove": {"inner_diameter_m": 2 * GR_RI, "outer_diameter_m": 2 * GR_RO,
                             "note": "gasket groove in the seat face; its depth differs from scene to scene (2.6-3.0 mm); a removal notch (about 5 mm wide, 3.2 mm deeper than the groove, from 25.5 to 36 mm from the axis) "
                                     "cuts through its outer wall at the valve's local +x direction"},
                  "notch_center_xy": [round(x, 5) for x in body_to_world(sp, [(NOTCH_R0 + NOTCH_R1) / 2, 0.0])]},
        "screws": heads,
        "parts_tray": {"center_xy": [round(x, 5) for x in sp["tray"]["center_xy"]], "top_z": sp["tray"]["top_z"], "note": "new gasket lies on three pins (8 mm tall)"},
        "scrap_bin": {"center_xy": [round(x, 5) for x in sp["bin"]["center_xy"]], "inner_size_m": sp["bin"]["inner"], "floor_z": sp["bin"]["floor_z"], "wall_height_m": sp["bin"]["wall_h"]},
        "bench_top_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
        "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"],
        "cover_clamp": ("engaged" if (st is None or st["clamp"]) else "released")}
    return o


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance bench would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "valve": ((0.65, 0.19, 1.02), (0.50, 0.02, 0.87), 38.0),
        "valve_top": ((0.52, 0.03, 1.09), (0.50, 0.02, 0.87), 28.0),   # from above: the whole cover, wherever the seed puts the valve
        "tray_and_bin": ((0.98, 0.0, BENCH_Z + 0.42), (0.36, 0.0, BENCH_Z + 0.02), 23.0),
    }
