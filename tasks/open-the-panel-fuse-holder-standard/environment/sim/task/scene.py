"""Scene module of the RoboDIY Exam task open-the-panel-fuse-holder.

Open the fuse holder in the amplifier's rear panel and put its cap, with the fuse, in the parts tray.

An electronics service cell in a warehouse bay (the ESD bench of the DIP-switch task). A power amplifier (260 x 340 x
90 mm) lies on its back on the bench, its rear panel up: a mains inlet, a fan grille, jacks and, near its front left
corner, a panel-mount fuse holder. Its bezel (20 mm across) stands 3 mm proud of the panel; the holder's cap (13.6 mm
across) sits 7 mm down the bezel's 14.4 mm bore, too deep for a fingertip's corner or edge to touch it. A screwdriver
slot (2.4 x 9 mm, 2.5 mm deep) is cut across the cap's top, turned differently from scene to scene. It is a
push-and-turn bayonet: pushed down at least 2 mm (against a spring, hidden: 2-4 N per mm, 3 mm of travel) it turns
counter-clockwise (seen from above; how hard is hidden: 0.08-0.15 N m); once turned 10 deg it no longer needs the
push; at 85 deg its spring pops it 16 mm up, 9 mm out of the bezel, and it can be pulled out with the 5x20 mm fuse in
its carrier under it (33 mm long in all). A parts tray stands on the bench in front of the amplifier.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool
or the cap can touch is a real PhysX collider (the bench, the amplifier's case round the holder's bore, the bezel, the
bores, the tray: static; the cap: a rigid body); the bay around the cell is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the bayonet, a D6 joint world -> cap whose frames are turned
so that its x axis is world z: along x (world z) -3 mm (pushed) to +17 mm, with a linear spring drive (hidden
stiffness) toward 0; turning about x 0 to 90 deg, with an angular drive (velocity target 0, damping 1e4) whose force
cap the runtime hook switches between 1000 N m (locked) and the hidden turning torque (unlocked: pushed 2 mm or turned
10 deg); every other axis locked. At 85 deg the hook moves the spring drive's target to +16 mm (the cap pops up); once it
is up, the hook switches on a ledge under its head (a static ring 0.7 mm below where it stands), so that a cap that is
let go of again stays up as on its spring; once the cap is pulled 0.8 mm further up, it lowers the joint's break force to
6 N: it comes out.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "open-the-panel-fuse-holder"
TITLE = "Open the panel fuse holder"
GOAL = "Open the fuse holder in the amplifier's rear panel and put its cap, with the fuse, in the parts tray."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 74000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · bayonet = declared joint (its spring and torque hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how stiff the cap's spring is and how hard it turns."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.30), (0.42, -0.05, 0.84), 30.0)
PIP_OFF = (0.10, -0.12, 0.08)
PIP_FOCAL = 60.0
PARTS = {"cap": ROOT + "/Cap"}
SEALABLE = {"cap": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
BAYONET_J = ROOT + "/Mech/Bayonet"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

AMP = (0.26, 0.34, 0.090)                     # the amplifier on its back: x, y, height (its rear panel up)
HOLDER_LOCAL = (-0.070, -0.110)               # the fuse holder on the panel (amplifier frame, from its middle)
BEZEL_R, BEZEL_H = 0.010, 0.003               # the bezel: outer radius, proud of the panel
BORE_R = 0.0072                               # the cap's bore (and the bezel's opening)
FUSE_BORE_R = 0.0040                          # the fuse's bore under it
CAP_R, CAP_H = 0.0068, 0.012                  # the cap's head
RECESS = 0.007                                # the cap's top below the bezel's top (closed)
SLOT = (0.009, 0.0024, 0.0025)                # the slot: along (cap x), across, deep
FUSE_R, FUSE_L = 0.0026, 0.021                # the 5x20 fuse in its carrier under the head
CAP_MASS = 0.020
PUSH, UNLOCK_MM, UNLOCK_DEG, POP_DEG, POP_UP = 0.003, 2.0, 10.0, 85.0, 0.016
TURN_MAX, UP_MAX = 90.0, 0.017
LOCK_NM, PULL_N = 1000.0, 6.0
LEDGE_UP, LEDGE_N = 0.0153, 24                # the ledge that carries the popped cap: the cap's height on it; its segments
TORQUE = (0.08, 0.15)                         # the bayonet's turning torque (N m; hidden)
SPRING = (2000.0, 4000.0)                     # its spring (N/m; hidden)
MU_CAP = 0.8                                  # the cap (knurled)
TRAY = (0.080, 0.080, 0.003, 0.016)           # the parts tray: outside x, y; floor; walls' height above the floor


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    ax, ay = 0.47 + j(0.015), 0.04 + j(0.020)
    slot_yaw = j(30.0)
    tx, ty = 0.36 + j(0.010), -0.25 + j(0.010)
    torque = float(rng.uniform(*TORQUE)); spring = float(rng.uniform(*SPRING))       # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    panel = BT + AMP[2]; top = panel + BEZEL_H
    hx, hy = ax + HOLDER_LOCAL[0], ay + HOLDER_LOCAL[1]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": top + 0.06,
        "amp": {"center_xy": r5([ax, ay]), "size": list(AMP), "panel_z": round(panel, 5)},
        "holder": {"xy": r5([hx, hy]), "bezel": [BEZEL_R, BEZEL_H], "top_z": round(top, 5), "bore_r": BORE_R, "fuse_bore_r": FUSE_BORE_R},
        "cap": {"xy": r5([hx, hy]), "top_z": round(top - RECESS, 5), "head": [CAP_R, CAP_H], "slot": list(SLOT), "slot_yaw_deg": round(slot_yaw, 3),
                "fuse": [FUSE_R, FUSE_L], "mass": CAP_MASS, "push_m": PUSH, "unlock_mm": UNLOCK_MM, "unlock_deg": UNLOCK_DEG,
                "pop_deg": POP_DEG, "pop_up_m": POP_UP, "turn_max_deg": TURN_MAX, "torque_Nm": round(torque, 4), "spring_N_per_m": round(spring, 2)},
        "tray": {"center_xy": r5([tx, ty]), "size": list(TRAY), "floor_z": round(BT + TRAY[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cap.torque_Nm (how hard the cap turns)", "cap.spring_N_per_m (how stiff its push spring is)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only warehouse bay around the cell: concrete floor with yellow aisle markings, a painted block wall,
    steel shelving with totes and drums, a parts rack, high-bay lamp panels. No task collision."""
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
    # parts rack with small enclosures and DIN-rail boxes (visual)
    rack = A.mat("RackBlue", (.10, .24, .46), .45, .3); grey = A.mat("BoxGrey", (.62, .64, .61), .5)
    rx, ry = 1.30, 0.95
    A.box(P + "/Rack/Frame", (rx, ry, 0.70), (0.50, 1.10, 1.40), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Shelf{k}", (rx - 0.01, ry, 0.30 + 0.42 * k), (0.48, 1.06, 0.02), grey, .002)
        for m in range(3):
            A.box(P + f"/Rack/Box{k}_{m}", (rx - 0.02, ry - 0.34 + 0.34 * m, 0.40 + 0.42 * k), (0.30, 0.22, 0.17), grey, .003)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Aluminium-profile ESD workbench (1.26 x 1.24 m) with a grey-green ESD mat; the robot on a riser plate; a back upright
    with an LED bar and a work-instruction monitor."""
    P = ROOT + "/Bench"
    alu = A.mat("AluProfile", (.62, .64, .66), .32, .9)
    mat_esd = A.mat("ESDMat", (.085, .13, .125), .9)
    mdf = A.mat("WorktopEdge", (.16, .16, .17), .6)
    dark = A.mat("DarkPlastic", (.03, .03, .035), .55)
    x0, x1, y0, y1 = -0.34, 0.92, -0.52, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Worktop", (cx, cy, BT - 0.017), (W, D, 0.03), mdf, .003)
    A.box(P + "/ESDMat", (cx, cy, BT - 0.001), (W - 0.04, D - 0.04, 0.002), mat_esd, .0008, .5)
    A.collider_box(P + "/WorktopCollider", (cx, cy, BT - 0.016), (W, D, 0.032), A.pmat("esd_mat", .6, .5))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .03, x1 - .03]:
        for y in [y0 + .03, y1 - .03]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.032) / 2 + 0.03), (0.045, 0.045, BT - 0.062), alu, .004)
            A.prism(nm("Foot_", x, y), (x, y, 0.015), 0.03, 0.03, dark, 20)
    for y in [y0 + .03, y1 - .03]:
        A.box(nm("RailX_", y), (cx, y, 0.18), (W - 0.06, 0.045, 0.045), alu, .004)
        A.box(nm("TopRailX_", y), (cx, y, BT - 0.055), (W - 0.06, 0.045, 0.045), alu, .004)
    for x in [x0 + .03, x1 - .03]:
        A.box(nm("RailY_", x), (x, cy, 0.18), (0.045, D - 0.06, 0.045), alu, .004)
    A.box(P + "/LowerShelf", (cx, cy, 0.215), (W - 0.1, D - 0.1, 0.018), A.mat("ShelfGray", (.42, .44, .45), .7), .002)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    for y in [y0 + .06, y1 - .06]:
        A.box(nm("Upright_", y), (x0 + 0.02, y, BT + 0.62), (0.045, 0.045, 1.24), alu, .004)
    A.box(P + "/UprightTop", (x0 + 0.02, cy, BT + 1.24), (0.045, D - 0.08, 0.045), alu, .004)
    A.box(P + "/LEDBar", (x0 + 0.05, cy, BT + 1.20), (0.06, D - 0.2, 0.03), A.mat("LEDHousing", (.75, .76, .77), .4, .5), .003)
    A.box(P + "/LEDDiffuser", (x0 + 0.05, cy, BT + 1.184), (0.045, D - 0.22, 0.004), A.mat("LEDDiffuser", (.9, .9, .9), .3, 0, emissive=(6., 6., 6.2)), .001)
    # work-instruction monitor (visual): dark screen with three step rows
    M = ROOT + "/Monitor"; mx, my, mz = -0.30, 0.50, BT + 0.62
    A.box(M + "/Arm", (mx, my, mz - 0.18), (0.03, 0.03, 0.36), alu, .003)
    A.box(M + "/Housing", (mx + 0.03, my, mz), (0.03, 0.54, 0.32), A.mat("MonitorBlack", (.02, .02, .022), .45), .006)
    A.box(M + "/Screen", (mx + 0.0455, my, mz), (0.001, 0.51, 0.29), A.mat("ScreenBg", (.03, .05, .08), .3, 0, emissive=(.05, .09, .16)), .0002)
    for k, col in enumerate([(.3, 2.2, .5), (.3, 1.0, 2.4), (2.4, 1.9, .5)]):
        A.box(M + f"/Row{k}", (mx + 0.0465, my + 0.06, mz + 0.09 - 0.09 * k), (0.001, 0.30, 0.035), A.mat(f"ScreenRow{k}", (.1, .1, .1), .3, 0, emissive=(col[0] * .4, col[1] * .4, col[2] * .4)), .0002)
        A.box(M + f"/Dot{k}", (mx + 0.0465, my - 0.17, mz + 0.09 - 0.09 * k), (0.001, 0.05, 0.05), A.mat(f"ScreenDot{k}", (.1, .1, .1), .3, 0, emissive=col), .0002)
    return {"worktop_z": BT, "bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _circle(n, r, z, x=0.0, y=0.0, phase=0.0):
    return [[x + r * math.cos(phase + 2 * math.pi * k / n), y + r * math.sin(phase + 2 * math.pi * k / n), z] for k in range(n)]


def _ring(A, P, x, y, ri, ro, z0, z1, pm, n=24, mat=None, invisible=True):
    """n convex segments of a ring (inner faces at ri, outer at ro)."""
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c_, s_ = math.cos(a + da), math.sin(a + da)
            for rr in (ri / math.cos(half), ro / math.cos(half)):
                for z in (z0, z1):
                    pts.append([x + rr * c_, y + rr * s_, z])
        h = A.hull(f"{P}/Seg{k:02d}", pts, mat); A.make_collider(h, pm, .0004)
        if invisible:
            UsdGeom.Imageable(h).MakeInvisible()


def _skin(A, P, loops, mat):
    """A drawn surface (no collider) through closed loops of equally many points, each joined to the next."""
    n = len(loops[0]); pts = [p for lp in loops for p in lp]; faces = []
    for i in range(len(loops) - 1):
        for k in range(n):
            a, b = i * n + k, i * n + (k + 1) % n
            faces += [[a, b, b + n], [a, b + n, a + n]]
    return A.mesh(P, pts, faces, mat, double=True)


def _plate(A, P, lo, hi, x, y, r, bevel, mat):
    """A drawn box lo..hi with a round hole (radius r, at x, y) from top to bottom."""
    inset = [(lo[0] + b, lo[1] + b, hi[0] - b, hi[1] - b) for b in (0.0, bevel)]
    an = sorted({round(2 * math.pi * k / 48, 6) for k in range(48)} |
                {round(math.atan2(cy - y, cx - x) % (2 * math.pi), 6) for x0, y0, x1, y1 in inset for cx in (x0, x1) for cy in (y0, y1)})

    def rect(box, z):
        out = []
        for a in an:
            c, s = math.cos(a), math.sin(a)
            d = min(((box[2] if c > 0 else box[0]) - x) / c if abs(c) > 1e-9 else 1e9, ((box[3] if s > 0 else box[1]) - y) / s if abs(s) > 1e-9 else 1e9)
            out.append([x + d * c, y + d * s, z])
        return out
    hole = lambda z: [[x + r * math.cos(a), y + r * math.sin(a), z] for a in an]   # noqa: E731
    return _skin(A, P, [hole(lo[2]), rect(inset[0], lo[2]), rect(inset[0], hi[2] - bevel), rect(inset[1], hi[2]), hole(hi[2]), hole(lo[2])], mat)


def _disc_part(n, r, z0, z1, keep):
    pts = []
    for k in range(2 * n):
        a = 2 * math.pi * k / (2 * n); x, y = r * math.cos(a), r * math.sin(a)
        if keep(x, y):
            pts += [[x, y, z0], [x, y, z1]]
    return pts


def add_task(A, spec):
    """The amplifier (its case a static collider round a square well under the holder; the panel's furniture visual), the
    holder (bezel ring, the cap's bore, the fuse's bore and floor: static), the cap (a rigid body, origin = the middle of
    its top face, turned by slot_yaw_deg: the top layer round the slot in four pieces, the head under it, the
    fuse), the parts tray."""
    a = spec["amp"]; ax, ay = a["center_xy"]; panel = a["panel_z"]; X, Y, H = AMP
    hd = spec["holder"]; hx, hy = hd["xy"]; top = hd["top_z"]
    case = A.mat("AmpCaseBlack", (.05, .05, .055), .45, .4); alu = A.mat("PanelAlu", (.70, .72, .74), .35, .85)
    dark = A.mat("DarkPlastic2", (.03, .03, .035), .55); pm = A.pmat("amp_case", .5, .45)
    P = ROOT + "/Amp"
    w = 0.012                                                          # the well round the holder: 24 x 24 mm
    x0, x1, y0, y1 = ax - X / 2, ax + X / 2, ay - Y / 2, ay + Y / 2
    rh = BEZEL_R - 0.0005                                              # the drawn hole: its edge is under the bezel
    _plate(A, P + "/Case", (x0, y0, BT), (x1, y1, panel - 0.003), hx, hy, rh, .004, case)
    _plate(A, P + "/Panel", (x0 + 0.002, y0 + 0.002, panel - 0.003), (x1 - 0.002, y1 - 0.002, panel), hx, hy, rh, .001, alu)
    for n_, (cx_, cy_, sx, sy) in {"CaseA": ((x0 + hx - w) / 2, ay, hx - w - x0, Y), "CaseB": ((hx + w + x1) / 2, ay, x1 - hx - w, Y),
                                   "CaseC": (hx, (y0 + hy - w) / 2, 2 * w, hy - w - y0), "CaseD": (hx, (hy + w + y1) / 2, 2 * w, y1 - hy - w)}.items():
        A.collider_box(P + f"/{n_}", (cx_, cy_, BT + H / 2), (sx, sy, H), pm, .0005)
    ct = spec["cap"]["top_z"]                                          # the cap's top (closed)
    zf = ct - CAP_H - FUSE_L - PUSH - 0.003                            # the fuse bore's floor
    A.collider_box(P + "/WellFloor", (hx, hy, (BT + zf) / 2), (2 * w, 2 * w, zf - BT), pm, .0005)
    zh = ct - CAP_H - PUSH - 0.001                                     # the cap's bore ends here
    _ring(A, P + "/CapBore", hx, hy, BORE_R, 0.0175, zh, panel, pm)
    _ring(A, P + "/FuseBore", hx, hy, FUSE_BORE_R, 0.0175, zf, zh, pm)
    _ring(A, P + "/Bezel", hx, hy, BORE_R, BEZEL_R, panel, top, pm, n=24, invisible=False, mat=dark)
    _skin(A, P + "/BoreSkin", [_circle(48, r_, z_, hx, hy) for r_, z_ in ((BORE_R, panel), (BORE_R, zh), (FUSE_BORE_R, zh), (FUSE_BORE_R, zf), (1e-4, zf))], dark)
    zl = ct - CAP_H + LEDGE_UP                                         # the ledge under the popped cap's head: off until it has popped
    _ring(A, P + "/Ledge", hx, hy, 0.0050, 0.0085, zl - 0.002, zl, pm, n=LEDGE_N)
    for k in range(LEDGE_N):
        UsdPhysics.CollisionAPI(A.stage.GetPrimAtPath(f"{P}/Ledge/Seg{k:02d}")).GetCollisionEnabledAttr().Set(False)
    # the panel's furniture (visual)
    A.box(P + "/Inlet", (ax - 0.07, ay + 0.02, panel + 0.001), (0.030, 0.026, 0.002), dark, .001)
    A.box(P + "/InletPins", (ax - 0.07, ay + 0.02, panel + 0.0022), (0.020, 0.014, 0.0004), A.mat("InletHole", (.01, .01, .01), .8), .0001)
    A.prism(P + "/FanGrille", (ax + 0.05, ay + 0.06, panel + 0.0005), 0.042, 0.001, A.mat("FanGrille", (.12, .12, .13), .6, .5), 40)
    for k in range(4):
        A.prism(P + f"/Jack{k}", (ax + 0.07, ay - 0.10 + 0.025 * k, panel + 0.006), 0.005, 0.012,
                A.mat(f"Jack{k % 2}", ((.8, .1, .1) if k % 2 else (.85, .85, .85)), .4, .3), 16)
    for k, col in enumerate(((.75, .08, .08), (.05, .05, .05))):
        A.prism(P + f"/Post{k}", (ax - 0.01, ay - 0.13 + 0.03 * k, panel + 0.010), 0.006, 0.020, A.mat(f"Post{k}", col, .4), 16)
    A.box(P + "/FuseLabel", (hx + 0.020, hy, panel + 0.0003), (0.012, 0.022, 0.0006), A.mat("LabelWhite", (.92, .92, .9), .5), .0002)
    # the cap
    c = spec["cap"]; C = PARTS["cap"]
    S._rigid(A, C, (hx, hy, ct), float(c["slot_yaw_deg"]), CAP_MASS)
    knurl = A.pmat("cap_knurl", MU_CAP, MU_CAP)
    capm = A.mat("CapBlack", (.06, .06, .065), .25, .1); face = A.mat("CapFaceGrey", (.42, .43, .44), .6)   # the slot shows dark in it
    sx, sy, sd = SLOT[0] / 2, SLOT[1] / 2, SLOT[2]
    pieces = {"TopN": lambda x, y: y >= sy, "TopS": lambda x, y: y <= -sy,
              "TopE": lambda x, y: x >= sx and abs(y) <= sy + 0.001, "TopW": lambda x, y: x <= -sx and abs(y) <= sy + 0.001}
    cxx = math.sqrt(CAP_R ** 2 - sy ** 2)
    for n_, keep in pieces.items():
        pts = _disc_part(24, CAP_R, -sd, 0.0, keep)
        if n_ == "TopN":
            pts += [[x, sy, z] for x in (-cxx, cxx) for z in (-sd, 0.0)]; pts = [p for p in pts if p[1] >= sy - 1e-9]
        elif n_ == "TopS":
            pts += [[x, -sy, z] for x in (-cxx, cxx) for z in (-sd, 0.0)]; pts = [p for p in pts if p[1] <= -sy + 1e-9]
        else:
            s_ = 1 if n_ == "TopE" else -1
            pts += [[s_ * sx, y, z] for y in (-sy - 0.001, sy + 0.001) for z in (-sd, 0.0)]; pts = [p for p in pts if s_ * p[0] >= sx - 1e-9]
        h = A.hull(C + f"/{n_}", pts, face); A.make_collider(h, knurl, .0003)
    h = A.hull(C + "/SlotFloor", _circle(32, CAP_R - 0.0002, -sd - 0.0015) + _circle(32, CAP_R - 0.0002, -sd), capm)
    A.make_collider(h, knurl, .0003)
    h = A.hull(C + "/Head", _circle(32, CAP_R, -CAP_H) + _circle(32, CAP_R, -sd - 0.0015), capm); A.make_collider(h, knurl, .0003)
    A.box(C + "/SlotShade", (0.0, 0.0, -sd + 0.0002), (SLOT[0], SLOT[1], 0.0004), A.mat("SlotShade", (.01, .01, .01), .7), .0001)
    for k in range(12):                                                # knurl ribs (visual)
        t = 2 * math.pi * k / 12
        A.box(C + f"/Rib{k:02d}", (CAP_R * math.cos(t), CAP_R * math.sin(t), -CAP_H / 2), (0.0008, 0.0008, CAP_H - 0.002), capm, .0001)
    z0 = -CAP_H
    # opaque: the renderer draws a half-transparent fuse through the panel, as a black bar across the slot
    h = A.hull(C + "/Fuse", _circle(24, FUSE_R, z0 - FUSE_L) + _circle(24, FUSE_R, z0), A.mat("FuseGlass", (.80, .86, .88), .05, 0.0))
    A.make_collider(h, A.pmat("fuse_glass", .3, .25), .0003)
    for k, zc in enumerate((z0 - 0.0035, z0 - FUSE_L + 0.0035)):
        A.prism(C + f"/FuseEnd{k}", (0.0, 0.0, zc), FUSE_R + 0.0002, 0.007, A.mat("FuseEndMetal", (.80, .80, .78), .3, .9), 20)
    A.prism(C + "/FuseWire", (0.0, 0.0, z0 - FUSE_L / 2), 0.0003, FUSE_L - 0.014, A.mat("FuseWire", (.55, .5, .45), .4, .8), 8)
    # the parts tray
    t = spec["tray"]; tx, ty = t["center_xy"]; Tx, Ty, Tf, Tw = TRAY; tm = A.mat("TrayBlue", (.10, .25, .55), .5); pt = A.pmat("tray", .6, .5)
    A.box(ROOT + "/Tray/Floor", (tx, ty, BT + Tf / 2), (Tx, Ty, Tf), tm, .001)
    A.collider_box(ROOT + "/Tray/FloorCol", (tx, ty, BT + Tf / 2), (Tx, Ty, Tf), pt, .0004)
    for n_, (cx_, cy_, sx_, sy_) in {"N": (tx, ty + Ty / 2 - 0.001, Tx, 0.002), "S": (tx, ty - Ty / 2 + 0.001, Tx, 0.002),
                                     "E": (tx + Tx / 2 - 0.001, ty, 0.002, Ty), "W": (tx - Tx / 2 + 0.001, ty, 0.002, Ty)}.items():
        A.box(ROOT + f"/Tray/Wall{n_}", (cx_, cy_, BT + Tf + Tw / 2), (sx_, sy_, Tw), tm, .0005)
        A.collider_box(ROOT + f"/Tray/Wall{n_}Col", (cx_, cy_, BT + Tf + Tw / 2), (sx_, sy_, Tw), pt, .0004)
    return {"amp": P, "cap": C, "tray": ROOT + "/Tray"}


def post_build(H, spec):
    """Declared mechanism: the bayonet = a D6 joint world -> cap, its frames turned so that the joint's x is world z (and
    the cap's slot yaw taken into frame 0): along x -3..+17 mm with a linear spring drive toward 0 (hidden stiffness);
    turning about x 0..90 deg with an angular drive (velocity target 0, damping 1e4, force cap 1000 N m: locked); every
    other axis locked."""
    stage = H["stage"]; c = spec["cap"]; hx, hy = c["xy"]; top = c["top_z"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    qx = Gf.Quatf(float(math.cos(-math.pi / 4)), 0.0, float(math.sin(-math.pi / 4)), 0.0)     # the joint's x = world z
    yw = math.radians(float(c["slot_yaw_deg"])); qz = Gf.Quatf(float(math.cos(yw / 2)), 0.0, 0.0, float(math.sin(yw / 2)))
    k = UsdPhysics.Joint.Define(stage, BAYONET_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["cap"])])
    kp = k.GetPrim()
    for ax in ("transY", "transZ", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    la = UsdPhysics.LimitAPI.Apply(kp, "transX"); la.CreateLowAttr(-PUSH); la.CreateHighAttr(UP_MAX)
    la = UsdPhysics.LimitAPI.Apply(kp, "rotX"); la.CreateLowAttr(0.0); la.CreateHighAttr(TURN_MAX)
    d = UsdPhysics.DriveAPI.Apply(kp, "transX")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(c["spring_N_per_m"])); d.CreateDampingAttr(20.0); d.CreateTargetPositionAttr(0.0)
    d.CreateMaxForceAttr(200.0)
    d = UsdPhysics.DriveAPI.Apply(kp, "rotX")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(1.0e4); d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(LOCK_NM)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(hx), float(hy), float(top))); k.CreateLocalRot0Attr(qz * qx)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(qx)
    k.CreateBreakForceAttr(1.0e4); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"bayonet": BAYONET_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Amp" in p: return "amplifier"
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cap_geom(spec, st):
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); c = spec["cap"]; t = spec["tray"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    yaw = math.degrees(math.atan2(float(R[1, 0]), float(R[0, 0])))
    turn = (yaw - float(c["slot_yaw_deg"]) + 180.0) % 360.0 - 180.0
    mid = p + R @ np.array([0.0, 0.0, -(CAP_H + FUSE_L) / 2])
    return {"p": p, "tilt": tilt, "turn": turn, "up": float(p[2] - c["top_z"]), "mid": mid,
            "tray_dx": float(mid[0] - t["center_xy"][0]), "tray_dy": float(mid[1] - t["center_xy"][1]), "tray_up": float(mid[2] - t["floor_z"])}


def extra_state(env):
    """30 Hz: cap_up_mm (its top face above its closed place; negative = pushed in), cap_turn_deg (turned on its
    bayonet), cap_tray_dx_mm, cap_tray_dy_mm (its middle, 16.5 mm down its axis from its top face, from the tray's
    middle), cap_tray_up_mm (that middle above the tray's floor), cap_tilt_deg. The runtime hook sets the bayonet's
    angular drive cap: locked (1000 N m) unless the cap is pushed 2 mm or turned 10 deg (then the hidden turning
    torque); at 85 deg it moves the spring drive's target to +16 mm (pop), switches on the ledge under the cap's head once
    it is up and, once the cap is pulled 0.8 mm further up, lowers the joint's break force to 6 N. Events: cap_unlocked,
    cap_popped, cap_out (20 mm up)."""
    st = getattr(env, "_fc", None)
    if st is None:
        st = env._fc = {"unlocked": False, "ever": False, "pop": False, "ledge": False, "loose": False, "out": False, "changes": []}
    sp = env.spec; g = cap_geom(sp, env.part_state("cap")); tnow = round(float(env.world.current_time), 4)
    prim = env.stage.GetPrimAtPath(BAYONET_J)
    if not st["pop"]:
        want = g["up"] <= -UNLOCK_MM / 1000.0 + 1e-5 or g["turn"] > UNLOCK_DEG
        if want != st["unlocked"]:
            st["unlocked"] = want
            UsdPhysics.DriveAPI(prim, "rotX").GetMaxForceAttr().Set(float(sp["cap"]["torque_Nm"]) if want else LOCK_NM)
            st["changes"].append({"joint": BAYONET_J, "change": "rotX drive maxForce -> %s" % ("the turning torque (unlocked)" if want else "1000 N m (locked)"), "t": tnow})
            if want and not st["ever"]:
                st["ever"] = True
                env.event("cap_unlocked", label="the bayonet is unlocked")
        if g["turn"] >= POP_DEG:
            st["pop"] = True
            UsdPhysics.DriveAPI(prim, "transX").GetTargetPositionAttr().Set(POP_UP)
            st["changes"].append({"joint": BAYONET_J, "change": "transX drive target -> +16 mm (turned 85 deg: the cap pops up)", "t": tnow})
            env.event("cap_popped", label="the cap pops up")
    if st["pop"] and not st["ledge"] and g["up"] >= LEDGE_UP + 0.0003:  # it is up: from now on it cannot fall back in
        st["ledge"] = True
        for k in range(LEDGE_N):
            UsdPhysics.CollisionAPI(env.stage.GetPrimAtPath(f"{ROOT}/Amp/Ledge/Seg{k:02d}")).GetCollisionEnabledAttr().Set(True)
        st["changes"].append({"collider": ROOT + "/Amp/Ledge", "change": "collision on (the ledge under the popped cap's head)", "t": tnow})
    if st["pop"] and not st["loose"] and g["up"] >= POP_UP + 0.0008:  # pulled up past where its spring holds it
        st["loose"] = True
        jt = UsdPhysics.Joint(prim)
        jt.GetBreakForceAttr().Set(PULL_N)
        st["changes"].append({"joint": BAYONET_J, "change": "breakForce -> 6 N (the cap pulled up 0.8 mm past its popped place: it comes out)", "t": tnow})
    if not st["out"] and g["up"] > 0.020:
        st["out"] = True
        env.event("cap_out", label="the cap is out of the holder")
    return {"cap_up_mm": round(1000 * g["up"], 3), "cap_turn_deg": round(g["turn"], 2), "cap_tray_dx_mm": round(1000 * g["tray_dx"], 2),
            "cap_tray_dy_mm": round(1000 * g["tray_dy"], 2), "cap_tray_up_mm": round(1000 * g["tray_up"], 2), "cap_tilt_deg": round(g["tilt"], 2)}


def audit_extra(env):
    st = getattr(env, "_fc", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the bayonet is a D6 joint world -> cap (along world z -3..+17 mm with a spring drive; turning 0..90 deg with an "
                    "angular drive whose force cap the runtime hook switches between locked and the hidden torque); at 85 deg the hook "
                    "moves the spring drive's target to +16 mm, switches on a static ledge under the popped cap's head and, the cap pulled "
                    "further up, lowers the joint's break force to 6 N. No pose writes."}


def hud(env):
    try:
        g = cap_geom(env.spec, env.part_state("cap"))
        return f"Measured: cap {1000 * g['up']:+.1f} mm, turned {g['turn']:.0f} deg"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; hd = sp["holder"]; t = sp["tray"]; a = sp["amp"]
    cs = env.part_state("cap"); g = cap_geom(sp, cs); R = _R(cs["quat_wxyz"])
    sl = R @ np.array([1.0, 0.0, 0.0])
    objs = {"cap": {"pos": np.round(cs["pos"], 5).tolist(), "quat_wxyz": np.round(cs["quat_wxyz"], 5).tolist(),
                    "up_m": round(g["up"], 5), "turn_deg": round(g["turn"], 3),
                    "slot_along_xy": np.round(sl[:2] / max(1e-9, float(np.linalg.norm(sl[:2]))), 5).tolist(), "slot_m": list(SLOT),
                    "head_m": [CAP_R, CAP_H], "fuse_m": [FUSE_R, FUSE_L], "length_m": round(CAP_H + FUSE_L, 4), "mass_kg": CAP_MASS,
                            "note": "pos = the middle of its top face (7 mm below the bezel's top when closed); up_m = above its closed "
                            "place (negative = pushed in); it turns counter-clockwise only while pushed 2 mm (or once turned 10 deg), "
                            "pops up 16 mm at 85 deg; how stiff its spring is and how hard it turns are not reported"}}
    fx = {"amplifier": {"center_xy": a["center_xy"], "size_m": list(AMP), "panel_z": a["panel_z"]},
          "holder": {"xy": hd["xy"], "top_z": hd["top_z"], "bezel_m": [BEZEL_R, BEZEL_H], "bore_r_m": BORE_R},
          "tray": {"center_xy": t["center_xy"], "outside_m": [TRAY[0], TRAY[1]], "floor_z": t["floor_z"], "wall_h_m": TRAY[3]},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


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
    return np.asarray(env.part_state("cap")["pos"], float)


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    t = BT + AMP[2]
    return {
        "overview": MAIN_CAM,
        "panel": ((0.62, -0.30, t + 0.30), (0.42, -0.04, t), 28.0),
        "holder": ((0.34, -0.14, t + 0.10), (0.40, -0.07, t), 34.0),   # wide enough for the holder of every seed
        "tray": ((0.20, -0.40, BT + 0.30), (0.36, -0.25, BT + 0.01), 30.0),
    }
