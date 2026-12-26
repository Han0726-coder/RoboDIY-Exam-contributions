"""Scene module of the RoboDIY Exam task set-the-dip-switches.

Set the stepper driver's six DIP switches to the setting on its label: switches 1 to 6 ON, OFF, ON, ON, OFF, ON.

An electronics service cell in a warehouse bay (the ESD bench of the reset and fuse tasks: aluminium profile frame,
grey-green ESD mat, the robot on a riser plate). A stepper motor driver (118 x 76 x 34 mm, 1.2 kg, an aluminium body)
lies loose on the bench. In its top face sits a bank of six slide switches, 6 mm apart: each knob (2.4 mm across, 1.6
mm thick, 2.5 mm tall) slides 4 mm along the driver's short side in a window 3.0 x 10.4 mm, its top a hidden depth
(2.0-3.0 mm) below the top face, and snaps over a detent (hidden: 1.5-3.5 N at the middle of its travel) to its OFF or
ON end. The fingertips (15 mm thick) do not enter a 3 mm window; a thin printed stylus goes down beside a knob and
pushes it over.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool
can touch is a real PhysX collider (the windows are the gaps between ribs of the driver's compound collider; the knobs
are small rigid bodies); the bay around the cell is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): each knob is a small rigid body (mass and inertia raised to
10 g and 1e-6 kg m2 for solver stability) on a D6 joint to the driver that leaves only its 4 mm slide free (a hard stop
at each end), with a linear spring drive toward the end it is latched at (stiffness = 2 x the hidden detent force / the
travel): the detent. The runtime hook (extra_state, 30 Hz) re-latches a knob to the other end once it is pushed past
the middle of its travel (it then snaps there): it changes that drive's target, nothing else. More than 20 N on a knob
breaks it (verifier).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "set-the-dip-switches"
TITLE = "Set the DIP switches"
GOAL = "Set the stepper driver's six DIP switches to the setting on its label: switches 1 to 6 ON, OFF, ON, ON, OFF, ON."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 64000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · switches = declared slide joints with a detent spring (its force is hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how deep the knobs sit and how hard they snap over."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.30), (0.42, 0.0, 0.84), 30.0)
PIP_OFF = (0.10, -0.12, 0.08)
PIP_FOCAL = 60.0
PARTS = {"driver": ROOT + "/Driver"}
SEALABLE = {"driver": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BODY = (0.118, 0.076, 0.034)                  # the driver (local x along its long side)
N_SW = 6
CODE = [1, 0, 1, 1, 0, 1]                     # the label's setting, switches 1..6 (1 = ON)
BANK = (-0.018, 0.010)                        # the bank's centre on the top face (driver frame)
PITCH = 0.006                                 # switch to switch, along the driver's x (switch 1 at -x)
WIN_X = 0.0030                                # a window across (x)
KNOB = (0.0024, 0.0016, 0.0025)               # a knob: across (x), thick (along its travel, y), tall
TRAVEL = 0.004                                # a knob's slide, OFF (-y) to ON (+y)
GAP = 0.0024                                  # the free space beyond a knob at either end of its window
WIN_Y = KNOB[1] + TRAVEL + 2 * GAP            # a window along the travel (10.4 mm)
MARGIN = 0.0025                               # housing round the windows
LIFT = 0.0002                                 # a knob's underside above its window's floor
KNOB_MASS = 0.010
MAX_F_N, END_MM = 20.0, 0.8


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def sw_x(k):
    """Switch k (1..6): its window's centre along the driver's x."""
    return BANK[0] + (k - 3.5) * PITCH


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    dxy = [0.47 + j(.020), 0.02 + j(.030)]; dyaw = j(8.0)
    depth = float(rng.uniform(0.0020, 0.0030))                                         # hidden
    detent = float(rng.uniform(1.5, 3.5))                                              # hidden
    while True:                                                    # the switches at the start: at least 3 to change
        start = [int(b) for b in rng.integers(0, 2, N_SW)]
        if sum(int(a != b) for a, b in zip(start, CODE)) >= 3:
            break
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + BODY[2]
    floor = BODY[2] - depth - KNOB[2] - LIFT                       # the windows' floor (driver frame)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": top + 0.06,
        "driver": {"center_xy": r5(dxy), "yaw_deg": round(dyaw, 3), "size": list(BODY), "top_z": round(top, 5), "mass": 1.2, "mu": 0.5},
        "dip": {"n": N_SW, "code": list(CODE), "start": start, "bank_local_xy": list(BANK), "pitch": PITCH,
                "window": [WIN_X, round(WIN_Y, 5)], "knob": list(KNOB), "travel": TRAVEL, "gap": GAP,
                "knob_top_depth_m": round(depth, 5), "floor_local_z": round(floor, 5),
                "detent_N": round(detent, 3), "stiffness_N_per_m": round(2.0 * detent / TRAVEL, 2), "knob_mass": KNOB_MASS},
        "limits": {"max_force_N": MAX_F_N, "end_mm": END_MM},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["dip.knob_top_depth_m (how far below the driver's top face the knobs' tops are)",
                   "dip.detent_N (how hard a knob pushes back at the middle of its travel)"],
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
def knob_local(k, on, spec):
    """Knob k's centre in the driver frame, at its OFF (on=0) or ON (on=1) end."""
    return (sw_x(k), BANK[1] - TRAVEL / 2 + TRAVEL * on, spec["dip"]["floor_local_z"] + LIFT + KNOB[2] / 2)


def add_task(A, spec):
    """The driver (a rigid body lying loose on the bench; frame origin = centre of its bottom face) with its switch bank:
    the top face round six windows (ribs between them), each window's floor below; and the six knobs (small bodies on
    the declared slide joints, post_build)."""
    r = spec["driver"]; d = spec["dip"]; rx, ry = r["center_xy"]; yaw = r["yaw_deg"]
    L, W, H = BODY; zf = d["floor_local_z"]
    alu = A.mat("DriverAlu", (.58, .60, .62), .35, .85)
    black = A.mat("DriverTop", (.05, .05, .055), .5)
    dip_red = A.mat("DipHousing", (.55, .06, .05), .45)
    white = A.mat("DipKnob", (.92, .92, .90), .45)
    printm = A.mat("LabelPrint", (.88, .88, .86), .6)
    green = A.mat("TerminalGreen", (.10, .45, .20), .5)
    pm = A.pmat("driver_alu", r["mu"], r["mu"] - .05)
    P = PARTS["driver"]
    S.rigid(A, P, (rx, ry, BT), yaw, r["mass"])
    bx0, bx1 = sw_x(1) - WIN_X / 2 - MARGIN, sw_x(N_SW) + WIN_X / 2 + MARGIN
    by0, by1 = BANK[1] - WIN_Y / 2 - MARGIN, BANK[1] + WIN_Y / 2 + MARGIN
    # the body round the bank, full height (visual: the aluminium body, solid only up to the windows' floor, so that the
    # cameras see the knobs in their windows; round the bank it goes on up to a black top plate)
    zb = zf - 0.0004
    A.box(P + "/Vis/Body", (0, 0, zb / 2), (L, W, zb), alu, .0003)
    outer = {"S": ((-L / 2, -W / 2), (L / 2, by0)), "N": ((-L / 2, by1), (L / 2, W / 2)),
             "W": ((-L / 2, by0), (bx0, by1)), "E": ((bx1, by0), (L / 2, by1))}
    for n, (lo, hi) in outer.items():
        c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2)
        A.collider_box(P + f"/Col/Body{n}", (c[0], c[1], H / 2), (hi[0] - lo[0], hi[1] - lo[1], H), pm, .0005)
        A.box(P + f"/Vis/Body{n}", (c[0], c[1], (zb + H - 0.001) / 2), (hi[0] - lo[0], hi[1] - lo[1], H - 0.001 - zb), alu, .0002)
        A.box(P + f"/Vis/Top{n}", (c[0], c[1], H - 0.0005), (hi[0] - lo[0], hi[1] - lo[1], 0.001), black, .0002)
    # under the bank: solid up to the windows' floor; above it the housing: front and back strips, ribs, end pieces
    bc = ((bx0 + bx1) / 2, (by0 + by1) / 2)
    A.collider_box(P + "/Col/BankBase", (bc[0], bc[1], zf / 2), (bx1 - bx0, by1 - by0, zf), pm, .0005)
    A.box(P + "/Vis/WinFloor", (bc[0], bc[1], zf - 0.0002), (bx1 - bx0 - 0.0002, by1 - by0 - 0.0002, 0.0004), A.mat("WinFloor", (.02, .02, .02), .7), .0001)
    hz = H - zf
    wy0, wy1 = BANK[1] - WIN_Y / 2, BANK[1] + WIN_Y / 2
    pieces = [("Front", (bx0, by0), (bx1, wy0)), ("Back", (bx0, wy1), (bx1, by1)),
              ("EndW", (bx0, wy0), (sw_x(1) - WIN_X / 2, wy1)), ("EndE", (sw_x(N_SW) + WIN_X / 2, wy0), (bx1, wy1))]
    for k in range(1, N_SW):
        pieces.append((f"Rib{k}", (sw_x(k) + WIN_X / 2, wy0), (sw_x(k + 1) - WIN_X / 2, wy1)))
    for n, lo, hi in pieces:
        c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, zf + hz / 2); sz = (hi[0] - lo[0], hi[1] - lo[1], hz)
        A.collider_box(P + f"/Col/Dip{n}", c, sz, pm, .0003)
        A.box(P + f"/Vis/Dip{n}", c, sz, dip_red, .0001)
    # print: ON arrow on the back strip, numbers 1-6 on the front strip (bars), the label with the setting, terminals
    A.box(P + "/Vis/OnMark", (sw_x(N_SW) + 0.0005, by1 - 0.0012, H + 0.0001), (0.004, 0.0012, 0.0002), printm, .00005)
    for k in range(1, N_SW + 1):
        A.box(P + f"/Vis/Num{k}", (sw_x(k), by0 + 0.0012, H + 0.0001), (0.0006, 0.0010 + 0.0002 * k, 0.0002), printm, .00005)
    lx, ly = 0.030, 0.002
    A.box(P + "/Vis/Label", (lx, ly, H + 0.0001), (0.045, 0.050, 0.0002), A.mat("LabelWhite", (.85, .85, .82), .6), .00005)
    for k in range(N_SW):
        on = CODE[k]
        A.box(P + f"/Vis/LabelCell{k}", (lx - 0.0175 + 0.007 * k, ly + (0.006 if on else -0.006), H + 0.0002), (0.004, 0.004, 0.0002),
              A.mat("LabelInk", (.05, .05, .06), .6), .00005)
    for k in range(6):
        A.box(P + f"/Vis/Terminal{k}", (L / 2 - 0.004, -0.030 + 0.012 * k, H * 0.55), (0.010, 0.010, 0.014), green, .001)
        A.prism(P + f"/Vis/Screw{k}", (L / 2 - 0.004, -0.030 + 0.012 * k, H * 0.55 + 0.0075), 0.0025, 0.001, A.mat("ScrewSteel", (.7, .7, .72), .3, .9), 12)
    for k in range(9):
        A.box(P + f"/Vis/Fin{k}", (-L / 2 + 0.008 + 0.0125 * k, -W / 2 - 0.0015, H * 0.5), (0.002, 0.003, H * 0.9), alu, .0005)
    # the knobs: small bodies on the declared slides (post_build), at their start ends
    knobs = []
    for k in range(1, N_SW + 1):
        kl = knob_local(k, d["start"][k - 1], spec); kw = _rot(yaw, kl[0], kl[1])
        KP = ROOT + f"/Knob{k}"
        bp = S.rigid(A, KP, (rx + kw[0], ry + kw[1], BT + kl[2]), yaw, KNOB_MASS)
        UsdPhysics.MassAPI(bp).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6, 1e-6, 1e-6))
        A.collider_box(KP + "/Col", (0.0, 0.0, 0.0), KNOB, A.pmat("dip_knob", .4, .35), .0003)
        A.box(KP + "/Vis", (0.0, 0.0, 0.0), KNOB, white, .0002)
        UsdPhysics.FilteredPairsAPI.Apply(bp).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])   # it slides in its own window
        knobs.append(KP)
    return {"driver": P, "knobs": knobs}


def post_build(H, spec):
    """Declared mechanism: each knob's slide = a D6 joint driver -> knob that locks everything but the 4 mm travel along
    the driver's y (0 = OFF to 4 mm = ON, a hard stop at each end), with a linear spring drive toward the end the switch
    is latched at (stiffness 2 x detent / travel; the runtime hook moves the target when a knob passes the middle)."""
    stage = H["stage"]; d = spec["dip"]; kspring = d["stiffness_N_per_m"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    out = []
    for k in range(1, N_SW + 1):
        j = UsdPhysics.Joint.Define(stage, ROOT + f"/Mech/Slide{k}")
        j.GetBody0Rel().SetTargets([Sdf.Path(PARTS["driver"])]); j.GetBody1Rel().SetTargets([Sdf.Path(ROOT + f"/Knob{k}")])
        prim = j.GetPrim()
        for ax in ("transX", "transZ", "rotX", "rotY", "rotZ"):
            la = UsdPhysics.LimitAPI.Apply(prim, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)        # locked
        ly = UsdPhysics.LimitAPI.Apply(prim, "transY"); ly.CreateLowAttr(0.0); ly.CreateHighAttr(TRAVEL)
        dy = UsdPhysics.DriveAPI.Apply(prim, "transY")
        dy.CreateTypeAttr("force"); dy.CreateStiffnessAttr(kspring); dy.CreateDampingAttr(6.0)
        dy.CreateTargetPositionAttr(TRAVEL * d["start"][k - 1])
        PhysxSchema.PhysxJointAPI.Apply(prim)
        kl = knob_local(k, 0, spec)
        j.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in kl])); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        j.CreateCollisionEnabledAttr(False); j.CreateJointEnabledAttr(True)
        out.append(str(prim.GetPath()))
    return {"switch_slides": out}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Knob" in p:
        k = p.split("/Knob")[1][:1]
        return "switch" + k if k.isdigit() else None
    if "/Bench/" in p: return "bench_mat"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _knob_prims(env):
    ks = getattr(env, "_dip_knobs", None)
    if ks is None:
        from isaacsim.core.prims import SingleRigidPrim
        ks = []
        for k in range(1, N_SW + 1):
            kp = SingleRigidPrim(prim_path=ROOT + f"/Knob{k}", name=f"dip_knob{k}"); kp.initialize(); ks.append(kp)
        env._dip_knobs = ks
    return ks


def knob_mm(env):
    """How far each knob is from its OFF end (mm, along the driver's y), from the bodies' poses."""
    s = env.part_state("driver"); p = np.asarray(s["pos"], float); R = _R(s["quat_wxyz"])
    out = []
    for k, kp in enumerate(_knob_prims(env), 1):
        bp, _ = kp.get_world_pose()
        off = p + R @ np.asarray(knob_local(k, 0, env.spec), float)
        out.append(1000.0 * float(R[:, 1] @ (np.asarray(bp, float) - off)))
    return out


def extra_state(env):
    """30 Hz: switches (each switch latched OFF 0 / ON 1), knob_mm (each knob's travel from its OFF end), n_set (switches
    at the label's setting), all_set; a knob pushed past the middle of its travel re-latches to the other end (its
    drive's target moves there: it snaps over), event switch_flipped."""
    st = getattr(env, "_dip", None)
    if st is None:
        st = env._dip = {"state": list(env.spec["dip"]["start"]), "changes": [], "flips": 0}
    mm = knob_mm(env); half = 500.0 * TRAVEL; tnow = round(float(env.world.current_time), 4)
    for i in range(N_SW):
        new = None
        if st["state"][i] == 0 and mm[i] > half:
            new = 1
        elif st["state"][i] == 1 and mm[i] < half:
            new = 0
        if new is not None:
            path = ROOT + f"/Mech/Slide{i + 1}"
            UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(path), "transY").GetTargetPositionAttr().Set(float(TRAVEL * new))
            st["state"][i] = new; st["flips"] += 1
            st["changes"].append({"joint": path, "change": f"drive target -> {TRAVEL * new:.4f} m ({'ON' if new else 'OFF'})", "t": tnow,
                                  "knob_mm": round(mm[i], 3)})
            env.event("switch_flipped", switch=i + 1, state="ON" if new else "OFF",
                      label=f"switch {i + 1} snapped {'ON' if new else 'OFF'}")
    n_set = sum(int(a == b) for a, b in zip(st["state"], CODE))
    return {"switches": list(st["state"]), "knob_mm": [round(v, 3) for v in mm], "n_set": n_set, "all_set": bool(n_set == N_SW)}


def audit_extra(env):
    st = getattr(env, "_dip", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "each knob is a small body on a D6 slide joint to the driver (4 mm travel, hard stops) with a spring drive "
                    "toward the end it is latched at (stiffness 2 x the hidden detent force / travel); the runtime hook moves "
                    "that drive's target to the other end when the knob is pushed past the middle of its travel. No pose writes "
                    "to parts."}


def hud(env):
    try:
        st = getattr(env, "_dip", None) or {"state": env.spec["dip"]["start"]}
        on = "".join("1" if v else "0" for v in st["state"]); lab = "".join(str(v) for v in CODE)
        n = sum(int(a == b) for a, b in zip(st["state"], CODE))
        return f"Measured: switches 1-6 {on} (label {lab}) · {n} of 6 set"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; r = sp["driver"]
    s = env.part_state("driver"); p = np.asarray(s["pos"], float); R = _R(s["quat_wxyz"])
    st = getattr(env, "_dip", None) or {"state": sp["dip"]["start"]}
    mm = knob_mm(env)
    sw = []
    for k in range(1, N_SW + 1):
        top = p + R @ np.array([sw_x(k), BANK[1], BODY[2]])
        sw.append({"n": k, "window_top_center_xyz": np.round(top, 5).tolist(), "state": "ON" if st["state"][k - 1] else "OFF",
                   "knob_mm": round(mm[k - 1], 3)})
    objs = {"driver": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(),
                       "size_m": list(BODY), "mass_kg": r["mass"],
                       "note": "pos = centre of the driver's bottom face (on the bench); local x along its 118 mm side (switch 1 at -x); "
                               "it lies loose on the bench"}}
    fx = {"dip": {"switches": sw, "on_dir": np.round(R[:, 1], 5).tolist(), "row_dir": np.round(R[:, 0], 5).tolist(),
                  "label_setting": ["ON" if v else "OFF" for v in CODE], "window_m": [WIN_X, round(WIN_Y, 5)],
                  "knob_m": list(KNOB), "travel_m": TRAVEL, "gap_m": GAP, "pitch_m": PITCH,
                  "note": "window_top_center_xyz = the middle of switch n's window in the top face; a knob (2.4 mm across along "
                          "row_dir, 1.6 mm thick along on_dir, 2.5 mm tall) slides 4 mm, its OFF end at -2 mm and its ON end at "
                          "+2 mm along on_dir from the window's middle, with 2.4 mm of free window beyond it at either end; how "
                          "deep the knobs' tops are and how hard they snap over are not reported; more than 20 N on a knob breaks it"},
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
    return env.tcp()


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a service cell would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    t = BT + BODY[2]
    return {
        "overview": MAIN_CAM,
        "driver": ((0.56, -0.22, t + 0.30), (0.46, 0.03, t), 26.0),          # from above, onto the driver's top face
        "switches": ((0.44, -0.05, t + 0.12), (0.45, 0.03, t), 24.0),        # close, onto the switch bank (all of it for every seed)
    }
