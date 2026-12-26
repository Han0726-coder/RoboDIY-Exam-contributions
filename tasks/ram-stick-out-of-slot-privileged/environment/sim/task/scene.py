"""Scene module of the RoboDIY Exam task ram-stick-out-of-slot.

Release the memory module from its slot on the circuit board and put it in the anti-static tray.

An electronics service cell in a warehouse bay (the ESD bench of the chip and reset tasks). On the bench a circuit board
stands on four 10 mm standoffs; a memory module (133 x 31 mm, a 2.6 mm thick board with chips) stands in a DIMM slot
(145 mm long). A latch lever at each end of the slot holds it down: a lever turns outward when its tab is pressed down,
and the module lets go only while both levers are open at the same time, far enough (how far is hidden); then a spring
in the slot lifts it 4 mm. The two levers' feet are 146 mm apart and their tabs reach 18 mm further out: the stock jaws,
which open 80 mm, press one at a time. A black anti-static tray stands on the bench.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool
can touch is a real PhysX collider (board, slot, levers, module, tray); the bay around the cell is visual only. Board,
slot and tray are static; the module is a free rigid body (its mass raised to 30 g) in the slot's groove (0.3 mm of
play each side).

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the latch levers: free bodies, each on a revolute joint world -> lever about the slot's width at its outer foot
    (/World/Cell/Mech/LeverAHinge, LeverBHinge; 0 .. 35 deg outward) with a spring drive toward closed (stiffness
    hidden); their collisions with the module and the slot are filtered (the lock below holds the module);
  * the module's lock: a D6 joint world -> module with every axis locked (/World/Cell/Mech/ModuleLock), enabled at the
    start; the eject spring: a D6 joint world -> module with the sideways axes and the rotations locked and a spring
    drive along z to 4 mm up (/World/Cell/Mech/ModuleEject), disabled at the start. The runtime hook switches the lock
    off and the spring on when both levers are open past the hidden release angle at once, and the spring off once the
    module has been lifted 6 mm (then it slides out of the slot's groove freely).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "ram-stick-out-of-slot"
TITLE = "Take the memory module out of its slot"
GOAL = "Release the memory module from its slot on the circuit board and put it in the anti-static tray."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 46000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · slot latches = declared spring levers; the module's lock = declared joints (release angle hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how far both latch levers must open."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.30), (0.42, -0.04, 0.82), 30.0)
PIP_OFF = (0.10, -0.14, 0.09)
PIP_FOCAL = 50.0
PARTS = {"module": ROOT + "/Module", "lever_a": ROOT + "/LeverA", "lever_b": ROOT + "/LeverB"}
SEALABLE = {"module": True, "lever_a": False, "lever_b": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
LEVER_J = {"a": ROOT + "/Mech/LeverAHinge", "b": ROOT + "/Mech/LeverBHinge"}
LOCK_J = ROOT + "/Mech/ModuleLock"
EJECT_J = ROOT + "/Mech/ModuleEject"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BOARD = (0.200, 0.120, 0.0016)                # circuit board (local x along the slot)
STANDOFF = 0.010
SLOT = (0.145, 0.0075, 0.0080)                # slot body: length, width, height above the board
MOD = (0.13335, 0.0026, 0.03125)              # module: length, thickness (board + chips), height
MOD_IN = 0.005                                # seated, its lower edge this far down in the slot
MOD_MASS = 0.03
POP, FREE_AT = 0.004, 0.006                   # the eject spring lifts it this far; it lets go once lifted this far
LEV = (0.006, 0.0075, 0.012)                  # lever: x (along the slot), y, z; its tab on top reaches TAB_OUT outward
TAB_OUT, TAB_T = 0.018, 0.003
LEV_GAP = 0.0005                              # between the module's end and the lever
LEV_MAX = 35.0
TAB_REST = 0.0002                             # rest offset of the tabs' colliders, which are drawn this much smaller
TRAY_IN, TRAY_WALL, TRAY_H, TRAY_FLOOR = (0.170, 0.050), 0.004, 0.022, 0.003


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def pivot_x():
    """The levers' pivots along the slot (local x, +): at the lever's outer foot."""
    return MOD[0] / 2 + LEV_GAP + LEV[0]


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by, byaw = 0.48 + j(0.020), 0.05 + j(0.030), j(10.0)
    tx, ty, tyaw = 0.40 + j(0.020), -0.22 + j(0.020), j(8.0)
    release = float(rng.uniform(12.0, 20.0))  # hidden (deg)
    torque = float(rng.uniform(0.010, 0.020))  # hidden: the spring torque at the release angle (N m)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    btop = BT + STANDOFF + BOARD[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": btop + SLOT[2] + MOD[2] + 0.05,
        "board": {"center_xy": r5([bx, by]), "yaw_deg": round(byaw, 3), "size": list(BOARD), "top_z": round(btop, 5)},
        "slot": {"center_xy": r5([bx, by]), "size": list(SLOT), "top_z": round(btop + SLOT[2], 5)},
        "module": {"center_xy": r5([bx, by]), "yaw_deg": round(byaw, 3), "size": list(MOD), "mass": MOD_MASS,
                   "bottom_z": round(btop + SLOT[2] - MOD_IN, 5)},
        "levers": {"pivot_local_x": round(pivot_x(), 5), "pivot_z": round(btop + SLOT[2] - 0.006, 5), "max_deg": LEV_MAX,
                   "release_deg": round(release, 4), "torque_at_release_Nm": round(torque, 5)},
        "tray": {"center_xy": r5([tx, ty]), "yaw_deg": round(tyaw, 3), "inner": list(TRAY_IN), "floor_z": round(BT + TRAY_FLOOR, 5),
                 "rim_z": round(BT + TRAY_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["levers.release_deg (how far both levers must open)", "levers.torque_at_release_Nm (their springs)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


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


# --------------------------------------------------------------------------------------------------- the task parts
def _w(spec, lx, ly, z):
    """A point in the board's frame (x along the slot) in the world."""
    b = spec["board"]; ox, oy = _rot(b["yaw_deg"], lx, ly)
    return np.array([b["center_xy"][0] + ox, b["center_xy"][1] + oy, z])


def _lever_frame(spec, side):
    """The lever's hinge (its link's origin) in the world: at its outer foot, the slot's middle; side +1 / -1 along x."""
    p = _w(spec, side * pivot_x(), 0.0, spec["levers"]["pivot_z"])
    return p, spec["board"]["yaw_deg"] + (0.0 if side > 0 else 180.0)


def add_task(A, spec):
    st = A.stage
    b = spec["board"]; bx, by = b["center_xy"]; yaw = b["yaw_deg"]; BX, BY, BZ = BOARD
    green = A.mat("PCBGreen", (.05, .30, .14), .45, .1)
    brass = A.mat("StandoffBrass", (.75, .62, .30), .3, .9)
    black = A.mat("SlotBlack", (.04, .04, .045), .55)
    white = A.mat("LatchWhite", (.92, .92, .90), .5)
    pm_b = A.pmat("pcb", .5, .45); pm_s = A.pmat("slot_pbt", .45, .4)
    PB = ROOT + "/Board"
    A.xform(PB, (bx, by, BT), yaw)
    zt = STANDOFF + BZ
    A.box(PB + "/PCB", (0, 0, STANDOFF + BZ / 2), (BX, BY, BZ), green, .0005)
    A.collider_box(PB + "/ColPCB", (0, 0, STANDOFF + BZ / 2), (BX, BY, BZ), pm_b)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(PB + f"/Standoff{sx + 1}{sy + 1}", (sx * (BX / 2 - 0.006), sy * (BY / 2 - 0.006), STANDOFF / 2), 0.0025, STANDOFF, brass, 6)
    # the slot body: a groove for the module (its walls either side) and blocks under the levers
    L, Wd, H = SLOT; g = MOD[1] + 0.0006
    cols = []
    for nm_, c, sz in (("WallA", (0, (Wd + g) / 4, zt + H / 2), (L, (Wd - g) / 2, H)),
                       ("WallB", (0, -(Wd + g) / 4, zt + H / 2), (L, (Wd - g) / 2, H)),
                       ("Floor", (0, 0, zt + (H - MOD_IN) / 2), (2 * (MOD[0] / 2 + LEV_GAP), g, H - MOD_IN))):
        A.box(PB + "/Slot" + nm_, c, sz, black, .0003)
        A.collider_box(PB + "/SlotCol" + nm_, c, sz, pm_s, .0003); cols.append(PB + "/SlotCol" + nm_)
    for s in (-1, 1):                                                      # bases under the levers (their pivots above)
        c = (s * (pivot_x() + 0.002), 0, zt + 0.001); sz = (0.010, Wd + 0.002, 0.002)
        A.box(PB + f"/LeverBase{'A' if s > 0 else 'B'}", c, sz, black, .0003)
    # visual: the other three slots, capacitors, a heat sink
    for k, dy in enumerate((0.016, 0.026, -0.016)):
        A.box(PB + f"/Slot{k}", (0, dy, zt + H / 2), (L, Wd, H), black, .0003)
        for s in (-1, 1):
            A.box(PB + f"/Slot{k}Lever{s + 1}", (s * (pivot_x() - LEV[0] / 2), dy, zt + H + LEV[2] / 2 - 0.006), LEV, white, .0005)
    A.box(PB + "/HeatSink", (0.0, -0.045, zt + 0.012), (0.040, 0.030, 0.024), A.mat("HeatSinkAlu", (.65, .66, .68), .3, .9), .002)
    # ---- the module: a free rigid body seated in the slot (post_build holds it with the lock)
    m = spec["module"]; PM = PARTS["module"]
    S._rigid(A, PM, (float(bx), float(by), float(m["bottom_z"])), yaw, MOD_MASS)
    pcb = A.mat("ModulePCB", (.04, .22, .10), .45, .1); chip = A.mat("ModuleChip", (.05, .05, .06), .4)
    gold = A.mat("ContactGold", (.85, .68, .25), .25, .95)
    A.box(PM + "/PCB", (0, 0, MOD[2] / 2), (MOD[0], 0.0012, MOD[2]), pcb, .0003)
    for k in range(8):
        for s in (-1, 1):
            A.box(PM + f"/Chip{k}{'A' if s > 0 else 'B'}", (-0.056 + 0.016 * k, s * 0.0009, 0.016), (0.011, 0.0007, 0.010), chip, .0002)
    A.box(PM + "/Contacts", (0, 0, 0.002), (MOD[0] - 0.004, 0.00125, 0.003), gold, .0001)
    A.box(PM + "/Label", (0.030, -0.0013, 0.026), (0.040, 0.0001, 0.006), A.mat("ModuleLabel", (.85, .85, .82), .6), .0001)
    A.collider_box(PM + "/Col", (0, 0, MOD[2] / 2), MOD, A.pmat("module_pcb", .5, .45), .0002)
    # ---- the latch levers: free bodies on declared hinges to the world (revolute joints with spring drives)
    UsdGeom.Scope.Define(st, ROOT + "/Mech")
    lv = spec["levers"]; k_deg = lv["torque_at_release_Nm"] / lv["release_deg"]               # N m per deg, from closed
    for key, side in (("a", 1), ("b", -1)):
        PL = PARTS["lever_" + key]; p, lyaw = _lever_frame(spec, side)
        lp = S._rigid(A, PL, (float(p[0]), float(p[1]), float(p[2])), lyaw, 0.02)
        UsdPhysics.MassAPI(lp).CreateDiagonalInertiaAttr(Gf.Vec3f(4e-6, 4e-6, 4e-6))
        # in the lever's frame: x outward along the slot, origin at its outer foot; the lever stands inward of it
        A.box(PL + "/Body", (-LEV[0] / 2, 0, LEV[2] / 2), LEV, white, .0005)
        A.box(PL + "/Tab", (-LEV[0] + (LEV[0] + TAB_OUT) / 2, 0, LEV[2] + TAB_T / 2), (LEV[0] + TAB_OUT, LEV[1], TAB_T), white, .0005)
        A.box(PL + "/Hook", (-LEV[0] - 0.0008, 0, LEV[2] - 0.004), (0.0016, 0.0016, 0.004), white, .0002)
        pml = A.pmat("latch_pom", .05, .04)
        A.collider_box(PL + "/ColBody", (-LEV[0] / 2, 0, LEV[2] / 2), LEV, pml, .0002)
        # the tab gives way so softly that a tool hovers at zero distance from it, where the contact's direction is undefined
        # (narrow prongs were thrown off sideways with 40-60 N); the rest offset keeps them apart, the felt surface is the same
        e = TAB_REST
        tab = A.collider_box(PL + "/ColTab", (-LEV[0] + (LEV[0] + TAB_OUT - e) / 2, 0, LEV[2] + (TAB_T - e) / 2),
                             (LEV[0] + TAB_OUT - e, LEV[1] - 2 * e, TAB_T - e), pml, .001)
        PhysxSchema.PhysxCollisionAPI(tab).GetRestOffsetAttr().Set(e)
        UsdPhysics.FilteredPairsAPI.Apply(lp).CreateFilteredPairsRel().SetTargets([Sdf.Path(PM)] + [Sdf.Path(c) for c in cols])
        jt = UsdPhysics.RevoluteJoint.Define(st, LEVER_J[key])
        jt.CreateBody1Rel().SetTargets([PL])
        jt.CreateAxisAttr("Y"); jt.CreateCollisionEnabledAttr(False)
        jt.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in p])); jt.CreateLocalRot0Attr().Set(_q(lyaw))
        jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        jt.CreateLowerLimitAttr(0.0); jt.CreateUpperLimitAttr(LEV_MAX)            # + about y = the top turns outward (+x)
        dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
        dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(float(k_deg)); dr.CreateDampingAttr(float(k_deg * 0.3))
        dr.CreateTargetPositionAttr(0.0)                                           # closed
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim())
    # ---- the anti-static tray (static): floor and four walls
    t = spec["tray"]; T = ROOT + "/Tray"; IX, IY = TRAY_IN; Wt = TRAY_WALL
    tblack = A.mat("TrayBlack", (.05, .05, .055), .7); pmt = A.pmat("tray_esd", .6, .5)
    A.xform(T, (t["center_xy"][0], t["center_xy"][1], BT), t["yaw_deg"])
    for nm_, c, sz in (("Floor", (0, 0, TRAY_FLOOR / 2), (IX + 2 * Wt, IY + 2 * Wt, TRAY_FLOOR)),
                       ("WallXm", (-(IX + Wt) / 2, 0, TRAY_H / 2), (Wt, IY + 2 * Wt, TRAY_H)),
                       ("WallXp", ((IX + Wt) / 2, 0, TRAY_H / 2), (Wt, IY + 2 * Wt, TRAY_H)),
                       ("WallYm", (0, -(IY + Wt) / 2, TRAY_H / 2), (IX, Wt, TRAY_H)),
                       ("WallYp", (0, (IY + Wt) / 2, TRAY_H / 2), (IX, Wt, TRAY_H))):
        A.box(T + "/" + nm_, c, sz, tblack, .001)
        A.collider_box(T + "/Col" + nm_, c, sz, pmt, .001)
    A.box(T + "/Foam", (0, 0, TRAY_FLOOR + 0.0005), (IX, IY, 0.001), A.mat("TrayFoamPink", (.85, .45, .55), .9), .0005)
    return {"board": PB, "module": PM, "levers": [PARTS["lever_a"], PARTS["lever_b"]], "tray": T}


def post_build(H, spec):
    """Declared mechanisms on the module (the levers' hinges are built with them in add_task): the lock, a D6 joint
    world -> module with every axis locked (enabled at the start), and the eject spring, a D6 joint world -> module with
    its sideways axes and rotations locked and a spring drive along z to 4 mm up (disabled at the start); the runtime
    hook switches them."""
    stage = H["stage"]; m = spec["module"]; bx, by = m["center_xy"]
    pos = Gf.Vec3f(float(bx), float(by), float(m["bottom_z"])); rot = _q(m["yaw_deg"])
    for path, enabled in ((LOCK_J, True), (EJECT_J, False)):
        k = UsdPhysics.Joint.Define(stage, path)
        k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["module"])])
        kp = k.GetPrim()
        axes = ("transX", "transY", "transZ", "rotX", "rotY", "rotZ") if path == LOCK_J else ("transX", "transY", "rotX", "rotY", "rotZ")
        for ax in axes:
            la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
        if path == EJECT_J:
            d = UsdPhysics.DriveAPI.Apply(kp, "transZ")
            d.CreateTypeAttr("force"); d.CreateStiffnessAttr(400.0); d.CreateDampingAttr(4.0); d.CreateTargetPositionAttr(POP + 0.0005)
        PhysxSchema.PhysxJointAPI.Apply(kp)
        k.CreateLocalPos0Attr(pos); k.CreateLocalRot0Attr(rot)
        k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(enabled)
    return {"lock": LOCK_J, "eject": EJECT_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Board" in p: return "board"
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench_mat"
    return None


def _yaw_pitch(q):
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return R


def lever_deg(env, key):
    """How far a lever is open outward (deg), from its pose: the angle of its body's axis from vertical."""
    R = _yaw_pitch(env.part_state("lever_" + key)["quat_wxyz"])
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def module_geom(spec, st):
    """The module's rise (mm, its lower edge above its seated height), its tilt (deg), its centre from the tray's middle
    (mm, along the tray's x and y) and its lowest corner above the tray's floor (mm)."""
    p = np.asarray(st["pos"], float); R = _yaw_pitch(st["quat_wxyz"])
    up = 1000.0 * (p[2] - spec["module"]["bottom_z"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    c = p + R @ np.array([0.0, 0.0, MOD[2] / 2])
    corners = [p + R @ np.array([sx * MOD[0] / 2, sy * MOD[1] / 2, z]) for sx in (-1, 1) for sy in (-1, 1) for z in (0.0, MOD[2])]
    low = min(float(v[2]) for v in corners)
    t = spec["tray"]; dx, dy = c[0] - t["center_xy"][0], c[1] - t["center_xy"][1]
    lx, ly = _rot(-t["yaw_deg"], dx, dy)
    return up, tilt, 1000.0 * lx, 1000.0 * ly, 1000.0 * (low - t["floor_z"]), c


def _set(env, path, on):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on))


def extra_state(env):
    """30 Hz: lever_a_deg / lever_b_deg (how far each latch lever is open), module_up_mm (its lower edge above its seated
    height), module_tilt_deg, tray_dx_mm / tray_dy_mm (its centre from the tray's middle, along the tray), tray_low_mm (its
    lowest corner above the tray's floor), module_released (latched: both levers were open past the release angle at once:
    lock off, eject spring on), module_free (latched: lifted 6 mm: the spring off), module_out (latched: its lower edge 10 mm
    above the slot's top, or its centre 30 mm away from the slot)."""
    st = getattr(env, "_rm", None)
    if st is None:
        st = env._rm = {"released": False, "free": False, "out": False, "changes": []}
    sp = env.spec; a, b = lever_deg(env, "a"), lever_deg(env, "b")
    up, tilt, dx, dy, low, c = module_geom(sp, env.part_state("module"))
    tnow = round(float(env.world.current_time), 4); rel = sp["levers"]["release_deg"]
    if not st["released"] and a >= rel and b >= rel:
        _set(env, LOCK_J, False); _set(env, EJECT_J, True); st["released"] = True
        st["changes"] += [{"joint": LOCK_J, "change": "jointEnabled -> False (both levers open)", "t": tnow, "levers_deg": [round(a, 2), round(b, 2)]},
                          {"joint": EJECT_J, "change": "jointEnabled -> True (the module pops up)", "t": tnow}]
        env.event("module_released", levers_deg=[round(a, 1), round(b, 1)], label="both latches open: the module pops up")
    if st["released"] and not st["free"] and up >= FREE_AT * 1000.0:
        _set(env, EJECT_J, False); st["free"] = True
        st["changes"].append({"joint": EJECT_J, "change": "jointEnabled -> False (the module lifted 6 mm)", "t": tnow})
        env.event("module_free", up_mm=round(up, 2), label="declared: lifted 6 mm, the module comes out freely")
    s0 = sp["slot"]["center_xy"]
    if st["free"] and not st["out"] and (up >= MOD_IN * 1000.0 + 10.0 or math.hypot(c[0] - s0[0], c[1] - s0[1]) >= 0.030):
        st["out"] = True
        env.event("module_out", up_mm=round(up, 2), label="the module is out of its slot")
    return {"lever_a_deg": round(a, 2), "lever_b_deg": round(b, 2), "module_up_mm": round(up, 2), "module_tilt_deg": round(tilt, 2),
            "tray_dx_mm": round(dx, 2), "tray_dy_mm": round(dy, 2), "tray_low_mm": round(low, 2),
            "module_released": bool(st["released"]), "module_free": bool(st["free"]), "module_out": bool(st["out"])}


def audit_extra(env):
    st = getattr(env, "_rm", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the latch levers are on revolute joints with spring drives; the module's lock and eject spring are D6 joints "
                    "world -> module, switched by the runtime hook: lock off and spring on once both levers are open past the "
                    "release angle, spring off once the module is lifted 6 mm. No pose writes to parts."}


def hud(env):
    try:
        st = getattr(env, "_rm", None) or {}
        up = module_geom(env.spec, env.part_state("module"))[0]
        return (f"Measured: latch levers {lever_deg(env, 'a'):.0f} / {lever_deg(env, 'b'):.0f} deg open · module {up:+.1f} mm up · "
                f"{'FREE' if st.get('free') else ('RELEASED' if st.get('released') else 'locked')}")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; b = sp["board"]; t = sp["tray"]; st = getattr(env, "_rm", None) or {}
    s = env.part_state("module"); up, tilt, dx, dy, low, c = module_geom(sp, s)
    tabs = {}
    for key, side in (("a", 1), ("b", -1)):
        ls = env.part_state("lever_" + key); R = _yaw_pitch(ls["quat_wxyz"])
        tip = np.asarray(ls["pos"], float) + R @ np.array([TAB_OUT - 0.003, 0.0, LEV[2] + TAB_T])
        tabs[key] = {"open_deg": round(lever_deg(env, key), 3), "tab_top_xyz": np.round(tip, 5).tolist(),
                     "side": "+x end of the slot" if side > 0 else "-x end of the slot"}
    objs = {"module": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "size_m": list(MOD),
                       "mass_kg": MOD_MASS, "up_m": round(up / 1000.0, 5),
                       "note": "pos = the middle of the module's lower edge; local x along its length, y across its thickness"},
            "levers": tabs}
    fx = {"board": {"center_xy": b["center_xy"], "yaw_deg": b["yaw_deg"], "size_m": list(BOARD), "top_z": b["top_z"],
                    "note": "fixed on its standoffs; local x along the slot"},
          "slot": {"center_xy": sp["slot"]["center_xy"], "size_m": list(SLOT), "top_z": sp["slot"]["top_z"],
                   "levers": {"pivot_local_x": [pivot_x(), -pivot_x()], "pivot_z": sp["levers"]["pivot_z"], "max_deg": LEV_MAX,
                              "tab_out_m": TAB_OUT,
                              "note": "each lever turns outward about its outer foot when its tab (reaching 18 mm outward at its "
                                      "top) is pressed down; the module is let go only while both are open far enough at once "
                                      "(how far is not reported)"}},
          "state": {"released": bool(st.get("released", False)), "free": bool(st.get("free", False))},
          "tray": {"center_xy": t["center_xy"], "yaw_deg": t["yaw_deg"], "inner_m": list(TRAY_IN), "floor_z": t["floor_z"], "rim_z": t["rim_z"]},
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a service cell would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    t = BT + STANDOFF + BOARD[2]
    return {
        "overview": MAIN_CAM,
        "board": ((0.60, -0.16, t + 0.28), (0.48, 0.05, t), 30.0),          # from above, onto the board
        "slot": ((0.62, -0.10, t + 0.08), (0.48, 0.05, t + 0.02), 40.0),    # low from the side, along the slot
    }
