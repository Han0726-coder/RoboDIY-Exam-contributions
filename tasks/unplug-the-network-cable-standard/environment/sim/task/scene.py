"""Scene module of the RoboDIY Exam task unplug-the-network-cable.

Unplug the blue network cable from the switch and leave its plug on the bench.

An electronics service cell in a warehouse bay (the ESD bench of the CPU task). An 8-port network switch lies on the
bench in front of the robot, its ports facing the robot (-x). All eight ports hold patch cables, side by side at the
ports' 14.5 mm pitch: each RJ45 plug sits 15 mm deep in its jack behind a snagless boot (24.5 mm long, 12.4 mm wide at
the jack, 8.4 mm at its tail) and its cable (6.5 mm thick) runs straight out 50 mm before it bends down out of the
way. Between two cables there are 8 mm; between two boots, 2.1 mm at the jack. One cable is blue: the one to unplug
(never at either end of the row). The plug's latch is under the boot's hood: a pad on the boot's top, 1.5-9 mm from
the jack, 11 mm wide, 3 mm proud of the boot, springy (a compliant contact, 8 N/mm). The jack holds the plug until the
latch is pressed (at least 3 N), and only while it is pressed; then the plug comes out once pulled harder than the
jack's grip (hidden: 12-22 N). Pressing hard on the plug, its boot or its cable from above bends the jack's contacts:
the jack's floor must never carry more than 50 N (median over any 0.1 s). The stock fingertips (18 x 15 mm) do not go
between the cables, and one push cannot hold the latch while another pulls.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool
or the plug can touch is a real PhysX collider (the bench, the switch with its eight jack pockets, the seven other
cables' boots, latches and cables: static; the blue cable's plug, boot, latch and cable: one rigid body); the cables'
bends down to the bench and the bay around the cell are visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the jack's hold on the blue plug, a D6 joint world -> plug
that resists only pull-out (transX limited to 0..20 mm into the jack; rotations and the other axes left to the jack's
pocket), whose break force the runtime hook sets to the hidden grip while the latch is pressed (robot or tool contact
force on the latch pad of at least 3 N, measured from the contact points over the last 1/30 s) and back to 1e4 N when
it is let go, until the plug has come loose (1.5 mm out).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "unplug-the-network-cable"
TITLE = "Unplug the network cable"
GOAL = "Unplug the blue network cable from the switch and leave its plug on the bench."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 88000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · jack hold = declared joint released while the latch is pressed (its grip hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the jack grips the plug once its latch is pressed."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.12, 0.72, 1.12), (0.47, 0.0, 0.80), 30.0)
PIP_OFF = (-0.10, 0.09, 0.06)
PIP_FOCAL = 45.0
PARTS = {"plug": ROOT + "/Plug"}
SEALABLE = {"plug": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HOLD_J = ROOT + "/Mech/JackHold"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

N_PORTS, PITCH = 8, 0.0145                    # the switch's ports (one row) and their pitch along y
SWITCH = (0.105, 0.160, 0.033)                # its body: deep (x, from its front face), wide (y), tall
ZP = 0.0150                                   # the ports' axis above the bench
POCKET = (0.016, 0.0061, 0.0041)              # a jack's pocket: deep (x), half wide (y), half tall (z)
PLUG = (0.015, 0.00585, 0.0040)               # the plug in it: long (x, into the jack from its face), half wide, half tall
BOOT = (0.0245, (0.0062, -0.0045, 0.0050), (0.0042, -0.0040, 0.0040))   # the boot: long; at the jack: half wide, bottom, top; at its tail
LATCH = (-0.0090, -0.0015, 0.0055, 0.0048, 0.0080)    # the latch pad on the boot's top: x from, x to (from the jack's face), half wide, bottom, top
CABLE = (-0.0745, -0.0245, 0.00325)           # the cable's straight part: x from, x to, half thick (square section)
PLUG_MASS, PLUG_COM = 0.040, (-0.010, 0.0, 0.0)
MU_PLUG, MU_BOOT, MU_JACKET = 0.30, 0.15, 0.50
LATCH_K = (8000.0, 40.0)                      # the latch tab's spring: a compliant contact (N/m, N s/m)
PRESS_N, LOOSE_OUT = 3.0, 0.0015
LOCK_N = 1.0e4
GRIP = (12.0, 22.0)                           # the jack's grip on the plug once the latch is pressed (N; hidden)
JACK_LIMIT_N = 50.0                           # what the jack's floor may carry
COLOURS = [("CableGrey", (.55, .56, .57)), ("CableYellow", (.85, .70, .12)), ("CableGrey2", (.40, .41, .42)),
           ("CableGreen", (.15, .50, .22)), ("CableWhite", (.86, .86, .84)), ("CableRed", (.70, .12, .10)),
           ("CableGrey3", (.62, .62, .60))]


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    xf, sy = 0.50 + j(0.015), 0.00 + j(0.020)                    # the switch's front face (x), the middle of its row (y)
    target = int(rng.integers(1, N_PORTS - 1))                   # the blue cable's port (0-based, never an end one)
    order = [int(v) for v in rng.permutation(len(COLOURS))]       # the other cables' colours
    grip = float(rng.uniform(*GRIP))                             # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    ports = [sy + (k - (N_PORTS - 1) / 2) * PITCH for k in range(N_PORTS)]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": BT + 0.15,
        "switch": {"face_x": round(xf, 5), "row_y": round(sy, 5), "ports_y": r5(ports), "port_z": round(BT + ZP, 5), "pitch": PITCH,
                   "body": list(SWITCH), "pocket": list(POCKET)},
        "plug": {"port": target, "seat_xyz": r5([xf, ports[target], BT + ZP - (POCKET[2] - PLUG[2])]), "grip_N": round(grip, 3),
                 "mass": PLUG_MASS},
        "others": {"ports": [k for k in range(N_PORTS) if k != target], "colours": [COLOURS[i][0] for i in order[:N_PORTS - 1]]},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["plug.grip_N (how hard the jack grips the plug once its latch is pressed)"],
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
def _boot_points():
    """The boot's convex hull in the plug's frame (origin = the port's axis at the jack's face; x into the jack)."""
    L, (w0, b0, t0), (w1, b1, t1) = BOOT
    pts = []
    for x, w, b, t in ((-0.0005, w0, b0, t0), (-L, w1, b1, t1)):
        for y in (-w, w):
            for z in (b, t):
                pts.append([x, y, z])
    return pts


def _bar(p0, p1, h):
    """The 8 corners of a square bar (half thickness h) from p0 to p1 in the x-z plane."""
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float); d = p1 - p0; n = np.array([-d[2], 0.0, d[0]]) / max(1e-9, math.hypot(d[0], d[2]))
    pts = []
    for p in (p0, p1):
        for sy in (-h, h):
            for sn in (-h, h):
                q = p + n * sn; pts.append([float(q[0]), float(sy), float(q[2])])
    return pts


DROOP = [(-0.0745, 0.0), (-0.0920, -0.0040), (-0.1040, -0.0100), (-0.1400, -0.0112), (-0.2600, -0.0112)]


def _cable_parts(A, P, cable_mat, boot_mat, latch_mat, pm_boot, pm_jacket, collide, pm_latch=None):
    """One patch cable's outside part (boot, latch pad, straight cable; the bend down to the bench, visual), in the
    plug's frame under P. collide: add colliders (static when P is not a rigid body)."""
    h = A.hull(P + "/Boot", _boot_points(), boot_mat)
    if collide:
        h2 = A.hull(P + "/BootCol", _boot_points()); A.make_collider(h2, pm_boot, .0003); UsdGeom.Imageable(h2).MakeInvisible()
    x0, x1, hw, z0, z1 = LATCH
    lc, ls = ((x0 + x1) / 2, 0.0, (z0 + z1) / 2), (x1 - x0, 2 * hw, z1 - z0)
    A.box(P + "/Latch", lc, ls, latch_mat, .0006)
    for k in range(3):                                               # the hood's grip ridges (visual)
        A.box(P + f"/Ridge{k}", (x0 + 0.0015 + 0.0022 * k, 0.0, z1 + 0.0002), (0.0008, 2 * hw - 0.002, 0.0004), latch_mat, .0001)
    if collide:
        A.collider_box(P + "/LatchCol", lc, ls, pm_latch or pm_boot, .0003)
    c0, c1, ch = CABLE
    A.prism(P + "/Cable", ((c0 + c1) / 2, 0.0, 0.0), ch, c1 - c0, cable_mat, 16, axis="X")
    if collide:
        A.collider_box(P + "/CableCol", ((c0 + c1) / 2, 0.0, 0.0), (c1 - c0, 2 * ch, 2 * ch), pm_jacket, .0003)
    for k in range(len(DROOP) - 1):
        (xa, za), (xb, zb) = DROOP[k], DROOP[k + 1]
        A.hull(P + f"/Bend{k}", _bar((xa, 0.0, za), (xb, 0.0, zb), ch * 0.98), cable_mat)


def add_task(A, spec):
    """The switch (static: its body as blocks round eight jack pockets, the floor under the pockets its own collider;
    LEDs and label visual), the seven other cables (static: boot, latch pad, cable; their plugs in the jacks visual),
    the blue cable (a rigid body, origin = the port's axis at the jack's face when seated, x into the jack: the plug,
    the boot, the latch pad, the straight cable; its bend down, visual)."""
    sw = spec["switch"]; xf = sw["face_x"]; sy = sw["row_y"]; zp = sw["port_z"]; D, W, H = SWITCH; pd, pw, ph = POCKET
    P = ROOT + "/Switch"; ps = A.pmat("switch", .4, .35)
    body = A.mat("SwitchGrey", (.22, .23, .25), .45, .5); black = A.mat("JackBlack", (.03, .03, .035), .6)
    ys = sw["ports_y"]

    def blk(name, x0, x1, y0, y1, z0, z1, mat=body, coll=True):
        c, s = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0)
        A.box(P + "/" + name, c, s, mat, .0004)
        if coll:
            A.collider_box(P + "/" + name + "Col", c, s, ps, .0003)
    A.box(P + "/JackFloor", (xf + pd / 2, sy, (BT + zp - ph) / 2), (pd, W, zp - ph - BT), body, .0004)
    A.collider_box(P + "/JackFloorCol", (xf + pd / 2, sy, (BT + zp - ph) / 2), (pd, W, zp - ph - BT), ps, .0003)
    blk("Top", xf, xf + pd, sy - W / 2, sy + W / 2, zp + ph, BT + H)
    edges = [sy - W / 2] + sum([[y - pw, y + pw] for y in ys], []) + [sy + W / 2]
    for k in range(0, len(edges), 2):
        blk(f"Sep{k // 2}", xf, xf + pd, edges[k], edges[k + 1], zp - ph, zp + ph)
    blk("Back", xf + pd, xf + D, sy - W / 2, sy + W / 2, BT, BT + H)
    for k, y in enumerate(ys):                                       # the pockets' backs and shields, LEDs (visual)
        A.box(P + f"/PocketBack{k}", (xf + pd - 0.0005, y, zp), (0.001, 2 * pw, 2 * ph), black, .0001)
        A.box(P + f"/Shield{k}", (xf - 0.0002, y, zp + ph + 0.0006), (0.0004, 2 * pw + 0.001, 0.0012), A.mat("ShieldSteel", (.75, .76, .77), .3, .9), .0001)
        A.box(P + f"/LED{k}", (xf - 0.0003, y - 0.004, zp + ph + 0.0040), (0.0006, 0.0025, 0.0018),
              A.mat("LEDGreen", (.1, .6, .2), .3, 0, emissive=(.4, 2.4, .6)), .0001)
        A.box(P + f"/LEDB{k}", (xf - 0.0003, y + 0.004, zp + ph + 0.0040), (0.0006, 0.0025, 0.0018),
              A.mat("LEDAmber", (.7, .5, .1), .3, 0, emissive=(2.2, 1.4, .2)), .0001)
    A.box(P + "/Label", (xf - 0.0002, sy - W / 2 + 0.010, BT + H - 0.006), (0.0004, 0.012, 0.004), A.mat("LabelWhite", (.85, .85, .85), .5), .0001)
    A.box(P + "/Vents", (xf + D / 2, sy, BT + H + 0.0002), (D - 0.02, W - 0.03, 0.0004), A.mat("VentDark", (.12, .12, .13), .6), .0001)
    # the plugs are opaque: a translucent one was drawn black through the switch and hid the latch pads from the cameras
    clear = A.mat("PlugClear", (.85, .88, .90), .15); gold = A.mat("ContactGold", (.90, .72, .25), .3, .9)
    pm_boot = A.pmat("boot", MU_BOOT, MU_BOOT - 0.03, combine="min"); pm_jacket = A.pmat("jacket", MU_JACKET, MU_JACKET - 0.05)
    pm_latch = A.pmat("latch_tab", MU_BOOT, MU_BOOT - 0.03, combine="min")                 # the springy latch tab: a compliant contact
    lx = PhysxSchema.PhysxMaterialAPI(pm_latch.GetPrim())
    lx.CreateCompliantContactStiffnessAttr(LATCH_K[0]); lx.CreateCompliantContactDampingAttr(LATCH_K[1])
    # the other cables (static)
    o = spec["others"]
    for k, col in zip(o["ports"], o["colours"]):
        rgb = dict(COLOURS)[col]; C = ROOT + f"/Cables/C{k}"
        A.xform(C, (xf, ys[k], spec["plug"]["seat_xyz"][2]), 0.0)
        cm = A.mat(col, rgb, .55); bm = A.mat(col + "Boot", tuple(min(1.0, v * 1.08) for v in rgb), .5)
        A.box(C + "/Plug", (PLUG[0] / 2, 0.0, 0.0), (PLUG[0], 2 * PLUG[1], 2 * PLUG[2]), clear, .0005)
        _cable_parts(A, C, cm, bm, bm, pm_boot, pm_jacket, True, pm_latch)
    # the blue cable (a rigid body)
    pl = spec["plug"]; G = PARTS["plug"]; sx_, sy_, sz_ = pl["seat_xyz"]
    prim = S._rigid(A, G, (sx_, sy_, sz_), 0.0, PLUG_MASS)
    m_ = UsdPhysics.MassAPI(prim); m_.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in PLUG_COM]))
    m_.CreateDiagonalInertiaAttr(Gf.Vec3f(5e-6, 3e-5, 3e-5))
    PhysxSchema.PhysxRigidBodyAPI(prim).CreateAngularDampingAttr(1.0)
    blue = A.mat("CableBlue", (.10, .30, .80), .5); bboot = A.mat("BootBlue", (.12, .36, .88), .45)
    A.box(G + "/Plug", (PLUG[0] / 2 - 0.00025, 0.0, 0.0), (PLUG[0] + 0.0005, 2 * PLUG[1], 2 * PLUG[2]), clear, .0005)
    A.collider_box(G + "/PlugCol", (PLUG[0] / 2 - 0.00025, 0.0, 0.0), (PLUG[0] + 0.0005, 2 * PLUG[1], 2 * PLUG[2]), A.pmat("rj45", MU_PLUG, MU_PLUG - 0.05), .0003)
    for k in range(8):                                               # the contacts (visual)
        A.box(G + f"/Pin{k}", (PLUG[0] - 0.004, -0.0045 + 0.0013 * k, PLUG[2] - 0.0003), (0.006, 0.0006, 0.0008), gold, .0001)
    _cable_parts(A, G, blue, bboot, A.mat("LatchBlue", (.08, .26, .70), .45), pm_boot, pm_jacket, True, pm_latch)
    return {"switch": P, "plug": G, "cables": ROOT + "/Cables"}


def post_build(H, spec):
    """Declared mechanism: the jack's hold on the blue plug, a D6 joint world -> plug at its seat that resists only
    pull-out (transX limited to 0..20 mm into the jack; the other axes free: the pocket's contacts hold the plug),
    break force 1e4 N; the runtime hook sets it to the hidden grip while the latch is pressed."""
    stage = H["stage"]; pl = spec["plug"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    j = UsdPhysics.Joint.Define(stage, HOLD_J)
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["plug"])])
    prim = j.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(prim, "transX"); la.CreateLowAttr(0.0); la.CreateHighAttr(0.020)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    j.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in pl["seat_xyz"]])); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateBreakForceAttr(LOCK_N); j.CreateBreakTorqueAttr(LOCK_N)
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    return {"jack_hold": HOLD_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (-0.6, -1.3, 1.9), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (1.6, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.40, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Switch/JackFloor" in p: return "jack floor"
    if "/Switch" in p: return "switch"
    if "/Cables/" in p: return "other cables"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def plug_geom(spec, st):
    """The plug from its seat: how far out of the jack (along -x), up, its tilt; the latch pad and the cable in the world."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); s = spec["plug"]["seat_xyz"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    x0, x1, hw, z0, z1 = LATCH; c0, c1, ch = CABLE
    lat = [p + R @ np.array([x, 0.0, z1]) for x in (x0, x1)]
    cab = [p + R @ np.array([x, 0.0, 0.0]) for x in (c0, c1)]
    return {"p": p, "R": R, "out": float(s[0] - p[0]), "up": float(p[2] - s[2]), "tilt": tilt, "latch": lat, "cable": cab}


def _st(env):
    st = getattr(env, "_nc", None)
    if st is None:
        st = env._nc = {"pressed": False, "ever": False, "loose": False, "out": False, "changes": [], "pose": None,
                        "step": None, "sum": 0.0, "tick": 0.0, "jack": [], "jack_max": 0.0}
    return st


def on_contact_wants(n0, n1):
    return ("plug" in (n0, n1)) and any(n.startswith("tool:") or n.startswith("robot:") for n in (n0, n1))


def on_contact(env, n0, n1, pts, friction=None):
    """The robot's and its tools' push on the latch pad: the normal impulses of their contact points on the pad (in the
    plug's frame: over the pad's top, between its ends), summed per physics step; the largest step of each 1/30 s."""
    st = _st(env)
    if st["pose"] is None:
        return
    k = int(env.world.current_time_step_index)
    if k != st["step"]:
        st["tick"] = max(st["tick"], st["sum"]); st["sum"] = 0.0; st["step"] = k
    p, R = st["pose"]; x0, x1, hw, z0, z1 = LATCH
    try:
        from robodiy_sim.env import DT
    except Exception:
        DT = 1.0 / 240
    for pos, imp in pts:
        l = R.T @ (np.asarray(pos, float) - p)
        if x0 - 0.001 <= l[0] <= x1 + 0.001 and abs(l[1]) <= hw + 0.001 and l[2] >= z0 + 0.0005:
            st["sum"] += abs(float((R.T @ np.asarray(imp, float))[2])) / DT


def jack_force(env):
    """The plug's push on the jack's floor, averaged over the last 1/30 s (N of the pair's contact row)."""
    v = (getattr(env, "contact_tick", None) or {}).get("jack floor|plug")
    return 0.0 if v is None else float(env._contact_row(v)["N"])


def extra_state(env):
    """30 Hz: plug_out_mm (how far the plug has come out of its jack, along -x), plug_up_mm, plug_tilt_deg, latch_N (the
    robot's push on the latch pad over the last 1/30 s), latch_pressed, jack_floor_N (the plug's push on the jack's floor,
    averaged over the last 1/30 s). The runtime hook sets the jack hold's break force to the hidden grip while the latch is pressed (>= 3 N)
    and back to 1e4 N when it is let go, until the plug has come loose (1.5 mm out). Events: latch_pressed,
    plug_loose, plug_out (16 mm out: its front clear of the jack), jack_overloaded (> 50 N, median over 0.1 s)."""
    st = _st(env); sp = env.spec; ps = env.part_state("plug"); g = plug_geom(sp, ps)
    st["pose"] = (g["p"], g["R"])
    f = max(st["tick"], st["sum"]); st["tick"] = 0.0; st["sum"] = 0.0; st["step"] = None
    jf = jack_force(env); tnow = round(float(env.world.current_time), 4)
    st["jack"] = st["jack"][-2:] + [jf]; jm = sorted(st["jack"])[1] if len(st["jack"]) == 3 else 0.0     # the median over 0.1 s
    if jm > st["jack_max"]:
        if st["jack_max"] <= JACK_LIMIT_N < jm:
            env.event("jack_overloaded", label="the jack's contacts are bent: more than 50 N on its floor")
        st["jack_max"] = jm
    if not st["loose"]:
        want = f >= PRESS_N
        if want != st["pressed"]:
            st["pressed"] = want
            UsdPhysics.Joint(env.stage.GetPrimAtPath(HOLD_J)).GetBreakForceAttr().Set(float(sp["plug"]["grip_N"]) if want else LOCK_N)
            st["changes"].append({"joint": HOLD_J, "change": "breakForce -> %s" % ("the hidden grip (latch pressed)" if want else "1e4 N (latch let go)"), "t": tnow})
            if want and not st["ever"]:
                st["ever"] = True
                env.event("latch_pressed", label="the latch is pressed")
        if g["out"] > LOOSE_OUT:
            st["loose"] = True
            env.event("plug_loose", label="the plug is loose in its jack")
    if not st["out"] and g["out"] > 0.016:
        st["out"] = True
        env.event("plug_out", label="the plug is out of the jack")
    st["f"] = f; st["jf"] = jf
    return {"plug_out_mm": round(1000 * g["out"], 2), "plug_up_mm": round(1000 * g["up"], 2), "plug_tilt_deg": round(g["tilt"], 2),
            "latch_N": round(f, 2), "latch_pressed": bool(st["pressed"]), "jack_floor_N": round(jf, 2)}


def audit_extra(env):
    st = getattr(env, "_nc", None) or {}
    return {"declared_joint_changes": st.get("changes", []), "jack_floor_max_N": round(float(st.get("jack_max", 0.0)), 2),
            "note": "the jack's hold is a D6 joint world -> plug (transX 0..20 mm into the jack) whose break force the runtime hook "
                    "sets to the hidden grip while the robot or a tool pushes the latch pad with at least 3 N, and back to 1e4 N when it is "
                    "let go, until the plug has come loose. No pose writes."}


def hud(env):
    try:
        g = plug_geom(env.spec, env.part_state("plug")); st = getattr(env, "_nc", None) or {}
        return f"Measured: plug {1000 * g['out']:.0f} mm out · latch {'pressed' if st.get('pressed') else 'free'}"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    s = env.spec["plug"]["seat_xyz"]
    return np.array([s[0] - 0.02, s[1], s[2] + 0.005])


def privileged_observation(env):
    sp = env.spec; sw = sp["switch"]; pl = sp["plug"]
    ps = env.part_state("plug"); g = plug_geom(sp, ps); st = getattr(env, "_nc", None) or {}
    x0, x1, hw, z0, z1 = LATCH; c0, c1, ch = CABLE
    objs = {"plug": {"pos": np.round(ps["pos"], 5).tolist(), "quat_wxyz": np.round(ps["quat_wxyz"], 5).tolist(), "out_m": round(g["out"], 5),
                     "mass_kg": PLUG_MASS, "plug_m": [PLUG[0], 2 * PLUG[1], 2 * PLUG[2]], "boot_m": {"long": BOOT[0], "at_jack": BOOT[1], "at_tail": BOOT[2]},
                     "latch": {"x_range": [round(float(g["latch"][0][0]), 5), round(float(g["latch"][1][0]), 5)], "top_z": round(float(g["latch"][0][2]), 5),
                               "half_width_m": hw, "local": list(LATCH), "pressed": bool(st.get("pressed", False)), "push_N": round(float(st.get("f", 0.0)), 2),
                               "friction": MU_BOOT},
                     "cable": {"x_range": [round(float(g["cable"][0][0]), 5), round(float(g["cable"][1][0]), 5)], "axis_z": round(float(g["cable"][1][2]), 5),
                               "half_thick_m": ch, "friction": MU_JACKET},
                     "note": "pos = the port's axis at the jack's face while seated (x into the jack); the plug 15 mm in the jack, the boot "
                             "24.5 mm outside it, the latch pad on the boot's top (pressed: held down with at least 3 N), the cable's straight "
                             "part 50 mm (square 6.5 mm); held in the jack until pulled while the latch is pressed; how hard the jack then grips "
                             "the plug is not reported"}}
    fx = {"switch": {"face_x": sw["face_x"], "row_y": sw["row_y"], "ports_y": sw["ports_y"], "port_z": sw["port_z"], "pitch_m": PITCH,
                     "body_m": list(SWITCH), "blue_port": pl["port"], "cable_gap_m": round(PITCH - 2 * CABLE[2], 5),
                     "boot_gap_at_jack_m": round(PITCH - 2 * BOOT[1][0], 5)},
          "jack_floor_N": round(float(st.get("jf", 0.0)), 2), "jack_floor_limit_N": JACK_LIMIT_N, "latch_press_N": PRESS_N,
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


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "ports": ((0.33, -0.17, BT + 0.10), (0.50, 0.0, BT + 0.012), 30.0),
        "ports_top": ((0.43, 0.0, BT + 0.32), (0.48, 0.0, BT + 0.01), 34.0),
        "bench": ((0.20, -0.45, BT + 0.30), (0.42, -0.10, BT + 0.01), 30.0),
    }
