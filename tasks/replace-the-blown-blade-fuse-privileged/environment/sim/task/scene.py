"""Scene module of the RoboDIY Exam task replace-the-blown-blade-fuse.

Replace the blown fuse in the fuse box: pull it out, drop it in the scrap bin, and push a spare fuse of the same rating
into its socket.

An electronics service cell in a warehouse bay. On an ESD workbench (aluminium profile frame, grey-green ESD mat, the
robot on a riser plate) lies an open black fuse box (150 x 120 x 40 mm). Its deck carries a crowded field of 24 ATO
blade fuses in 3 rows of 8 (heads 19.1 x 5.1 x 12 mm, colour = rating): inside a row the heads stand 6.6 mm apart
(1.5 mm gaps between their broad faces); the rows are 23.1 mm apart (4.0 mm gaps between the head ends); a rim 8 mm high
rings the field 4 mm from the outer heads; two relays stand beside it. One fuse (never at the end of a row) is blown:
its head is scorched black on top. A grey spare-fuse card on the bench holds three spare fuses of three different
ratings, one of them the blown fuse's rating; an open scrap bin stands on the other side.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a
workpiece can touch is a real PhysX collider; the bay around the cell is visual only. The 23 good fuses are fixed to
the box (seated firmly: static colliders). The blown fuse and the spares are free rigid bodies; a fuse's blades are
modelled as a 15.0 x 4.0 x 6.5 mm block under the head, a socket as a 15.6 x 4.6 x 8 mm pocket with a 0.8 mm lead-in.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Retention/): the blown fuse's grip in its socket is a breakable D6
joint between the world (the box is static) and the fuse: it resists only pull-out (transZ upper limit 0; push-in,
tilt and sideways motion are left to the pocket contacts); PhysX breaks it when the pull exceeds the hidden pull-out
force (15-35 N). The emptied socket has no grip modelled: a spare only rests in it. The free fuses' mass (20 g) and
inertias (1e-5 kg m2) are raised for solver stability: at 8 g and 1e-6 the squeeze of a jaw sank into the head.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "replace-the-blown-blade-fuse"
TITLE = "Replace the blown blade fuse"
GOAL = ("Replace the blown fuse in the fuse box: pull it out, drop it in the scrap bin, and push a spare fuse of the "
        "same rating into its socket.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 21000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · fuse grip = declared breakable joint (pull-out force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: the force it takes to pull the blown fuse out."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.40, -0.95, 1.42), (0.38, 0.0, 0.86), 30.0)
PIP_OFF = (0.20, -0.22, 0.16)
PIP_FOCAL = 50.0
PARTS = {"blown_fuse": ROOT + "/BlownFuse", "spare_1": ROOT + "/Spare1", "spare_2": ROOT + "/Spare2", "spare_3": ROOT + "/Spare3"}
SEALABLE = {"blown_fuse": False, "spare_1": False, "spare_2": False, "spare_3": False}
DECLARED_JOINTS = [ROOT + "/Retention/"]
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True                              # a 0.36 rad Lula null-space jump jerked the hand 6 mm down while lifting a spare out of the card (measured)

# ATO blade fuse (metres): head = the plastic body above the box deck; blade block = the two blades' envelope below it
HEAD = (0.0051, 0.0191, 0.0120)               # thickness (local x), width (local y, the blade-to-blade axis), height
BLADE = (0.0040, 0.0150, 0.0065)
FUSE_MASS, FUSE_I = 0.020, 1e-5
POCKET = (0.0046, 0.0156, 0.0080)             # socket pocket: 0.3 mm play per side, 8 mm deep (1.5 mm below the blades)
CHAMFER = 0.0008
COLS, ROWS = 8, 3
COL_PITCH = HEAD[0] + 0.0015                  # 6.6 mm: 1.5 mm gaps between broad faces in a row
ROW_PITCH = HEAD[1] + 0.0040                  # 23.1 mm: 4.0 mm gaps between head ends of neighbouring rows
RIM_GAP, RIM_T, RIM_H = 0.0040, 0.003, 0.008
DECK_H = 0.040                                # deck top above the worktop
BOX = {"x": [-0.050, 0.100], "y": [-0.060, 0.060]}   # box body around the field centre (box frame)
RATINGS = [5.0, 7.5, 10.0, 15.0, 20.0, 25.0, 30.0]
COLORS = {5.0: (.80, .66, .45), 7.5: (.42, .24, .10), 10.0: (.72, .06, .05), 15.0: (.08, .26, .75),
          20.0: (.92, .76, .08), 25.0: (.86, .86, .84), 30.0: (.12, .55, .18)}
COLOR_NAMES = {5.0: "tan", 7.5: "brown", 10.0: "red", 15.0: "blue", 20.0: "yellow", 25.0: "white", 30.0: "green"}
HOLDER = {"size": [0.110, 0.034, 0.016], "slot_x": [-0.032, 0.0, 0.032]}
BIN = {"inner": [0.090, 0.070], "wall_h": 0.036, "wall_t": 0.003, "floor_t": 0.003}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    box_xy = [0.50 + j(.020), 0.03 + j(.030)]; box_yaw = j(6.0)
    row, col = int(rng.integers(0, ROWS)), int(rng.integers(1, COLS - 1))
    grid = [[float(rng.choice(RATINGS)) for _ in range(COLS)] for _ in range(ROWS)]
    blown = float(rng.choice([7.5, 10.0, 15.0, 20.0])); grid[row][col] = blown
    others = [r for r in RATINGS if r != blown]; rng.shuffle(others)
    spares = [blown, float(others[0]), float(others[1])]; rng.shuffle(spares)
    holder_xy, holder_yaw = [0.34 + j(.020), -0.25 + j(.020)], j(5.0)
    bin_xy = [0.33 + j(.020), 0.28 + j(.020)]
    pull_N = float(rng.uniform(15.0, 35.0))                                            # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    deck = BT + DECK_H
    sockets = []
    for r in range(ROWS):
        for c in range(COLS):
            lx, ly = (c - (COLS - 1) / 2) * COL_PITCH, (r - (ROWS - 1) / 2) * ROW_PITCH
            wx, wy = _rot(box_yaw, lx, ly)
            sockets.append({"row": r, "col": c, "local_xy": r5([lx, ly]), "xy": r5([box_xy[0] + wx, box_xy[1] + wy]), "rating_A": grid[r][c]})
    tgt = sockets[row * COLS + col]
    slots = []
    for k, sx in enumerate(HOLDER["slot_x"]):
        wx, wy = _rot(holder_yaw, sx, 0.0)
        slots.append({"slot": k + 1, "xy": r5([holder_xy[0] + wx, holder_xy[1] + wy]), "rating_A": spares[k], "part": f"spare_{k + 1}"})
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": deck + HEAD[2] + 0.06,
        "fusebox": {"center_xy": r5(box_xy), "yaw_deg": round(box_yaw, 3), "deck_z": round(deck, 5), "body": BOX, "rim": {"gap": RIM_GAP, "t": RIM_T, "h": RIM_H},
                    "rows": ROWS, "cols": COLS, "col_pitch": round(COL_PITCH, 5), "row_pitch": round(ROW_PITCH, 5),
                    "sockets": sockets, "target": {"row": row, "col": col, "xy": tgt["xy"], "local_xy": tgt["local_xy"]}},
        "fuse": {"head": list(HEAD), "blade_block": list(BLADE), "mass": FUSE_MASS, "inertia": FUSE_I, "mu": 0.55},
        "pocket": {"size": list(POCKET), "chamfer": CHAMFER},
        "blown": {"rating_A": blown, "color": COLOR_NAMES[blown], "pull_out_force_N": round(pull_N, 3)},
        "holder": {"center_xy": r5(holder_xy), "yaw_deg": round(holder_yaw, 3), "top_z": round(BT + HOLDER["size"][2], 5), "size": HOLDER["size"], "slots": slots},
        "bin": {"center_xy": r5(bin_xy), "inner": BIN["inner"], "floor_z": round(BT + BIN["floor_t"], 5), "rim_z": round(BT + BIN["floor_t"] + BIN["wall_h"], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["blown.pull_out_force_N (the force that pulls the blown fuse out of its socket)"],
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
def _fuse_mats(A):
    m = {r: A.mat("FuseHead" + str(r).replace(".", "p"), COLORS[r], .32) for r in RATINGS}
    m["metal"] = A.mat("FuseTin", (.78, .78, .74), .25, 1.)
    m["scorch"] = A.mat("FuseScorch", (.025, .02, .018), .9)
    m["soot"] = A.mat("FuseSoot", (.10, .08, .07), .85)
    return m


def _fuse_head_visual(A, path, rating, fm, blown=False):
    """Head of an ATO blade fuse in its own frame (origin = centre of the head's bottom face): the coloured body, the two
    tin test points on top; a blown fuse has a black scorch mark on top and soot down its broad faces."""
    hx, hy, hz = HEAD
    A.box(path + "/Head", (0, 0, hz / 2), HEAD, fm[rating], .0004)
    for s in (-1, 1):
        A.box(path + f"/TestPoint{'N' if s < 0 else 'P'}", (0, s * 0.0068, hz + 0.0001), (0.0022, 0.0018, 0.0002), fm["metal"], .00005)
    if blown:
        A.box(path + "/Scorch", (0, 0, hz + 0.00012), (hx - 0.0006, 0.0085, 0.00024), fm["scorch"], .00005)
        for s in (-1, 1):
            A.box(path + f"/Soot{'N' if s < 0 else 'P'}", (s * (hx / 2 + 0.00006), 0, hz - 0.0028), (0.00012, 0.0075, 0.0050), fm["soot"], .00003)


def _free_fuse(A, path, xyz, yaw, rating, fm, pm, blown=False):
    """A free fuse (rigid body): head + blade block colliders, the tin blades as visuals."""
    prim = S.rigid(A, path, xyz, yaw, FUSE_MASS)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(FUSE_I, FUSE_I, FUSE_I))
    _fuse_head_visual(A, path, rating, fm, blown)
    for s in (-1, 1):
        A.box(path + f"/Blade{'N' if s < 0 else 'P'}", (0, s * 0.0052, -BLADE[2] / 2), (0.0006, 0.0046, BLADE[2]), fm["metal"], .0001)
    A.collider_box(path + "/HeadCol", (0, 0, HEAD[2] / 2), HEAD, pm, .0003)
    A.collider_box(path + "/BladeCol", (0, 0, -BLADE[2] / 2), BLADE, pm, .0003)
    return prim


def _deck_with_pockets(A, P, x0, x1, y0, y1, pockets, z_top, layer, mat, pm, chamfer=0.0):
    """The top `layer` of a block [x0,x1] x [y0,y1] below z_top, with rectangular pockets (cx, cy) of POCKET's footprint
    (long side along y): visual + collider pieces. One pocket: strips along x on both sides of it (their mouth edges
    bevelled by `chamfer`) and two end blocks; several pockets in a row along x: plain pieces."""
    px, py = POCKET[0] / 2, POCKET[1] / 2
    pieces = []
    if len(pockets) == 1:
        cx, cy = pockets[0]
        pieces += [("YS", (x0, y0), (x1, cy - py), 1, 1), ("YN", (x0, cy + py), (x1, y1), 1, -1),
                   ("XW", (x0, cy - py), (cx - px, cy + py), 0, 1), ("XE", (cx + px, cy - py), (x1, cy + py), 0, -1)]
    else:
        cur = x0
        for cx, cy in sorted(pockets):
            pieces += [("X", (cur, y0), (cx - px, y1), 0, 0), ("YS", (cx - px, y0), (cx + px, cy - py), 0, 0),
                       ("YN", (cx - px, cy + py), (cx + px, y1), 0, 0)]
            cur = cx + px
        pieces.append(("X", (cur, y0), (x1, y1), 0, 0))
    for k, (nm, lo2, hi2, axis, sign) in enumerate(pieces):
        lo = np.array([lo2[0], lo2[1], z_top - layer]); hi = np.array([hi2[0], hi2[1], z_top])
        if np.any(hi - lo <= 1e-6):
            continue
        path = P + f"/Deck{k}_{nm}"
        if chamfer > 0 and sign != 0:
            h = A.chamfered_bar(path, lo, hi, axis, sign, chamfer, True, mat)
            A.make_collider(h, pm, .0003)
        else:
            A.box(path, (lo + hi) / 2, hi - lo, mat, .0003)
            A.collider_box(path + "_col", (lo + hi) / 2, hi - lo, pm, .0003)


def add_task(A, spec):
    out = {}
    fm = _fuse_mats(A)
    pa66 = A.mat("FuseBoxPA66", (.035, .035, .04), .55)
    relay_m = A.mat("RelayBlack", (.02, .02, .025), .45)
    label = A.mat("LabelWhite", (.86, .86, .83), .6)
    pm_box = A.pmat("fusebox_pa66", .45, .40)
    pm_fuse = A.pmat("fuse_head", spec["fuse"]["mu"], spec["fuse"]["mu"] - .05)
    fb = spec["fusebox"]; bx, by = fb["center_xy"]; yaw = fb["yaw_deg"]; deck = fb["deck_z"]
    PB = ROOT + "/FuseBox"
    A.xform(PB, (bx, by, deck), yaw)
    x0, x1 = BOX["x"]; y0, y1 = BOX["y"]
    tl = fb["target"]["local_xy"]
    A.box(PB + "/Body", ((x0 + x1) / 2, (y0 + y1) / 2, -(DECK_H + POCKET[2]) / 2), (x1 - x0, y1 - y0, DECK_H - POCKET[2]), pa66, .003)
    A.collider_box(PB + "/BodyCol", ((x0 + x1) / 2, (y0 + y1) / 2, -(DECK_H + POCKET[2]) / 2), (x1 - x0, y1 - y0, DECK_H - POCKET[2]), pm_box)
    _deck_with_pockets(A, PB, x0, x1, y0, y1, [tuple(tl)], 0.0, POCKET[2], pa66, pm_box, CHAMFER)
    A.box(PB + "/PocketFloor", (tl[0], tl[1], -POCKET[2] + 0.0002), (POCKET[0] - 0.0002, POCKET[1] - 0.0002, 0.0004), A.mat("PocketDark", (.01, .01, .012), .7), .0001)
    for s in (-1, 1):                                                  # the socket's tin contacts at the pocket bottom (visual)
        A.box(PB + f"/PocketContact{'N' if s < 0 else 'P'}", (tl[0], tl[1] + s * 0.0052, -POCKET[2] + 0.0025), (0.0012, 0.003, 0.004), fm["metal"], .0001)
    # rim around the fuse field
    hxi = (COLS - 1) / 2 * COL_PITCH + HEAD[0] / 2 + RIM_GAP; hyi = (ROWS - 1) / 2 * ROW_PITCH + HEAD[1] / 2 + RIM_GAP
    rims = {"RimXn": ((-hxi - RIM_T / 2, 0, RIM_H / 2), (RIM_T, 2 * (hyi + RIM_T), RIM_H)),
            "RimXp": ((hxi + RIM_T / 2, 0, RIM_H / 2), (RIM_T, 2 * (hyi + RIM_T), RIM_H)),
            "RimYn": ((0, -hyi - RIM_T / 2, RIM_H / 2), (2 * hxi, RIM_T, RIM_H)),
            "RimYp": ((0, hyi + RIM_T / 2, RIM_H / 2), (2 * hxi, RIM_T, RIM_H))}
    for n, (c, sz) in rims.items():
        A.box(PB + "/" + n, c, sz, pa66, .0006)
        A.collider_box(PB + "/" + n + "_col", c, sz, pm_box, .0003)
    # the 23 good fuses: fixed to the box (seated firmly)
    for so in fb["sockets"]:
        if so["row"] == fb["target"]["row"] and so["col"] == fb["target"]["col"]:
            continue
        lx, ly = so["local_xy"]; P = PB + f"/Fuses/F{so['row']}_{so['col']}"
        A.xform(P, (lx, ly, 0.0))
        _fuse_head_visual(A, P, so["rating_A"], fm)
        A.collider_box(P + "/HeadCol", (0, 0, HEAD[2] / 2), HEAD, pm_fuse, .0003)
    # relays, a fuse-map label, the box's latch lugs (relays and lugs collide)
    for k, s in enumerate((-1, 1)):
        c = (0.070, s * 0.026, 0.014)
        A.box(PB + f"/Relay{k}", c, (0.026, 0.026, 0.028), relay_m, .0015)
        A.collider_box(PB + f"/Relay{k}_col", c, (0.026, 0.026, 0.028), pm_box)
        A.box(PB + f"/RelayLabel{k}", (0.070, s * 0.026, 0.0281), (0.016, 0.012, 0.0002), label, .00005)
    A.box(PB + "/FuseMap", (0.044, 0.0, 0.0001), (0.016, 0.060, 0.0002), label, .00005)
    for s in (-1, 1):
        c = ((x0 + x1) / 2, s * (y1 + 0.004), -0.012)
        A.box(PB + f"/LatchLug{'N' if s < 0 else 'P'}", c, (0.030, 0.008, 0.016), pa66, .001)
        A.collider_box(PB + f"/LatchLug{'N' if s < 0 else 'P'}_col", c, (0.030, 0.008, 0.016), pm_box)
    out["fusebox_path"] = PB
    # the blown fuse (free body in the target socket, held by the declared retention joint; post_build)
    tx, ty = fb["target"]["xy"]
    _free_fuse(A, PARTS["blown_fuse"], (tx, ty, deck), yaw, spec["blown"]["rating_A"], fm, pm_fuse, blown=True)
    # spare-fuse card with three loose spares
    hd = spec["holder"]; hx, hy = hd["center_xy"]; hyaw = hd["yaw_deg"]; L, W, H = hd["size"]
    PH = ROOT + "/SpareHolder"
    A.xform(PH, (hx, hy, BT + H), hyaw)
    grey = A.mat("HolderGrey", (.55, .57, .58), .6); pm_h = A.pmat("holder_pp", .45, .40)
    A.box(PH + "/Base", (0, 0, -(H + POCKET[2]) / 2), (L, W, H - POCKET[2]), grey, .001)
    A.collider_box(PH + "/BaseCol", (0, 0, -(H + POCKET[2]) / 2), (L, W, H - POCKET[2]), pm_h)
    _deck_with_pockets(A, PH, -L / 2, L / 2, -W / 2, W / 2, [(sx, 0.0) for sx in HOLDER["slot_x"]], 0.0, POCKET[2], grey, pm_h)
    A.box(PH + "/Tag", (0, -W / 2 - 0.0003, -H / 2), (0.05, 0.0006, 0.008), label, .0001)
    for sl in hd["slots"]:
        sx, sy = sl["xy"]
        _free_fuse(A, PARTS[sl["part"]], (sx, sy, BT + H), hyaw, sl["rating_A"], fm, pm_fuse)
    out["holder_path"] = PH
    # open scrap bin
    b = spec["bin"]; cx, cy = b["center_xy"]; ix, iy = b["inner"]; wt, wh, ft = BIN["wall_t"], BIN["wall_h"], BIN["floor_t"]
    PS = ROOT + "/ScrapBin"; red = A.mat("BinRed", (.60, .12, .06), .55, .05); pm_b = A.pmat("bin_pp", .5, .45)
    parts_ = {"Floor": ((cx, cy, BT + ft / 2), (ix + 2 * wt, iy + 2 * wt, ft)),
              "WallXn": ((cx - ix / 2 - wt / 2, cy, BT + ft + wh / 2), (wt, iy + 2 * wt, wh)), "WallXp": ((cx + ix / 2 + wt / 2, cy, BT + ft + wh / 2), (wt, iy + 2 * wt, wh)),
              "WallYn": ((cx, cy - iy / 2 - wt / 2, BT + ft + wh / 2), (ix, wt, wh)), "WallYp": ((cx, cy + iy / 2 + wt / 2, BT + ft + wh / 2), (ix, wt, wh))}
    for n_, (c_, sz_) in parts_.items():
        A.box(PS + "/" + n_, c_, sz_, red, .001)
        A.collider_box(PS + "/" + n_ + "_col", c_, sz_, pm_b)
    A.box(PS + "/Tag", (cx, cy - iy / 2 - wt - 0.0004, BT + ft + wh * 0.6), (0.05, 0.0008, 0.012), label, .0002)
    out["bin_path"] = PS
    return out


def post_build(H, spec):
    """Declared mechanism: the blown fuse's grip in its socket = a breakable D6 joint between the world (the box is static)
    and the fuse at its seated pose: it resists only pull-out (transZ upper limit 0, lower -0.02); push-in, tilt and
    sideways motion are free (the pocket's contacts hold the fuse); PhysX breaks it when its constraint force exceeds the
    hidden pull-out force."""
    stage = H["stage"]; fb = spec["fusebox"]; tx, ty = fb["target"]["xy"]; yaw = math.radians(fb["yaw_deg"])
    UsdGeom.Scope.Define(stage, ROOT + "/Retention")
    j = UsdPhysics.Joint.Define(stage, ROOT + "/Retention/blown_fuse_grip")
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["blown_fuse"])])
    prim = j.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(-0.02); la.CreateHighAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    q = Gf.Quatf(float(math.cos(yaw / 2)), 0.0, 0.0, float(math.sin(yaw / 2)))
    j.CreateLocalPos0Attr(Gf.Vec3f(float(tx), float(ty), float(fb["deck_z"]))); j.CreateLocalRot0Attr(q)
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateBreakForceAttr(float(spec["blown"]["pull_out_force_N"])); j.CreateBreakTorqueAttr(1.0e4)
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    return {"retention": str(prim.GetPath())}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.55, -0.10, 1.45), (0.30, 0.20), 260., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/FuseBox" in p: return "fuse_box"
    if "/SpareHolder" in p: return "spare_holder"
    if "/ScrapBin" in p: return "scrap_bin"
    if "/Bench/" in p: return "bench_mat"
    return None


def _lift_mm(env):
    return 1000.0 * (float(env.part_state("blown_fuse")["pos"][2]) - env.spec["fusebox"]["deck_z"])


def extra_state(env):
    """30 Hz: how far the blown fuse's head has risen above the deck (blown_lift_mm); the first rise > 1 mm means the
    declared grip let go (event fuse_pulled)."""
    st = getattr(env, "_fuse", None)
    if st is None:
        st = env._fuse = {"pulled": False, "max_lift": 0.0}
    lift = _lift_mm(env)
    st["max_lift"] = max(st["max_lift"], lift)
    if not st["pulled"] and lift > 1.0:
        st["pulled"] = True
        env.event("fuse_pulled", lift_mm=round(lift, 2), label="declared: the blown fuse's grip in its socket let go")
    return {"blown_lift_mm": round(lift, 2), "blown_pulled": bool(st["pulled"])}


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _in_socket(env, k):
    sp = env.spec; tx, ty = sp["fusebox"]["target"]["xy"]; p = env.part_state(k)["pos"]
    return math.hypot(p[0] - tx, p[1] - ty) < 0.0015 and abs(p[2] - sp["fusebox"]["deck_z"]) < 0.001


def hud(env):
    try:
        sp = env.spec; seated = [k for k in ("spare_1", "spare_2", "spare_3") if _in_socket(env, k)]
        s = "the socket is empty" if not seated else ""
        if _in_socket(env, "blown_fuse"):
            s = "the blown fuse is in the socket"
        elif seated:
            r = next(sl["rating_A"] for sl in sp["holder"]["slots"] if sl["part"] == seated[0])
            s = f"a {r:g} A spare is in the socket"
        return f"Measured: blown fuse head {_lift_mm(env):+.1f} mm above the deck · {s}"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; fb = sp["fusebox"]; hd = sp["holder"]; b = sp["bin"]
    objs = {}
    for k in PARTS:
        st = env.part_state(k)
        objs[k] = {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist()}
    objs["blown_fuse"].update(rating_A=sp["blown"]["rating_A"], color=sp["blown"]["color"])
    for sl in hd["slots"]:
        objs[sl["part"]].update(rating_A=sl["rating_A"], color=COLOR_NAMES[sl["rating_A"]], start_slot=sl["slot"])
    note = ("ATO blade fuse; pos = centre of the head's bottom face (on the deck when seated); local x = head thickness "
            "5.1 mm, local y = head width 19.1 mm (the blade-to-blade axis), local z up; the head is 12 mm tall; the blades "
            "(a 15.0 x 4.0 x 6.5 mm block) go into the socket below it")
    for k in objs:
        objs[k]["note"] = note
    fx = {"fuse_box": {"center_xy": fb["center_xy"], "yaw_deg": fb["yaw_deg"], "deck_z": fb["deck_z"],
                       "rows": fb["rows"], "cols": fb["cols"], "col_pitch_m": fb["col_pitch"], "row_pitch_m": fb["row_pitch"],
                       "frame": "box frame = the field centre on the deck, turned yaw_deg about z: rows run along its x (fuses side by "
                                "side, broad faces facing, 1.5 mm gaps), the rows are stacked along its y (4.0 mm gaps between head ends); "
                                "a rim 8 mm high stands 4 mm outside the outer heads",
                       "sockets": [{"row": s["row"], "col": s["col"], "xy": s["xy"], "rating_A": s["rating_A"]} for s in fb["sockets"]],
                       "note": "the 23 good fuses are seated firmly (they do not move)"},
          "blown_socket": {"row": fb["target"]["row"], "col": fb["target"]["col"], "xy": fb["target"]["xy"],
                           "pocket_m": list(POCKET), "mouth_chamfer_m": CHAMFER},
          "spare_card": {"center_xy": hd["center_xy"], "yaw_deg": hd["yaw_deg"], "top_z": hd["top_z"],
                         "slots": [{"slot": sl["slot"], "xy": sl["xy"]} for sl in hd["slots"]],
                         "note": "three pockets like the box's sockets, along the card's x; the spares rest in them loosely"},
          "scrap_bin": {"center_xy": b["center_xy"], "inner_size_m": b["inner"], "floor_top_z": b["floor_z"], "rim_z": b["rim_z"]},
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
    d = BT + DECK_H
    return {
        "overview": MAIN_CAM,
        "fusebox": ((0.62, -0.10, d + 0.30), (0.50, 0.03, d), 24.0),         # from above, onto the fuse field
        "rows": ((0.80, 0.03, d + 0.12), (0.49, 0.03, d + 0.004), 30.0),      # low, along the gaps between the rows
        "bench": ((0.72, -0.02, BT + 0.42), (0.33, 0.015, BT + 0.01), 15.5),  # the spare card and the scrap bin, whole for every seed
    }
