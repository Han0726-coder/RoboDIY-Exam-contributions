"""Cash-box inspection with a warded plug, spring hinge, removable insert and paper sleeve."""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "unlock-and-open-cash-box"
TITLE = "Inspect and relock the cash box"
GOAL = "File the sleeve from under the cash tray, return the loaded tray, relock the box and return the key."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 25000
FOOTER = "Declared plug, hinge, latch and sleeve film. Prints and tool changes use the station service."
INTRO_LINE = "One arm, stock fingers and up to five prints."
BT = 0.78                                     # desk top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.40, -1.20, 1.62), (0.47, 0.02, 0.86), 22.0)
PIP_OFF = (-0.16, -0.24, 0.14)
PIP_FOCAL = 34.0
ART = ROOT + "/Mech/BoxArt"
PARTS = {"box": ART + "/Box", "lid": ROOT + "/Lid"}
PARTS.update(strip=ROOT+"/FrontStrip", button=ROOT+"/ThumbSlide")
PARTS["key"] = ROOT + "/LooseKey"
PARTS.update({n: ROOT + "/" + n.capitalize() for n in ("tray","coin0","coin1","sleeve")})
SEALABLE = {"strip":False, "button":False, "tray":False, "coin0":False, "coin1":False, "sleeve":True, "key": False, "box": False, "lid": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
KEY = ART + "/Key"
KEY_J = ART + "/KeyTurn"
HINGE_J = ROOT + "/Mech/LidHinge"
LATCH_J = ROOT + "/Mech/LidLatch"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
FRICTION_ANCHORS = True

DESK_X0, DESK_X1 = -0.40, 0.85               # desk top: x and y
DESK_Y0, DESK_Y1 = -0.45, 0.75
DESK_T = 0.030
BOX = (0.260, 0.320, 0.075)                  # the box body (without the lid): depth (x), width (y), height (z)
WALL_T, FLOOR_T = 0.006, 0.006
LEDGE_D, LEDGE_T = 0.036, 0.015              # the lock ledge along the box's front top edge: depth (x), thickness
LID = (0.222, 0.322, 0.015)                  # the lid (behind the ledge, 2 mm from it): depth, width, thickness
LID_X = 0.130 - 0.222 / 2                     # the lid's centre along the box's x (its back edge on the hinge line)
LOCK_LOCAL = (-0.130 + LEDGE_D / 2, 0.0)     # the lock's centre in the box frame (in the ledge)
RECESS_R, RECESS_D = 0.0115, 0.010           # the key's recess in the ledge: radius, depth
BOW = (0.0025, 0.020, 0.006)                 # the key's bow above the recess floor: thickness (x), width (y), height
UNLOCK_DEG, KEY_LIMIT_DEG = 85.0, 92.0
HINGE_MAX_DEG, SPRING_TARGET_DEG, SPRING_K, SPRING_D = 110.0, 105.0, 0.04, 0.12
SPRING_MAX_NM = 1.2
BOX_MASS, LID_MASS, KEY_MASS, I_KEY = 3.0, 0.5, 0.02, 2e-5


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.46 + j(0.015), 0.02 + j(0.030)
    yaw = j(10.0)
    key0 = j(15.0)                            # the key's bow at rest: its long axis turned this far from the lid's y
    hand = 1 if rng.random() < 0.5 else -1    # hidden: +1 = the key unlocks counter-clockwise seen from above
    torque = float(rng.uniform(0.15, 0.35))   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + BOX[2] + LID[2]
    lx, ly = _rot(yaw, *LOCK_LOCAL)
    hx, hy = _rot(yaw, BOX[0] / 2, 0.0)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": top + 0.06,
        "desk": {"top_z": BT, "x": [DESK_X0, DESK_X1], "y": [DESK_Y0, DESK_Y1], "thickness": DESK_T},
        "box": {"center_xy": r5([bx, by]), "yaw_deg": round(yaw, 3), "size": list(BOX), "mass": BOX_MASS, "mu": 0.8,
                "top_z": round(BT + BOX[2], 5)},
        "lid": {"size": list(LID), "mass": LID_MASS, "top_z": round(top, 5), "hinge_xy": r5([bx + hx, by + hy]),
                "hinge_z": round(BT + BOX[2], 5), "hinge_max_deg": HINGE_MAX_DEG, "spring": {"target_deg": SPRING_TARGET_DEG, "k_Nm_per_deg": SPRING_K}},
        "ledge": {"depth": LEDGE_D, "thickness": LEDGE_T},
        "lock": {"center_xy": r5([bx + lx, by + ly]), "recess_r": RECESS_R, "recess_depth": RECESS_D, "floor_z": round(top - RECESS_D, 5),
                 "bow": list(BOW), "bow_rest_deg": round(key0, 3), "unlock_deg": UNLOCK_DEG,
                 "unlock_sign": hand, "friction_torque_Nm": round(torque, 4)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lock.unlock_sign (which way the key turns to unlock)", "lock.friction_torque_Nm (how hard it turns)"],
    }
    spec["edge_force_N"] = round(float(rng.uniform(20., 35.)), 3)
    spec["dish"] = {"center_xy": r5([.29+j(.012), -.225+j(.014)]), "yaw_deg": round(j(30),3)}
    spec.update(coin_mass_kg=round(float(rng.uniform(.4,.9)),4), coin_side=int(rng.choice([-1,1])),
                film_N=round(float(rng.uniform(4.,8.)),3), mat_xy=[.39,.395], folder_xy=[.49,-.265])
    spec["strike_offset_m"] = round(j(.025),6)
    spec["hidden"] += ["strike_offset_m"]
    spec["hidden"] += ["edge_force_N","coin_mass_kg","film_N"]
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only home office around the desk: a wooden floor, the room's other walls, a window, a bookcase, an office
    chair and a ceiling light. No task collision (the wall behind the desk is the task's own, in add_task)."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.2, 0.0, -0.006), (7.0, 7.0, 0.012), A.mat("OakFloor", (.55, .40, .26), .55), .001, 2.0)
    for k in range(12):                                            # floor boards (visual seams)
        A.box(P + f"/Seam{k:02d}", (0.2, -3.2 + 0.58 * k, 0.0002), (7.0, 0.004, 0.0004), A.mat("FloorSeam", (.36, .25, .16), .6), .0001)
    wall = A.mat("RoomWallPaint", (.86, .85, .80), .85)
    A.box(P + "/SideWallL", (0.2, 2.2, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    A.box(P + "/SideWallR", (0.2, -2.6, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    A.box(P + "/BackWall", (-2.2, 0.0, 1.4), (0.12, 7.0, 2.8), wall, .002, 3.0)
    A.box(P + "/Ceiling", (0.2, 0.0, 2.82), (7.0, 7.0, 0.04), A.mat("Ceiling", (.94, .94, .92), .9), .002)
    A.box(P + "/Window", (0.20, 2.135, 1.55), (1.10, 0.01, 0.90), A.mat("WindowDay", (.75, .85, .95), .2, 0, emissive=(1.7, 1.9, 2.2)), .002)
    A.box(P + "/WindowFrame", (0.20, 2.13, 1.55), (1.18, 0.012, 0.98), A.mat("WindowFrame", (.95, .95, .93), .5), .002)
    shelf = A.mat("BookcaseWhite", (.90, .89, .86), .6)
    A.box(P + "/Bookcase", (-1.40, 1.90, 0.95), (0.80, 0.34, 1.90), shelf, .004)
    cols = [(.55, .12, .10), (.12, .28, .50), (.20, .45, .25), (.80, .62, .20), (.30, .30, .32), (.60, .40, .55)]
    for r in range(4):
        for k in range(9):
            h = 0.20 + 0.03 * ((k * 7 + r * 3) % 4)
            A.box(P + f"/Book{r}_{k}", (-1.72 + 0.075 * k, 1.78, 0.30 + 0.45 * r + h / 2), (0.05, 0.20, h), A.mat(f"Book{(r + k) % 6}", cols[(r + k) % 6], .6), .002)
    dark = A.mat("ChairFabric", (.12, .13, .15), .8); metal = A.mat("ChairMetal", (.55, .57, .60), .3, .9)
    A.box(P + "/ChairSeat", (-0.62, 0.42, 0.48), (0.48, 0.48, 0.07), dark, .02)
    A.box(P + "/ChairBack", (-0.86, 0.42, 0.82), (0.06, 0.46, 0.56), dark, .02)
    A.prism(P + "/ChairColumn", (-0.62, 0.42, 0.25), 0.025, 0.40, metal, 16)
    A.box(P + "/Rug", (-0.30, 0.10, 0.003), (1.80, 1.30, 0.006), A.mat("RugGrey", (.42, .44, .46), .95), .001)
    A.prism(P + "/CeilingLamp", (0.10, 0.0, 2.76), 0.22, 0.05, A.mat("CeilingLampGlow", (.95, .95, .95), .3, 0, emissive=(9.0, 8.8, 8.2)), 32)
    return info


def add_desk(A, spec):
    """A wooden desk (top 30 mm thick, four legs), the robot's riser plate, the wall behind it (visual), and the desk's
    things: a monitor, a keyboard, a mug and a desk lamp (visual)."""
    P = ROOT + "/Desk"
    oak = A.mat("DeskOak", (.62, .45, .28), .45)
    leg = A.mat("DeskLeg", (.16, .16, .17), .4, .6)
    pm = A.pmat("desk_wood", .5, .45)
    x0, x1, y0, y1 = DESK_X0, DESK_X1, DESK_Y0, DESK_Y1
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    A.box(P + "/Top", (cx, cy, BT - DESK_T / 2), (x1 - x0, y1 - y0, DESK_T), oak, .002, .6)
    A.collider_box(P + "/TopCol", (cx, cy, BT - DESK_T / 2), (x1 - x0, y1 - y0, DESK_T), pm)
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            nm = f"/Leg{'B' if x > 0 else 'F'}{'L' if y > 0 else 'R'}"
            A.box(P + nm, (x, y, (BT - DESK_T) / 2), (0.05, 0.05, BT - DESK_T), leg, .004)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    A.box(ROOT + "/WallBehind", (x1 + 0.12, 0.0, 1.4), (0.12, 4.8, 2.8), A.mat("WallPaint", (.88, .87, .82), .85), .002, 3.0)
    M = ROOT + "/DeskThings"; blk = A.mat("MonitorBlack", (.03, .03, .035), .45)
    A.box(M + "/MonitorFoot", (0.48, 0.66, BT + 0.006), (0.18, 0.22, 0.012), blk, .004)
    A.box(M + "/MonitorNeck", (0.50, 0.66, BT + 0.14), (0.03, 0.05, 0.26), blk, .004)
    A.box(M + "/Monitor", (0.48, 0.66, BT + 0.33), (0.03, 0.40, 0.30), blk, .006)
    A.box(M + "/Screen", (0.464, 0.66, BT + 0.33), (0.001, 0.37, 0.27), A.mat("ScreenBlue", (.05, .08, .14), .3, 0, emissive=(.10, .18, .35)), .0005)
    A.box(M + "/Keyboard", (0.08, 0.40, BT + 0.011), (0.14, 0.40, 0.022), A.mat("KeyboardGrey", (.20, .21, .23), .6), .004)
    A.prism(M + "/Mug", (0.20, 0.30, BT + 0.05), 0.04, 0.10, A.mat("MugTeal", (.10, .45, .50), .35), 24)
    A.prism(M + "/LampBase", (0.70, 0.55, BT + 0.012), 0.07, 0.024, blk, 24)
    A.box(M + "/LampArm", (0.70, 0.55, BT + 0.22), (0.016, 0.016, 0.40), A.mat("LampArm", (.70, .72, .74), .3, .9), .004)
    A.box(M + "/LampHead", (0.62, 0.55, BT + 0.42), (0.18, 0.08, 0.05), blk, .01)
    return {"desk_top_z": BT, "desk_x": [x0, x1], "desk_y": [y0, y1]}
def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("OakFloor", (.55, .40, .26), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["desk"] = add_desk(A, spec)
    info["station"] = S.add_station(A, spec)
    info["task"] = add_task(A, spec)
    return info


def _hull_poly(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _flat_ring(A, path, center, r_in, r_out, z0, z1, mat, n=32):
    """An open ring (visual only): what lies inside it stays in sight."""
    pts = [[x, y, z] for r, z in ((r_out, z0), (r_out, z1), (r_in, z1), (r_in, z0)) for x, y in _circle(*center, r, n)]
    faces = [[a * n + k, a * n + (k + 1) % n, b * n + (k + 1) % n, b * n + k] for a, b in ((0, 1), (1, 2), (2, 3)) for k in range(n)]
    return A.mesh(path, pts, faces, mat)


def _circle(cx, cy, r, n):
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


# --------------------------------------------------------------------------------------------------- the task parts
def add_insert(A, spec):
    box = spec["box"]
    bx, by = box["center_xy"]
    yaw = box["yaw_deg"]
    def point(x,y,z):
        dx,dy = _rot(yaw,x,y)
        return bx+dx, by+dy, BT+z
    plastic = A.mat("TrayGraphite", (.11,.13,.15), .55)
    rail = A.mat("HandleSteel", (.58,.61,.64), .28,.6)
    paper = A.mat("Manila", (.84,.66,.40), .88)
    foil = A.mat("ClearWindow", (.32,.66,.72), .12,.35)
    gold = A.mat("CoinBrass", (.70,.49,.18), .30,.75)
    rubber = A.pmat("tray_grip", .8,.7)
    def block(path, pos, sz, mat, pm=rubber):
        A.box(path,pos,sz,mat,.0004)
        A.collider_box(path+"Col",pos,sz,pm,.00025)
    for side in (-1,1):
        block(PARTS["box"]+"/Shelf"+str(side+1), (.018,side*.127,.023),
              (.198,.045,.006), plastic)
    P = PARTS["tray"]
    S.rigid(A, P, point(.018,0,.026), yaw,.65)
    block(P+"/Bottom", (0,0,.002), (.193,.252,.004), plastic)
    for side in (-1,1):
        block(P+"/WallY"+str(side+1), (0,side*.125,.010), (.193,.002,.016), plastic)
        block(P+"/WallX"+str(side+1), (side*.0955,0,.010), (.002,.248,.016), plastic)
        block(P+"/Guard"+str(side+1), (side*.016,0,.020), (.004,.199,.032), plastic)
        block(P+"/Post"+str(side+1), (0,side*.098,.017), (.026,.006,.026), plastic)
    block(P+"/LiftBar", (0,0,.028), (.006,.194,.005), rail)
    for i, side in enumerate((-1,1)):
        P = PARTS["coin"+str(i)]
        S.rigid(A,P,point(.018+side*.050,.088*spec["coin_side"],.030),yaw,spec["coin_mass_kg"]/2)
        block(P+"/Stack", (0,0,.008), (.041,.041,.016), gold)
        for layer in range(4):
            A.box(P+"/Band"+str(layer),(0,0,.002+layer*.0035),(.0412,.0412,.0005),rail,.0002)
    P = PARTS["sleeve"]
    S.rigid(A,P,point(.018,0,FLOOR_T),yaw,.04)
    # Every porous collider includes Label in its name for the platform's eight rim rays.
    parts = [("Window",0.,0.,.036,.036,foil),
             ("LabelLeft",-.0425,0.,.049,.094,paper),("LabelRight",.0425,0.,.049,.094,paper),
             ("LabelTop",0.,.0325,.036,.029,paper),("LabelBottom",0.,-.0325,.036,.029,paper)]
    for name,x,y,dx,dy,mat in parts:
        block(P+"/"+name,(x,y,.0012),(dx,dy,.0024),mat)
    film = UsdPhysics.Joint.Define(A.stage, ROOT+"/Mech/SleeveFilm")
    film.CreateBody1Rel().SetTargets([Sdf.Path(P)])
    film.CreateLocalPos0Attr(Gf.Vec3f(*point(.018,0,FLOOR_T)))
    limit = UsdPhysics.LimitAPI.Apply(film.GetPrim(),"transZ")
    limit.CreateLowAttr(-.001); limit.CreateHighAttr(.0003)
    film.CreateBreakForceAttr(spec["film_N"])
    film.CreateBreakTorqueAttr(1.e4)
    mat = A.mat("ParkingMat", (.27,.45,.33), .94)
    folder = A.mat("FolderBlue", (.075,.27,.67), .70)
    mx,my = spec["mat_xy"]
    block(ROOT+"/ParkingMat", (mx,my,BT+.002),(.258,.298,.004),mat)
    fx,fy = spec["folder_xy"]
    block(ROOT+"/Folder/Base",(fx,fy,BT+.002),(.174,.140,.004),folder)
    for side in (-1,1):
        block(ROOT+"/Folder/Side"+str(side+1),(fx+side*.086,fy,BT+.0055),(.002,.140,.007),folder)
        block(ROOT+"/Folder/End"+str(side+1),(fx,fy+side*.069,BT+.0055),(.170,.002,.007),folder)

def add_front_strip(A, spec, lid_center):
    # A sprung fold rocks about the buried strike. Its origin and visible
    # geometry stay at the centre; only the concealed joint anchor varies.
    st = A.stage
    yaw = spec["box"]["yaw_deg"]
    strip = PARTS["strip"]
    button = PARTS["button"]
    dx,dy = _rot(yaw, -LID[0]/2+.008, 0.)
    origin = np.array(lid_center) + [dx,dy,.012]
    slider_origin = origin + [0.,0.,.004]
    metal = A.mat("FrontTrim",(.55,.59,.61),.36,.8)
    enamel = A.mat("ThumbPad",(.33,.37,.39),.48,.5)
    low_mu = A.pmat("front_strip",.04,.03,"min")
    folded = S.rigid(A, strip, tuple(origin), yaw,.045)
    # Balance the bare cover and centred pad at rest. The unloaded gaps are neutral.
    pivot = spec["strike_offset_m"]
    UsdPhysics.MassAPI(folded).CreateCenterOfMassAttr(Gf.Vec3f(0.,pivot*(.065/.045),0.))
    A.box(strip+"/Lip",(0,0,0),(.016,.104,.004),metal,.0006)
    A.collider_box(strip+"/LipCol",(0,0,0),(.016,.104,.004),low_mu,.0002)
    S.rigid(A, button, tuple(slider_origin), yaw,.020)
    A.box(button+"/Pad",(0,0,.0015),(.015,.010,.007),enamel,.0005)
    A.collider_box(button+"/PadCol",(0,0,.0015),(.015,.010,.007),low_mu,.0002)
    for name in (strip,button):
        UsdPhysics.FilteredPairsAPI.Apply(st.GetPrimAtPath(name)).CreateFilteredPairsRel().SetTargets(
            [Sdf.Path(PARTS["lid"]), Sdf.Path(PARTS["box"])])
    r = UsdPhysics.RevoluteJoint.Define(st,ROOT+"/Mech/FrontFold")
    r.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["lid"])])
    r.CreateBody1Rel().SetTargets([Sdf.Path(strip)])
    r.CreateLocalPos0Attr(Gf.Vec3f(-LID[0]/2+.008,pivot,.012))
    r.CreateLocalPos1Attr(Gf.Vec3f(0.,pivot,0.))
    r.CreateAxisAttr("X")
    r.CreateLowerLimitAttr(-5.)
    r.CreateUpperLimitAttr(5.)
    r.CreateCollisionEnabledAttr(False)
    d = UsdPhysics.DriveAPI.Apply(r.GetPrim(),"angular")
    d.CreateStiffnessAttr(.020)
    d.CreateDampingAttr(.003)
    d.CreateTargetPositionAttr(0.)
    slide = UsdPhysics.PrismaticJoint.Define(st,ROOT+"/Mech/ThumbSlide")
    slide.CreateBody0Rel().SetTargets([Sdf.Path(strip)])
    slide.CreateBody1Rel().SetTargets([Sdf.Path(button)])
    slide.CreateLocalPos0Attr(Gf.Vec3f(0.,0.,.004))
    slide.CreateAxisAttr("Y")
    slide.CreateLowerLimitAttr(-.034)
    slide.CreateUpperLimitAttr(.034)
    slide.CreateCollisionEnabledAttr(False)
    brake = UsdPhysics.DriveAPI.Apply(slide.GetPrim(),"linear")
    brake.CreateStiffnessAttr(0.)
    brake.CreateDampingAttr(2.e6)
    brake.CreateMaxForceAttr(14.)
    brake.CreateTargetVelocityAttr(0.)


def add_task(A, spec):
    st = A.stage
    b = spec["box"]; bx, by = b["center_xy"]; yaw = b["yaw_deg"]; lk = spec["lock"]
    steel = A.mat("CashBoxGrey", (.20, .22, .24), .35, .7)
    steel_lid = A.mat("CashBoxLid", (.24, .26, .29), .3, .7)
    dark = A.mat("RecessDark", (.05, .05, .06), .6)
    brass = A.mat("KeyBrass", (.78, .62, .28), .3, .9)
    chrome = A.mat("RosetteChrome", (.78, .79, .80), .2, 1.)
    pm_box = A.pmat("cashbox_rubberfeet", b["mu"], b["mu"] - .05)
    pm_steel = A.pmat("cashbox_steel", .4, .35)
    L, W, H = BOX
    # The loose box is the root link of the articulation. The plug is its child.
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    P = PARTS["box"]
    S._rigid(A, P, (bx, by, BT), yaw, BOX_MASS)
    pieces = {"Floor": ((0, 0, FLOOR_T / 2), (L, W, FLOOR_T), pm_box),
              "WallFront": ((-L / 2 + WALL_T / 2, 0, H / 2), (WALL_T, W, H), pm_steel), "WallBack": ((L / 2 - WALL_T / 2, 0, H / 2), (WALL_T, W, H), pm_steel),
              "WallLeft": ((0, W / 2 - WALL_T / 2, H / 2), (L - 2 * WALL_T, WALL_T, H), pm_steel), "WallRight": ((0, -W / 2 + WALL_T / 2, H / 2), (L - 2 * WALL_T, WALL_T, H), pm_steel)}
    for n, (c, sz, pm) in pieces.items():
        A.box(P + "/" + n, c, sz, steel, .0015)
        A.collider_box(P + "/" + n + "Col", c, sz, pm)
    add_insert(A, spec)
    A.box(P + "/HingeBar", (L / 2 + 0.003, 0, H - 0.004), (0.006, W - 0.04, 0.008), steel, .002)
    # the lock ledge along the front top edge (z H .. H + LEDGE_T), with the key's recess
    lx, ly = LOCK_LOCAL; q = 0.0125; z0, z1 = H, H + LEDGE_T; x0, x1 = -L / 2, -L / 2 + LEDGE_D
    ledge = {"S": ((x0, -W / 2), (x1, ly - q)), "N": ((x0, ly + q), (x1, W / 2)),
             "W": ((x0, ly - q), (lx - q, ly + q)), "E": ((lx + q, ly - q), (x1, ly + q))}
    for n, (lo, hi) in ledge.items():
        if hi[0] - lo[0] <= 1e-6 or hi[1] - lo[1] <= 1e-6:
            continue
        c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (z0 + z1) / 2); sz = (hi[0] - lo[0], hi[1] - lo[1], LEDGE_T)
        A.box(P + f"/Ledge{n}", c, sz, steel, .0005)
        A.collider_box(P + f"/Ledge{n}Col", c, sz, pm_steel, .0004)
    fz = z1 - RECESS_D
    S.ring_colliders(A, P + "/Col/Recess", (lx, ly), RECESS_R, q * 1.415, fz, z1, pm_steel, n=16, visual_mat=steel)
    _flat_ring(A, P + "/Rosette", (lx, ly), RECESS_R + 0.0003, RECESS_R + 0.0025, z1, z1 + 0.0006, chrome)   # open: the key is seen through it
    # The plug and its ward rotate in the original friction joint. The removable key
    # transmits torque through the sides of the blade alone.
    key0 = lk["bow_rest_deg"]
    kx, ky = _rot(yaw, lx, ly)
    kp = S._rigid(A, KEY, (bx + kx, by + ky, BT + fz), yaw + key0, KEY_MASS)
    UsdPhysics.MassAPI(kp).CreateDiagonalInertiaAttr(Gf.Vec3f(I_KEY, I_KEY, I_KEY))
    def block(path, center, size, material, pm):
        A.box(path, center, size, material, .00025)
        A.collider_box(path + "Col", center, size, pm, .00015)
    for side in (-1, 1):
        block(KEY + "/Cheek" + str(side+1), (side*.0065,0,-.0045), (.0078,.019,.009), steel, pm_steel)
        block(KEY + "/End" + str(side+1), (0,side*.0081,-.0045), (.0052,.0042,.009), steel, pm_steel)
    block(KEY + "/Ward", (.0017,.0045,-.0045), (.003,.0034,.009), chrome, pm_steel)
    block(KEY + "/Stop", (0,0,-.010), (.019,.019,.002), steel, pm_steel)
    dish = spec["dish"]
    dx, dy = dish["center_xy"]
    dp = ROOT + "/Dish"
    Sx = UsdGeom.Xform.Define(st, dp)
    Sx.AddTranslateOp().Set(Gf.Vec3d(dx, dy, BT))
    Sx.AddRotateZOp().Set(dish["yaw_deg"])
    ceramic = A.mat("DishGlaze", (.77,.63,.40), .24)
    block(dp + "/Base", (0,0,.002), (.075,.065,.004), ceramic, pm_steel)
    for side in (-1, 1):
        block(dp + "/LipX" + str(side+1), (side*.036,0,.008), (.003,.065,.012), ceramic, pm_steel)
        block(dp + "/LipY" + str(side+1), (0,side*.031,.008), (.070,.003,.012), ceramic, pm_steel)
        block(dp + "/Rest" + str(side+1), (side*.0065,0,.0085), (.0068,.025,.009), ceramic, pm_steel)
    pk = PARTS["key"]
    key_body = S.rigid(A, pk, (dx,dy,BT+.013), dish["yaw_deg"], .025)
    # A wafer-thin free blade needs the same inertia floor as the original plug
    # to resolve the contact couple from a stiff position-controlled wrist.
    UsdPhysics.MassAPI(key_body).CreateDiagonalInertiaAttr(Gf.Vec3f(I_KEY,I_KEY,I_KEY))
    PhysxSchema.PhysxRigidBodyAPI(key_body).GetSolverPositionIterationCountAttr().Set(64)
    block(pk + "/Bow", (0,0,.003), BOW, brass, A.pmat("grip_brass", .70,.60))
    A.box(pk+"/FractureLine",(0.,0.,.0007),(.00258,.02008,.00038),dark,.00004)
    UsdGeom.Imageable(st.GetPrimAtPath(pk+"/FractureLine")).MakeInvisible()
    block(pk + "/BladeHeel", (0,-.00175,-.0044), (.0044,.0075,.0088), brass, pm_steel)
    block(pk + "/GroovedFlank", (-.00135,.00375,-.0044), (.0017,.0035,.0088), brass, pm_steel)
    jt = UsdPhysics.RevoluteJoint.Define(st, KEY_J)
    jt.CreateBody0Rel().SetTargets([Sdf.Path(P)]); jt.CreateBody1Rel().SetTargets([Sdf.Path(KEY)])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    a = math.radians(key0) / 2
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(float(lx), float(ly), float(fz))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(float(math.cos(a)), 0.0, 0.0, float(math.sin(a))))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(20.0); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(lk["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    if lk["unlock_sign"] > 0:
        jt.CreateLowerLimitAttr(-0.5); jt.CreateUpperLimitAttr(KEY_LIMIT_DEG)
    else:
        jt.CreateLowerLimitAttr(-KEY_LIMIT_DEG); jt.CreateUpperLimitAttr(0.5)
    # ---- the lid: a free body behind the ledge, on the hinge (spring) and held shut by the latch
    PL = PARTS["lid"]
    ox, oy = _rot(yaw, LID_X, 0.0)
    S.rigid(A, PL, (bx + ox, by + oy, BT + H), yaw, LID_MASS)
    # Leave a relief under the flexible front trim so both end gaps can be seen.
    rim = .016
    steel_pm = A.pmat("lid_steel", .4, .35)
    for name,c,sz in (("Plate",(rim/2,0,LID[2]/2),(LID[0]-rim,LID[1],LID[2])),
                      ("Front",(-LID[0]/2+rim/2,0,.003),(rim,LID[1],.006))):
        A.box(PL+"/"+name,c,sz,steel_lid,.001)
        A.collider_box(PL+"/"+name+"Col",c,sz,steel_pm,.0004)
    add_front_strip(A,spec,(bx+ox,by+oy,BT+H))
    A.box(PL + "/Label", (-LID[0] / 2 + 0.03, 0, LID[2] + 0.0002), (0.03, 0.09, 0.0004), A.mat("LidLabel", (.85, .83, .76), .6), .0002)
    UsdPhysics.FilteredPairsAPI.Apply(st.GetPrimAtPath(PL)).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])
    hj = UsdPhysics.RevoluteJoint.Define(st, HINGE_J)
    hj.CreateBody0Rel().SetTargets([Sdf.Path(P)]); hj.CreateBody1Rel().SetTargets([Sdf.Path(PL)])
    hj.CreateAxisAttr("Y"); hj.CreateCollisionEnabledAttr(False); hj.CreateExcludeFromArticulationAttr(True)
    hj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(L / 2), 0.0, float(H))); hj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    hj.CreateLocalPos1Attr().Set(Gf.Vec3f(float(L / 2 - LID_X), 0.0, 0.0)); hj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    hj.CreateLowerLimitAttr(0.0); hj.CreateUpperLimitAttr(HINGE_MAX_DEG)
    hd = UsdPhysics.DriveAPI.Apply(hj.GetPrim(), "angular")                  # the lid's spring (held shut by the latch)
    hd.CreateTypeAttr("force"); hd.CreateStiffnessAttr(SPRING_K); hd.CreateDampingAttr(SPRING_D); hd.CreateTargetPositionAttr(SPRING_TARGET_DEG)
    hd.CreateMaxForceAttr(SPRING_MAX_NM)
    lj = UsdPhysics.Joint.Define(st, LATCH_J)
    lj.CreateBody0Rel().SetTargets([Sdf.Path(P)]); lj.CreateBody1Rel().SetTargets([Sdf.Path(PL)])
    lj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(LID_X-LID[0]/2), 0.0, float(H))); lj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    lj.CreateLocalPos1Attr().Set(Gf.Vec3f(float(-LID[0]/2), 0., 0.)); lj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    stop = UsdPhysics.LimitAPI.Apply(lj.GetPrim(),"transZ")
    stop.CreateLowAttr(-.05)
    stop.CreateHighAttr(0.)
    lj.CreateCollisionEnabledAttr(False); lj.CreateExcludeFromArticulationAttr(True); lj.CreateJointEnabledAttr(True)
    return {"box": P, "lid": PL, "key": KEY, "key_joint": KEY_J, "hinge": HINGE_J, "latch": LATCH_J}
def add_lights(A, spec):
    return S.add_rect_lights(A, [("Ceiling", (0.2, 0.0, 2.6), (1.2, 1.2), 1300., 4300.),
                                 ("WindowFill", (0.4, 1.9, 1.6), (1.0, 0.8), 600., 6200.),
                                 ("KeyFront", (1.2, -1.3, 1.9), (1.0, 0.8), 500., 5200.),
                                 ("DeskLamp", (0.55, 0.10, BT + 0.60), (0.30, 0.30), 240., 5000.)],
                             (0.4, 0.0, 0.8), dome=(HDRI, 320., 100.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/BoxArt/Key" in p: return "plug"
    if "/ParkingMat" in p: return "mat"
    if "/Folder/" in p: return "folder"
    if "/Dish/" in p: return "dish"
    if "/Desk/" in p: return "desk"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _art(env):
    a = getattr(env, "_cb_art", None)
    if a is None:
        from isaacsim.core.prims import SingleArticulation
        a = SingleArticulation(prim_path=ART, name="cashbox_box_art"); a.initialize(); env._cb_art = a
        env._cb_key_dof = a.get_dof_index("KeyTurn")
    return a


def _key_deg(env):
    a = _art(env)
    return math.degrees(float(np.asarray(a.get_joint_positions())[env._cb_key_dof]))


def _lid_deg(env):
    """The lid's opening angle on its hinge (0 = closed), from the box's and the lid's poses."""
    Rb = _rotm(env.part_state("box")["quat_wxyz"]); Rl = _rotm(env.part_state("lid")["quat_wxyz"])
    R = Rb.T @ Rl
    return math.degrees(math.atan2(R[0, 2], R[0, 0]))


def _release(env, st, key):
    """Declared: the lock is open: the latch (box -> lid) is switched off (one joint state change)."""
    UsdPhysics.Joint(env.stage.GetPrimAtPath(LATCH_J)).GetJointEnabledAttr().Set(False)
    st.update(unlocked=True, relocked=False, opened=False)
    env.event("lid_unlocked", key_deg=round(key, 1), label="declared: the key has turned 85 deg the unlocking way: the latch lets go of the lid")


def on_contact_wants(n0, n1):
    return bool({"key", "lid", "strip", "button"} & {n0,n1}) and any(n.startswith(("tool:", "robot:")) for n in (n0,n1))


def on_contact(env, n0, n1, points, friction=()):
    # Contact names merge both carriages. Recover the signed impulses on each jaw
    # and the actual moment arms on the bow from the original contact report.
    step = env.world.current_time_step_index
    if getattr(env, "_cash_contact_step", None) == step:
        return
    env._cash_contact_step = step
    from pxr import PhysicsSchemaTools
    headers, data, anchors = env.sim_if.get_full_contact_report()
    if not hasattr(env, "_lid_jaws"):
        env._lid_jaws = np.zeros((3,2,3))
        env._key_impulses = {}
        env._edge_pressure = np.zeros(5)
    for header in headers:
        if not header.num_contact_data:
            continue
        paths = [str(PhysicsSchemaTools.intToSdfPath(c)) for c in (header.collider0,header.collider1)]
        names = [env.name_of(path) for path in paths]
        part = next((n for n in names if n in ("key","lid","strip","button")), None)
        if part is None:
            continue
        index = names.index(part)
        other = names[1-index]
        if not other.startswith(("tool:", "robot:")):
            continue
        path = paths[1-index]
        jaw = next((i for i,tag in enumerate(("panda_leftfinger/", "panda_rightfinger/")) if tag in path), None)
        if part == "key" and not paths[index].endswith("/BowCol"):
            continue
        for j in range(header.contact_data_offset, header.contact_data_offset+header.num_contact_data):
            imp = np.array(tuple(data[j].impulse)) * (1 if index == 0 else -1)
            pos = np.array(tuple(data[j].position))
            if part == "key":
                wrench = env._key_impulses.setdefault((other,jaw),np.zeros(9))
                wrench[:3] += imp
                wrench[3:6] += np.cross(pos,imp)
            else:
                if jaw is not None:
                    env._lid_jaws[("lid","strip","button").index(part),jaw] += imp
                down = max(0., -imp[2])
                env._edge_pressure[:3] += down*pos
                env._edge_pressure[3] += down
                if part != "lid":
                    env._edge_pressure[4] += down
        if part == "key":
            # The tangential anchors also turn the bow. The platform's N force
            # convention uses contact-normal impulses, so keep these separately.
            wrench = env._key_impulses.setdefault((other,jaw),np.zeros(9))
            for j in range(header.friction_anchors_offset, min(len(anchors), header.friction_anchors_offset+header.num_friction_anchors_data)):
                imp = np.array(tuple(anchors[j].impulse)) * (1 if index == 0 else -1)
                wrench[3:6] += np.cross(tuple(anchors[j].position),imp)
                wrench[6:] += imp


def key_load(env, key, in_plug):
    origin = np.array(key["pos"])
    axis = _rotm(key["quat_wxyz"])[:,2]
    side = torque = 0.
    for wrench in getattr(env,"_key_impulses",{}).values():
        force = 30.*wrench[:3]
        side += np.linalg.norm(force-axis*np.dot(axis,force))
        torque += 30.*np.dot(axis,wrench[3:6]-np.cross(origin,wrench[:3]+wrench[6:]))
    if hasattr(env,"_key_impulses"):
        env._key_impulses.clear()
    return (float(side),abs(float(torque))) if in_plug else (0.,0.)


def extra_state(env):
    """30 Hz: the key's angle (key_deg; the unlocking way is + or -, hidden), whether the lock is open, the lid's angle on
    its hinge (lid_deg)."""
    st = getattr(env, "_cb", None)
    if st is None:
        st = env._cb = {"unlocked": False}
    k = _key_deg(env)
    angle = _lid_deg(env)
    # A short compression spring at the front stop adds load only in the last 6 degrees.
    fraction = np.clip(1. - max(angle, 0.) / 6., 0., 1.)
    torque = SPRING_MAX_NM + fraction * (env.spec["edge_force_N"] * LID[0] + .54 - SPRING_MAX_NM)
    drive = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(HINGE_J), "angular")
    if abs(torque - st.get("cap", 0.)) > .015:
        drive.GetMaxForceAttr().Set(float(torque))
        drive.GetStiffnessAttr().Set(float(SPRING_K + .10 * fraction))
        st["cap"] = torque
    force = sum(env._contact_row(v).get("N", 0.) for pair, v in env.contact_tick.items()
                if {"lid","strip","button"}.intersection(pair.split("|")) and ("tool:" in pair or "robot:" in pair))
    jaw_extra = 0.
    jaws = getattr(env, "_lid_jaws", None)
    if jaws is not None:
        jaw_extra = max(0., float(np.linalg.norm(jaws,axis=2).sum()-np.linalg.norm(jaws.sum(axis=1),axis=1).sum()))*30.
        jaws.fill(0.)
    force += jaw_extra
    history = st.setdefault("force_history", [])
    history.append(force)
    del history[:-3]
    if len(history) == 3 and np.median(history) > 70.:
        st["bent"] = True
    box = env.part_state("box")
    loose = env.part_state("key")
    Rb = _rotm(box["quat_wxyz"])
    local = Rb.T @ (np.array(loose["pos"]) - box["pos"])
    delta = local - [*LOCK_LOCAL, BOX[2]+LEDGE_T-RECESS_D]
    axis = Rb.T @ _rotm(loose["quat_wxyz"])
    theta = math.radians(env.spec["lock"]["bow_rest_deg"] + k)
    seated = (np.linalg.norm(delta[:2]) <= .002 and abs(delta[2]) <= .002 and axis[2,2] >= math.cos(math.radians(8.))
              and np.dot(axis[:2,0], [math.cos(theta), math.sin(theta)]) >= math.cos(math.radians(20.)))
    # The blade segment intersects the actual mouth plane of the warded slot.
    depth = delta[2] / max(1.e-9, axis[2,2])
    entrance = delta[:2] - np.clip(depth,0.,.0088)*axis[:2,2]
    ex,ey = _rot(-math.degrees(theta), *entrance)
    in_plug = (axis[2,2] > 0. and delta[2] >= -.009 and depth <= .0088 and
               abs(ex) <= .0026 and abs(ey) <= .006)
    side, moment = key_load(env, loose, in_plug)
    key_history = st.setdefault("key_history", [])
    key_history.append(side)
    del key_history[:-3]
    if moment > .8 or (len(key_history) == 3 and np.median(key_history) > 6.):
        if not st.get("snapped"):
            UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["key"]+"/FractureLine")).MakeVisible()
            env.event("key_snapped", side_N=round(side,3), moment_Nm=round(moment,4))
        st["snapped"] = True
    if not st["unlocked"] and seated and abs(k) >= UNLOCK_DEG:
        _release(env, st, k)
    if angle >= 95.:
        st["opened"] = True
    pressure = getattr(env,"_edge_pressure",None)
    edge_N = pressure[4]*30. if pressure is not None else 0.
    pressure_y = None
    if edge_N > 0.:
        pressure_y = float((Rb.T @ (pressure[:3]/pressure[3]-box["pos"]))[1])
    # Downward load seats the thumb pad in its guide. Capture the actual slide
    # coordinate, independent of the concealed strike. Unloading frees it again.
    clamped = edge_N >= 1.
    if clamped != st.get("pad_clamped",False):
        joint = UsdPhysics.PrismaticJoint(env.stage.GetPrimAtPath(ROOT+"/Mech/ThumbSlide"))
        low,high = -.034,.034
        if clamped:
            strip = env.part_state("strip")
            button = env.part_state("button")
            direction = _rotm(strip["quat_wxyz"])[:,1]
            offset = np.clip(np.dot(direction,np.subtract(button["pos"],strip["pos"])),low,high)
            low,high = float(offset)-.00003,float(offset)+.00003
        joint.GetLowerLimitAttr().Set(low)
        joint.GetUpperLimitAttr().Set(high)
        st["pad_clamped"] = clamped
    if pressure is not None:
        pressure.fill(0.)
    aligned = edge_N >= 1. and abs(pressure_y-env.spec["strike_offset_m"]) <= .012
    if aligned and seated and st.get("opened") and st["unlocked"] and angle <= 1.5 and force >= 1.:
        turn = k * env.spec["lock"]["unlock_sign"]
        st["start_turn"] = max(st.get("start_turn", turn), turn)
        if st["start_turn"] - turn >= 85.:
            # The bolt limits separation at the keeper. It cannot pull the lid
            # into the tool as it engages and takes load only on spring return.
            lid = env.part_state("lid")
            catch = np.array(lid["pos"]) + _rotm(lid["quat_wxyz"]) @ [-LID[0]/2,0.,0.]
            keeper = np.array(box["pos"]) + Rb @ [LID_X-LID[0]/2,0.,BOX[2]]
            bolt = UsdPhysics.Joint(env.stage.GetPrimAtPath(LATCH_J))
            gap = float(np.dot(Rb[:,2],catch-keeper))
            stop = UsdPhysics.LimitAPI(bolt.GetPrim(),"transZ")
            stop.GetHighAttr().Set(min(gap+.0002,LID[0]*math.sin(math.radians(1.5))))
            bolt.GetJointEnabledAttr().Set(True)
            st.update(unlocked=False, relocked=True)
            env.event("lid_relocked", key_deg=round(k, 2), sweep=round(st["start_turn"]-turn, 2))
    else:
        st.pop("start_turn", None)
    return {"pressure_y_m": pressure_y, "edge_N": edge_N, "key_side_N": side, "key_moment_Nm": moment, "key_snapped": bool(st.get("snapped")),
            "key_deg": round(k, 2), "unlocked": st["unlocked"], "lid_deg": round(angle, 2),
            "jaw_extra_N": round(jaw_extra, 3), "key_seated": bool(seated), "lid_load_N": round(force, 3), "hinge_bent": bool(st.get("bent")), "relocked": bool(st.get("relocked"))}


def audit_extra(env):
    changes = [{"joint":LATCH_J, "change":e["kind"], "t":e["t"]}
               for e in env.events if e["kind"] in ("lid_unlocked","lid_relocked")]
    return {"declared_joint_changes":changes, "note":"Warded plug, compression spring, latch and sleeve film."}


def hud(env):
    try:
        st = getattr(env, "_cb", None) or {}
        return f"Measured: key {_key_deg(env):+.0f} deg · {'unlocked' if st.get('unlocked') else 'locked'} · lid open {_lid_deg(env):.0f} deg"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; b = sp["box"]; lk = sp["lock"]
    sb, sl = env.part_state("box"), env.part_state("lid")
    Rb = _rotm(sb["quat_wxyz"]); Rl = _rotm(sl["quat_wxyz"]); pb = np.asarray(sb["pos"], float); pl = np.asarray(sl["pos"], float)
    from isaacsim.core.prims import SingleRigidPrim
    kp = getattr(env, "_cb_keyprim", None)
    if kp is None:
        kp = SingleRigidPrim(prim_path=KEY, name="cashbox_key"); kp.initialize(); env._cb_keyprim = kp
    _, kq = kp.get_world_pose(); ky = _rotm(np.asarray(kq, float))[:, 1]
    lock = pb + Rb @ np.array([LOCK_LOCAL[0], LOCK_LOCAL[1], BOX[2] + LEDGE_T])
    hinge = pb + Rb @ np.array([BOX[0] / 2, 0.0, BOX[2]])
    objs = {"box": {"pos": np.round(pb, 5).tolist(), "quat_wxyz": np.round(sb["quat_wxyz"], 5).tolist(), "size_m": list(BOX),
                    "note": "pos = the centre of the box's bottom face; local x = its depth (the lid's hinge is on its +x side, "
                            "the lock ledge along its -x top edge), local y = its width, local z up"},
            "lid": {"pos": np.round(pl, 5).tolist(), "quat_wxyz": np.round(sl["quat_wxyz"], 5).tolist(), "size_m": list(LID),
                    "note": "pos = the centre of the lid's underside (on the box's top while closed, behind the ledge); same axes as the box while closed"}}
    fx = {"lock": {"recess_top_center_xyz": np.round(lock, 5).tolist(), "recess_radius_m": RECESS_R, "recess_depth_m": RECESS_D,
                   "bow_size_m": list(BOW), "bow_long_axis_xy": np.round(ky[:2] / max(1e-9, np.linalg.norm(ky[:2])), 5).tolist(),
                   "key_deg": round(_key_deg(env), 2), "unlocked": bool((getattr(env, "_cb", None) or {}).get("unlocked")),
                   "note": "With the grooved blade fully seated, the shoulder rests at the recess floor. The lock opens after "
                           "85 deg one way (which way is not reported) and turns no further than 92 deg"},
          "hinge": {"point_xyz": np.round(hinge, 5).tolist(), "axis_xyz": np.round(Rb[:, 1], 5).tolist(), "lid_deg": round(_lid_deg(env), 2),
                    "max_deg": HINGE_MAX_DEG, "note": "the lid opens by turning about this axis (its front edge goes up); once unlocked its spring opens it, it stops at 110 deg"},
          "desk_top_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    for name, size in (("tray",[.193,.252,.036]),("coin0",[.041,.041,.016]),("coin1",[.041,.041,.016]),("sleeve",[.134,.094,.0024])):
        part = env.part_state(name)
        objs[name] = {"pos":part["pos"], "quat_wxyz":part["quat_wxyz"], "size_m":size}
    for name, size in (("strip",[.016,.104,.004]),("button",[.015,.010,.007])):
        state = env.part_state(name)
        objs[name] = {"pos":state["pos"], "quat_wxyz":state["quat_wxyz"], "size_m":size}
    fx["mat"] = {"center_xy":sp["mat_xy"],"size_xy":[.258,.298],"top_z":BT+.004}
    fx["folder"] = {"center_xy":sp["folder_xy"],"size_xy":[.170,.136],"top_z":BT+.004}
    fx["insert"] = {"bar_local_xyz":[0,0,.028], "bar_size_m":[.006,.194,.005],
                    "seat_local_xyz":[.018,0,.026], "window_local_xyz":[0,0,.0024],"window_width_m":.036}
    loose = env.part_state("key")
    objs["key"] = {"pos": loose["pos"], "quat_wxyz": loose["quat_wxyz"], "bow_size_m": list(BOW),
                   "note": "origin at shoulder, z up the bow, grooved corner at local +x,+y"}
    fx["lock"]["slot_long_axis_xy"] = fx["lock"]["bow_long_axis_xy"]
    fx["lock"]["bow_long_axis_xy"] = _rotm(loose["quat_wxyz"])[:2,1].tolist()
    fx["dish"] = dict(sp["dish"], support_z=BT+.013)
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
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The room's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "box_top": ((0.24, 0.02, BT + 0.42), (0.38, 0.02, BT + 0.09), 26.0),     # from above the desk onto the ledge and the lock
        "box_side": ((0.46, -0.55, BT + 0.20), (0.46, 0.02, BT + 0.10), 30.0),   # from the side: the lid and its hinge
    }
