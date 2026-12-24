"""Scene module of a RoboDIY Exam task: everything the simulator needs to know about this task, and nothing about how to
solve it. The platform imports this file in the robot service (the `sim` sidecar), which builds the scene of the
episode's seed (the public seed, or the maintainers' hidden one) and runs the live episode.
docs/scene-api.md describes every name below; the platform's robodiy_sim library does the rest (robot, tool station,
printer mounting, physics stepping, recording).

Rules: the scene is a pure function of the seed (make_spec), so the same seed always builds the same scene; gravity
stays on for every workpiece; no welds, pose writes or hidden attachments; every mechanism that is not plain contact
physics is declared (DECLARED_JOINTS, card.md).
"""
import numpy as np

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "space-the-five-sliders"
TITLE = 'Space the five sliders'
GOAL = "Set all five stops on the optical rail to their matching marks in one coordinated stroke, then release them."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell

# robot start pose (7 arm joints + 2 finger joints) and cameras
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -1.05, 1.62), (0.33, 0.0, 0.98), 25.0)      # (eye, target, focal length mm) of the video's wide camera
PIP_OFF = (0.17, -0.19, 0.13)                                   # close-up camera offset from what it follows
PIP_FOCAL = 40.0


BT = .86
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FOOTER = "Five independent slides with viscous resistance · One robot · No resets"
INTRO_LINE = "Space the five stops in a single stroke. Rail resistance varies."
NAMES = ("amber", "blue", "green", "magenta", "white")
COLORS = ((1., .33, .015), (.025, .33, .98), (.015, .8, .33), (.92, .04, .57), (.95, .96, .97))
PARTS = {name: ROOT + "/Slide_" + name for name in NAMES}
SEALABLE = {name: False for name in NAMES}
DECLARED_JOINTS = [ROOT + "/Guides/" + name for name in NAMES]
PIN_R = .0045
PIN_H = .020
RAIL_Z = BT + .032
BODY_Z = RAIL_Z + .005
FAST_CONTACTS = True


def make_spec(seed, variant=None):
    import numpy as np
    rng = np.random.default_rng(int(seed))
    cx = round(float(rng.uniform(.407, .437)), 5)
    cy = round(float(rng.uniform(-.025, .025)), 5)
    starts = [-75, -45, -15, 15, 45]
    ends = [-95, -60, -6, 45, 95]
    def coordinates(values):
        return [round(cx + (x + float(rng.uniform(-1.5, 1.5)))*.001, 6) for x in values]
    return dict(seed=int(seed), task=TASK_ID, units="m", worktop_z=BT, robot_base=[0., 0., BT+.008],
                clear_top_z=BT+.11, station=dict(center_xy=[-.02, -.60], top_z=BT+.32,
                opening=[.25, .15], depth=.27), center_xy=[cx,cy], names=list(NAMES),
                starts=coordinates(starts), targets=coordinates(ends),
                pin_radius=PIN_R, pin_height=PIN_H, body_z=BODY_Z,
                drag_Ns_m=[round(float(x), 3) for x in rng.uniform(12., 34., 5)],
                hidden=["drag_Ns_m"])


def workspace(spec):
    return {"x": [-.35, .95], "y": [-.80, .85], "z": [.86, 1.56]}


# Reuse the standard RoboDIY electronics bench, room and lights from set-the-dip-switches (CC BY 4.0).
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
def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



# ------------------------------------------------------------------------------------------------ runtime hooks
def add_task(A, spec):
    cx,cy=spec["center_xy"]
    rail=ROOT+"/Rail"
    slate=A.mat("Anodized",(.04,.067,.106),.38,.65)
    metal=A.mat("Guide",(.34,.41,.46),.35,.8)
    rubber=A.pmat("Carriage",.22,.16)
    A.box(rail+"/Housing",(cx,cy,BT+.016),(.246,.084,.032),slate,.002)
    A.collider_box(rail+"/HousingCollision",(cx,cy,BT+.016),(.246,.084,.032),rubber,.0003)
    for sign,side in ((1,"Back"),(-1,"Front")):
        A.box(rail+"/"+side,(cx,cy+sign*.012,RAIL_Z+.0002),(.233,.003,.0004),metal,.0001)
    for i,name in enumerate(NAMES):
        color=A.mat("Marker_"+name,COLORS[i],.4,.22)
        for sign,side in ((1,"Back"),(-1,"Front")):
            A.box(rail+"/Tick"+side+name,(spec["targets"][i],cy+sign*.029,RAIL_Z+.00015),
                  (.005,.022,.0003),color,.0001)
        p=PARTS[name]
        S.rigid(A,p,[spec["starts"][i],cy,BODY_Z],0.,.055)
        A.box(p+"/Base",(0,0,0),(.018,.019,.008),metal,.0006)
        A.collider_box(p+"/SlideColl",(0,0,0),(.018,.019,.008),rubber,.0003)
        pin=A.prism(p+"/Post",(0,0,.004+PIN_H/2),PIN_R,PIN_H,color,32)
        A.make_collider(pin,rubber,.0003)
    return {"carriages":list(PARTS.values())}


def post_build(H,spec):
    from pxr import Gf,Sdf,UsdPhysics,PhysxSchema
    stage=H["stage"]
    cx,cy=spec["center_xy"]
    for i,name in enumerate(NAMES):
        j=UsdPhysics.PrismaticJoint.Define(stage,DECLARED_JOINTS[i])
        j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[name])])
        j.CreateAxisAttr("X")
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(spec["starts"][i],cy,BODY_Z))
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0.,0.,0.))
        j.CreateLowerLimitAttr(cx-.111-spec["starts"][i])
        j.CreateUpperLimitAttr(cx+.111-spec["starts"][i])
        drive=UsdPhysics.DriveAPI.Apply(j.GetPrim(),"linear")
        drive.CreateTypeAttr("force")
        drive.CreateTargetVelocityAttr(0.)
        drive.CreateStiffnessAttr(0.)
        drive.CreateDampingAttr(spec["drag_Ns_m"][i])
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    return {"declared":DECLARED_JOINTS}


def name_of(p):
    if "/Rail/" in p: return "rail"
    if "/Bench/" in p: return "bench"
    if "/Ground" in p: return "floor"
    return None


def extra_state(env):
    return {}


def privileged_observation(env):
    sp=env.spec
    objects={}
    for name in NAMES:
        s=env.part_state(name)
        objects[name]={"pos":list(s["pos"]), "quat_wxyz":list(s["quat_wxyz"]),
                       "size":[.018,.019,.008],"pin_radius_m":PIN_R,
                       "pin_height_above_base_m":PIN_H,"pin_bottom_above_center_m":.004}
    return {"objects":objects,"fixtures":{"rail_center_xy":sp["center_xy"],"deck_z":RAIL_Z,
            "start_x_m":dict(zip(NAMES,sp["starts"])),"marked_x_m":dict(zip(NAMES,sp["targets"])),
            "worktop_z":BT,"robot_base_xyz":sp["robot_base"],
            "tool_station_center_xy":sp["station"]["center_xy"],"tool_station_top_z":sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [{"id":"T00","name":"stock fingers","kind":"parallel_jaw","notes":"Franka Hand, 0-80 mm opening"}]


def CAMERAS(spec):
    return {"overview":MAIN_CAM,"rail":((.421,-.001,1.32),(.421,0.,RAIL_Z),26.),
            "edge":((.49,-.39,1.05),(.421,0.,RAIL_Z),34.)}
