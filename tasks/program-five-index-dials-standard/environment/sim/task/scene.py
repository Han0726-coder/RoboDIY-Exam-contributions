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

TASK_ID = "program-five-index-dials"
TITLE = 'Program five index dials'
GOAL = 'Turn all five dials to their marked settings in one straight stroke, then release them.'
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell

# robot start pose (7 arm joints + 2 finger joints) and cameras
Q0 = [-0.75, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -1.05, 1.62), (0.33, 0.0, 0.98), 25.0)      # (eye, target, focal length mm) of the video's wide camera
PIP_OFF = (.14, -.0001, .53)
PIP_FOCAL = 21.0


BT = .86
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FOOTER = 'Five free dials · One robot · No resets'
INTRO_LINE = 'Turn the five dials together. Follow each arc to its mark.'
NAMES = ("amber", "blue", "green", "magenta", "white")
COLORS = ((1., .33, .015), (.025, .33, .98), (.015, .8, .33), (.92, .04, .57), (.95, .96, .97))
PARTS = {n: ROOT + "/Dial_" + n for n in NAMES}
SEALABLE = {n: False for n in NAMES}
DECLARED_JOINTS = [ROOT + "/Guides/" + n for n in NAMES]
DECK = BT + .035
AXIS_Z = DECK + .004
DISK_R, DISK_H = .0165, .006
PITCH_R, PIN_R, PIN_H = .014, .0018, .014
FAST_CONTACTS = True


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    cx, cy = round(float(rng.uniform(.40, .44)), 5), round(float(rng.uniform(-.024, .024)), 5)
    # The targets on the two outward-facing wheels share a sign in their own face frames.
    values = [45, -90, 135, -180, int(rng.choice([-45,90,-135]))]
    if rng.integers(2):
        values = [-a for a in values]
    rng.shuffle(values)
    majority = 1 if sum(x>0 for x in values)>2 else -1
    ends = [x for x in values if x*majority>0][:2]
    for x in ends:
        values.remove(x)
    values = [ends[0], *values, ends[1]]
    dials = []
    for i, name in enumerate(NAMES):
        x = round(cx + float(rng.uniform(-.0015, .0015)), 6)
        side = -1 if i==0 else 1 if i==4 else 0
        y = round(cy + (.076*side if side else .044*(i-2)), 6)
        z = round(DECK+float(rng.uniform(.042,.046)),6) if side else AXIS_Z
        normal = [0,side,0] if side else [0,0,1]
        # Pin centres and the coloured pointer have separate angular datums.
        offset = round(float(rng.uniform(9.,11.)),2)
        dials.append(dict(name=name, center_xyz=[x,y,z], face_axis=normal,
                          phase_deg=-offset if values[i]>0 else offset, target_deg=values[i]))
    return dict(seed=int(seed), task=TASK_ID, units="m", worktop_z=BT, robot_base=[0., 0., BT+.008],
                clear_top_z=BT+.11, station=dict(center_xy=[-.02, -.60], top_z=BT+.32,
                opening=[.26, .25], depth=.27), center_xy=[cx,cy], names=list(NAMES),
                dials=dials, pitch_radius_m=PITCH_R, pin_radius_m=PIN_R, pin_height_m=PIN_H,
                pin_count=8, disk_radius_m=DISK_R, disk_height_m=DISK_H,
                damping_per_s=[round(float(a), 3) for a in rng.uniform(50., 64., 5)],
                hidden=["damping_per_s"])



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
    import math
    from pxr import Gf, PhysxSchema, UsdPhysics
    cx, cy = spec["center_xy"]
    panel = ROOT + "/Panel"
    enamel = A.mat("Graphite", (.028, .052, .09), .42, .5)
    rotor = A.mat("BlueSteel", (.085, .13, .19), .35, .56)
    alloy = A.mat("PinSteel", (.72, .79, .88), .25, .7)
    bearing = A.pmat("PinSurface", .18, .13)
    A.box(panel+"/Case", (cx,cy,BT+.0175), (.096,.236,.035), enamel, .003)
    A.collider_box(panel+"/CaseCollider", (cx,cy,BT+.0175), (.096,.236,.035), bearing, .00025)
    for i, item in enumerate(spec["dials"]):
        n = item["name"]
        x,y,z = item["center_xyz"]
        angle = item["target_deg"]
        axis = item["face_axis"]
        side = axis[1]
        kind = "Y" if side else "Z"
        ink = A.mat("Enamel_"+n, COLORS[i], .46, .05)
        dial = panel + "/" + n
        A.xform(dial, (x,y,z))
        if side:
            # Fixed pedestal. Outer face sits 1 mm behind the moving disc.
            extents = (.050,.005,.070)
            ctr = (0,-side*.0065, DECK+.035-z)
            A.box(dial+"/Bracket", ctr, extents, enamel, .0009)
            A.collider_box(dial+"/BracketCollider", ctr, extents, bearing, .00025)
        def xyz(u,v,w):
            return (u,side*w,-side*v) if side else (u,v,w)
        def polar(r,degrees,w):
            t=math.radians(degrees)
            return xyz(r*math.cos(t),r*math.sin(t),w)
        A.prism(dial+"/Bearing",xyz(0,0,-.0035),.006,.001,rotor,32,axis=kind)
        for j in range(abs(angle)//9):
            a=9*j if angle>0 else -9*j
            A.prism(dial+f"/Dot{j}",polar(.019,a,-.00388),.00082,.00024,ink,12,axis=kind)
        for j in range(4):
            A.prism(dial+f"/Tick{j}",polar(.0186+.0005*j,angle,-.00382),.00155,.00036,ink,16,axis=kind)
        p=PARTS[n]
        # Model the full assembly as a balanced solid rotor. The pins provide
        # the contact geometry. The bearing passes through the centre of mass.
        mass = .09
        body = S.rigid(A, p, (x, y, z), 0., mass)
        axial = mass * DISK_R**2 / 2
        transverse = mass * (3 * DISK_R**2 + DISK_H**2) / 12
        moments = (transverse, axial, transverse) if side else (transverse, transverse, axial)
        props = UsdPhysics.MassAPI(body)
        props.CreateCenterOfMassAttr(Gf.Vec3f(0., 0., 0.))
        props.CreateDiagonalInertiaAttr(Gf.Vec3f(*moments))
        props.CreatePrincipalAxesAttr(Gf.Quatf(1.))
        PhysxSchema.PhysxRigidBodyAPI.Apply(body).CreateAngularDampingAttr(spec["damping_per_s"][i])
        wheel=A.prism(p+"/Disc",(0,0,0),DISK_R,DISK_H,rotor,48,axis=kind)
        A.make_collider(wheel,bearing,.00025)
        needle=(.010,.00022,.0026) if side else (.010,.0026,.00022)
        A.box(p+"/Needle",xyz(.005,0,.00311),needle,ink,.00006)
        A.prism(p+"/Hub",xyz(0,0,.00314),.0026,.00028,ink,24,axis=kind)
        for j in range(8):
            pt=polar(PITCH_R,45*j+item["phase_deg"],DISK_H/2+PIN_H/2)
            pin=A.prism(p+f"/Tooth{j}",pt,PIN_R,PIN_H,alloy,24,axis=kind)
            A.make_collider(pin,bearing,.00025)
    return {"wheels": list(PARTS.values())}


def post_build(H, spec):
    from pxr import Gf, Sdf, UsdPhysics, PhysxSchema
    for path, d in zip(DECLARED_JOINTS, spec["dials"]):
        joint = UsdPhysics.RevoluteJoint.Define(H["stage"], path)
        joint.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[d["name"]])])
        joint.CreateAxisAttr("Y" if d["face_axis"][1] else "Z")
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*d["center_xyz"]))
        joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.,0.,0.))
        PhysxSchema.PhysxJointAPI.Apply(joint.GetPrim())
    return {"declared":DECLARED_JOINTS}


def name_of(p):
    if "/Panel/" in p: return "panel"
    if "/Bench/" in p: return "bench"
    if "/Ground" in p: return "floor"
    return None


def extra_state(env):
    return {}


def privileged_observation(env):
    sp = env.spec
    objects = {}
    for d in sp["dials"]:
        n=d["name"]
        state = env.part_state(n)
        objects[n] = dict(pos=list(state["pos"]), quat_wxyz=list(state["quat_wxyz"]),
            disk_radius_m=DISK_R, disk_height_m=DISK_H, pin_count=8,
            pin_radius_m=PIN_R, pin_height_m=PIN_H, pitch_radius_m=PITCH_R, first_pin_local_deg=d["phase_deg"], face_axis=d["face_axis"])
    return {"objects":objects, "fixtures":dict(panel_center_xy=sp["center_xy"], deck_z=DECK,
            dials=sp["dials"], worktop_z=BT, robot_base_xyz=sp["robot_base"],
            tool_station_center_xy=sp["station"]["center_xy"], tool_station_top_z=sp["station"]["top_z"])}


def public_inventory(open_set=True):
    return [{"id":"T00","name":"stock fingers","kind":"parallel_jaw","notes":"Franka Hand, 0-80 mm opening"}]


def CAMERAS(spec):
    return {"overview": MAIN_CAM, "panel": ((.420,-.0001,2.00),(.420,0.,DECK),74.),
            "amber_face": ((.42,-.54,DECK+.044),(.42,-.076,DECK+.044),58.),
            "white_face": ((.42,.54,DECK+.044),(.42,.076,DECK+.044),58.),
            "edge": ((.69,-.26,1.15),(.42,0.,DECK),31.)}



def pip_focus(env):
    return [*env.spec["center_xy"], AXIS_Z]
