"""A depot electronics bay. Bench, lighting and Panda setup adapted from the public
RoboDIY Exam two-arm bushing bay and six-pin fixture, CC BY 4.0.
All plug forces arise from contact with declared passive sliding contacts.
"""
import math
import numpy as np
from robodiy_sim import author as S

TASK_ID = "extract-the-circuit-board"
TITLE = "Extract the circuit board"
GOAL = "Support the three green pads as you lift the board out of its sockets, carry it by the reinforced edges into the blue nest and withdraw the tools."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
BIMANUAL = True
FAST_CONTACTS = True
MAIN_CAM = ((1.12, -.55, 1.67), (.404, -.10, .970), 39.)
PIP_OFF = (.18, .155, .22)
PIP_FOCAL = 38.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
INTRO_LINE = "Extract a populated board from four friction sockets"
FOOTER = "Three support pads · Four plugs · One storage nest"
KEYS = tuple("shoe%d" % i for i in range(8))
PARTS = {n: ROOT + "/Moving/" + n for n in ("board", *KEYS)}
SEALABLE = {n: False for n in PARTS}
DECLARED_JOINTS = [ROOT + "/Springs/" + k for k in KEYS]
# Board-local coordinates are ordinary world-aligned x, y, z. Dimensions below in mm.
PADS = [(-48, 13), (48, 13), (0, -23)]
CHIPS = [(-48, -14, 22, 18, 25), (48, -14, 22, 18, 17),
         (0, 23, 20, 18, 22), (-24, -26, 8, 10, 9), (24, -26, 8, 10, 11)]
PLUGS = [(x, y) for x in (-24, 24) for y in (13, -7)]
SEATS = [(x, y) for x in (-78, 78) for y in (-22, 22)]


def at(center, xyz):
    return [a + b*.001 for a, b in zip(center, xyz)]


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))

    def sample(lo, hi):
        return round(float(rng.uniform(lo, hi)), 6)

    origin = [sample(.382, .420), sample(-.012, .012), BT+.185]
    receiver = [origin[0]+sample(-.022, .022), origin[1]-sample(.198, .218), origin[2]]
    shoes = []
    for x, y in PLUGS:
        for sign in (-1, 1):
            shoes.append(dict(name=KEYS[len(shoes)], sign=sign, home=at(origin,(x, y+sign*5.05, -7))))
    depths = list(map(int, rng.permutation([3,7,12])))
    springs = [sample(480.,560.) for _ in KEYS]
    sign = int(rng.choice([-1,1]))
    pads = [[x,sign*y] for x,y in PADS]
    devices = [[x,sign*y if i<3 else y,w,b,h] for i,(x,y,w,b,h) in enumerate(CHIPS)]
    shields = [[x,y,-33.5,30,21,5] for x,y in pads]
    return dict(task=TASK_ID, seed=int(seed), units="m", origin=origin, worktop_z=BT,
                receiver=receiver, board=at(origin, (0,0,.15)), mass_kg=.32,
                pad_xy_mm=pads, depths_mm=depths,
                components_mm=devices, plugs_xy_mm=[list(p) for p in PLUGS],
                seats_xy_mm=[list(p) for p in SEATS], shoes=shoes,
                windows_mm=[[x,0,30,102 if x else 72] for x in (-48,0,48)],
                shield_xyz_size_mm=shields,
                spring_N_m=springs, hidden=["spring_N_m"],
                clear_top_z=BT+.340, robot_base=[0., -.32, BT+.012],
                arms={a:dict(base=[0., y, BT+.012], station_key=k) for a,y,k in
                      [("right",-.32,"station"),("left",.32,"station_left")]},
                station=dict(center_xy=[-.05,-.92],top_z=BT+.33,opening=[.28,.44],depth=.30),
                station_left=dict(center_xy=[-.05,.92],top_z=BT+.33,opening=[.28,.44],depth=.30))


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
def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



def add_task(A, spec):
    slate = A.mat("Anodized", (.09,.16,.22), .39, .61)
    steel = A.mat("GroundSteel", (.41,.48,.53), .34, .72)
    pcb = A.mat("Laminate", (.035,.23,.22), .5)
    gold = A.mat("Copper", (.93,.55,.11), .31, .54)
    shoe = A.mat("Wiper", (.52,.28,.12), .29, .64)
    green = A.mat("BearingGreen", (.20,.88,.16), .45)
    white = A.mat("Silkscreen", (.98,.98,.91), .63)
    black = A.mat("Ink", (.016,.031,.046), .52)
    red = A.mat("Sensitive", (.87,.10,.055), .33)
    blue = A.mat("Cradle", (.04,.26,.72), .48)
    yellow = A.mat("Grip", (1.,.68,.05), .39)
    normal = A.pmat("Bay", .45, .38)
    contact = A.pmat("Connector", .28, .21)
    grip = A.pmat("Insulated", 1.0, .87)
    o = spec["origin"]
    d = spec["receiver"]
    zero = (0.,0.,0.)

    def solid(path, root, xyz, size, color, material=normal):
        pos = at(root, xyz)
        dims = tuple(.001*v for v in size)
        A.box(path, pos, dims, color, .00017)
        A.collider_box(path+"Col", pos, dims, material, .00015)

    # The outer deck windows extend into the end beams. Guard rails span the openings.
    F = ROOT+"/Frame"
    for j, sign in enumerate((-1, 1)):
        solid(F+"/Wall%d"%j, o, (90*sign,0,-110.5), (20,112,149), slate)
        solid(F+"/Side%d"%j, o, (81.5*sign,0,-26), (37,112,20), steel)
        solid(F+"/Land%d"%j, o, (78*sign,0,-8), (16,62,16), slate)
        # Two through sockets in each rib. No solid lies below a plug tip.
        for i, flank in enumerate((-1,1)):
            solid(F+"/Cheek%d%d"%(j,i),o,(24*sign+flank*7.5,0,-26),(3,72,20),slate)
        for i,(lo,hi) in enumerate(((-36,-15.6),(1.6,4.4),(21.6,36))):
            solid(F+"/Web%d%d"%(j,i),o,(24*sign,(lo+hi)/2,-26),(12,hi-lo,20),slate)
        solid(F+"/End%d"%j, o, (0,46*sign,-26), (66,20,20), steel)
        for k, flank in enumerate((-1,1)):
            solid(F+"/Rim%d%d"%(j,k),o,(48*flank,53.5*sign,-26),(30,5,20),steel)
        solid(F+"/Guard%d"%j, o, (0,41*sign,4.5), (32,10,41), slate)
        A.box(F+"/Trim%d"%j,at(o,(0,41*sign,25.05)),(.032,.010,.0001),steel,0.)
    for i,(x,y) in enumerate(PLUGS):
        for j, sign in enumerate((-1,1)):
            solid(F+"/Socket%d%d"%(i,j), o, (x+sign*7.5,y,-8), (3,18,16), steel)
            solid(F+"/Stop%d%d"%(i,j), o, (x,y+9.3*sign,-8), (12,1.4,16), slate)
    for i,rail in enumerate(spec["shield_xyz_size_mm"]):
        solid(F+"/Shield%d"%i,o,rail[:3],rail[3:],steel)
    # A physical gauge shelf on the outside of the frame, clear of the moving board.
    solid(F+"/GaugeBase",o,(119,0,-14),(38,92,28),steel)
    for i,h in enumerate((3,7,12)):
        y = 27*(1-i)
        solid(F+"/Gauge%d"%i,o,(119,y,h/2),(24,19,h),green)
        for j in range(i+1):
            A.box(F+"/GaugeStripe%d%d"%(i,j),at(o,(119+6*(j-i/2),y,h+.06)),(.0034,.011,.0001),white,0.)
    N = ROOT+"/Nest"
    solid(N+"/Stem", d, (0,0,-116.5), (130,76,137), slate)
    solid(N+"/Base", d, (0,0,-43), (202,104,10), blue)
    for i,(x,y) in enumerate(SEATS):
        solid(N+"/Seat%d"%i, d, (x,y,-19), (12,12,38), blue)
        A.box(N+"/Ring%d"%i, at(d,(x,y,-.55)), (.0123,.0123,.0006), white, .0001)
    for j, sign in enumerate((-1,1)):
        solid(N+"/Lip%d"%j, d, (98*sign,0,-13), (6,104,50), blue)
        for k, side in enumerate((-1,1)):
            solid(N+"/Wing%d%d"%(j,k), d, (68*side,47*sign,-13), (54,10,50), blue)

    B = PARTS["board"]
    S.rigid(A, B, spec["board"], 0., spec["mass_kg"])
    solid(B+"/Mid",zero,(0,0,2.5),(40,66,5),pcb)
    for j, sign in enumerate((-1,1)):
        solid(B+"/Wing%d"%j,zero,(54*sign,0,2.5),(68,70,5),pcb)
        solid(B+"/Grip%d"%j,zero,(0,29*sign,12),(32,8,14),yellow,grip)
    for i,((x,y),height) in enumerate(zip(spec["pad_xy_mm"],spec["depths_mm"])):
        solid(B+"/Foot%d"%i,zero,(x,y,-height/2),(24,19,height),green)
        # Leave the ridge exposed beside the middle height mark.
        mark_y = y if i!=2 else math.copysign(14,y)
        A.box(B+"/Tag%d"%i,at(zero,(x,mark_y,5.055)),(.022,.015,.0001),black,0.)
        count = (3,7,12).index(height)+1
        for j in range(count):
            A.box(B+"/Bar%d%d"%(i,j),at(zero,(x+6*(j-(count-1)/2),mark_y,5.13)),
                  (.0034,.011,.00008),white,0.)
    # Route the painted tracks on the side away from the outer tags.
    track_sign = -1 if spec["pad_xy_mm"][0][1] > 0 else 1
    for i, sign in enumerate((-1,1)):
        for j in range(5):
            A.box(B+"/Trace%d%d"%(i,j),at(zero,(sign*53,track_sign*(5+3*j),5.035)),(.042,.0006,.00005),gold,0.)
            A.prism(B+"/Via%d%d"%(i,j),at(zero,(sign*74,track_sign*(5+3*j),5.055)),.0011,.00008,gold,14)
    A.prism(B+"/Index",at(zero,(-79,26,5.08)),.004,.0001,white,20)
    for i,(x,y,w,b,h) in enumerate(spec["components_mm"]):
        solid(B+"/Component%d"%i,zero,(x,y,-h/2),(w,b,h),red)
    for i,(x,y) in enumerate(PLUGS):
        points = [at(zero,(x+4*a,y+half*b,z)) for z,half in ((0,3),(-15,3),(-26,1.35))
                  for a in (-1,1) for b in (-1,1)]
        A.make_collider(A.hull(B+"/Blade%d"%i, points, gold), contact, .00012)
    for q in spec["shoes"]:
        p = PARTS[q["name"]]
        S.rigid(A,p,q["home"],0.,.020)
        A.make_collider(A.prism(p+"/Button",zero,.002,.009,shoe,24,axis="X"),contact,.00012)
    return dict(moving=list(PARTS))


def post_build(H, spec):
    from robodiy_sim import bimanual
    from pxr import Gf, Sdf, UsdPhysics
    info = dict(bimanual.add_second_arm(H,spec,None))
    mass = UsdPhysics.MassAPI(H["stage"].GetPrimAtPath(PARTS["board"]))
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0.,0.,0.))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(.00015,.00085,.00098))
    for i, q in enumerate(spec["shoes"]):
        j = UsdPhysics.PrismaticJoint.Define(H["stage"], DECLARED_JOINTS[i])
        j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[q["name"]])])
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(*q["home"]))
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0.,0.,0.))
        j.CreateAxisAttr("Y")
        sign = q["sign"]
        j.CreateLowerLimitAttr(-.00125 if sign>0 else -.00155)
        j.CreateUpperLimitAttr(.00155 if sign>0 else .00125)
        spring = spec["spring_N_m"][i]
        drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(),"linear")
        drive.CreateTypeAttr("force")
        drive.CreateTargetPositionAttr(-sign*(.00125+.1/spring))
        drive.CreateTargetVelocityAttr(0.)
        drive.CreateStiffnessAttr(spring)
        drive.CreateDampingAttr(6.45)
    return info


def name_of(path):
    if any("/Frame/"+k in path for k in ("Socket","Stop","Web","Cheek")):
        return "socket"
    for token,name in (("/Nest/Seat","seat"),("/Nest/","nest"),("/Frame/","frame"),("/Bench/","bench")):
        if token in path:
            return name
    return None


def privileged_observation(env):
    s = env.spec
    objects = {}
    for k in PARTS:
        state = env.part_state(k)
        objects[k] = {n:list(state[n]) for n in ("pos","quat_wxyz")}
    objects["board"].update(span_mm=[176,70,5], edge_span_mm=66, edge_height_mm=19,
                            **{k:s[k] for k in ("pad_xy_mm","depths_mm","components_mm","plugs_xy_mm")})
    return dict(objects=objects, fixtures={k:s[k] for k in (
        "origin","receiver","seats_xy_mm","shoes","windows_mm","shield_xyz_size_mm","station","station_left","arms","worktop_z")})


def public_inventory(open_set=True):
    return [dict(id="T00", name="stock fingers", kind="parallel_jaw", notes="0 to 80 mm, both arms")]


def CAMERAS(spec):
    return dict(overview=MAIN_CAM, overhead=((.426,.001,1.51),(.426,0.,.979),33.),
                underside=((.401,-.002,.812),(.401,0.,.967),18.),
                contacts=((.402,.264,.908),(.402,0.,.958),38.),
                side=((.782,.164,1.20),(.402,0.,.993),47.),
                nest=((.401,-.207,1.48),(.401,-.208,.985),34.))


def pip_focus(env):
    return np.asarray(env.part_state("board")["pos"])

def on_contact_wants(a, b):
    return a == "board" or b == "board"


def on_contact(env, a, b, points, friction=()):
    """Group all shape pairs of one physics step before measuring concurrent loads.

    The service sorts body names without flipping the impulse. Infer the
    bearing side geometrically and take the magnitude of its normal projection.
    These counters never act on the mechanism.
    """
    if not on_contact_wants(a, b):
        return
    other = b if a == "board" else a
    step = int(env.world.current_time_step_index)
    if not hasattr(env, "_pcb_samples"):
        env._pcb_samples = {}
    rec = env._pcb_samples.get(step)
    if rec is None:
        from robodiy_sim.env import quat_to_mat
        p, q = env.parts["board"].get_world_pose()
        rec = (np.asarray(p, float), quat_to_mat(q).T, [0.]*6)
        env._pcb_samples[step] = rec
    center, rot, forces = rec
    hand = other.startswith(("tool:", "robot:"))
    for point, impulse in points:
        norm = math.hypot(*impulse)
        if not norm:
            continue
        x,y,z = (rot @ (np.asarray(point)-center))*1000.
        ix,iy,iz = rot @ impulse
        force = 240.*norm
        # Contact against a mating socket is legitimate. The other components
        # have no mating surface. This check also catches a strike on the nest.
        chip = any(abs(x-u)<=w/2+.5 and abs(y-v)<=l/2+.5 and -h-.5<=z<=.35
                   for u,v,w,l,h in env.spec["components_mm"])
        half = 3.-.15*max(0.,-z-15.)
        blade = (-26.5<=z<=.35 and any(abs(x-u)<=4.5 and abs(y-v)<=half+.5 for u,v in PLUGS))
        if chip or (blade and other not in KEYS and other!="socket"):
            forces[4] += force
        elif hand:
            # The raised yellow edges and their exposed lower sidewall are reinforced.
            if abs(x)<=16.5 and ((24.5<=abs(y)<=33.5 and 4.5<=z<=19.5)
                                or (abs(abs(y)-33)<=.5 and -.5<=z<=5)):
                if math.hypot(ix,iy) >= .65*norm:
                    forces[5] += force
                continue
            for i,((u,v),h) in enumerate(zip(env.spec["pad_xy_mm"],env.spec["depths_mm"])):
                if abs(x-u)<=12 and abs(y-v)<=9.5 and abs(z+h)<=.6 and abs(iz)>=.9*norm:
                    forces[i] += 240.*abs(float(iz))
                    break
            else:
                forces[3] += force


def clear_bay(env):
    """Fixed light curtains at the two open portals and under the deck."""
    x,y,z = env.spec["origin"]
    # Walls lie at |x| >= 80. Only open air crosses these beams in an empty bay.
    for dy in (-.055,.055):
        for h in range(39,184,2):
            hit = env.sq.raycast_closest((x-.079,y+dy,z-h*.001),(1.,0.,0.),.158)
            if hit and hit.get("hit"):
                return 0
    for dx in range(-78,79,2):
        hit = env.sq.raycast_closest((x+dx*.001,y-.055,z-.039),(0.,1.,0.),.110)
        if hit and hit.get("hit"):
            return 0
    return 1


def extra_state(env):
    k = int(env.world.current_time_step_index)
    table = getattr(env,"_pcb_samples",{})
    load = [0.,0.,0.]
    ordinary = edge = hazard = 0.
    shared = 0
    for step in range(k-7,k+1):
        if step not in table:
            continue
        f = table[step][2]
        total = sum(f[:3])
        if total>=.65*9.81*env.spec["mass_kg"] and min(f[:3])>=.10*total:
            shared += 1
        for i in range(3):
            load[i] += f[i]/8.
        ordinary += f[3]/8.
        hazard = max(hazard, f[4])
        edge += f[5]/8.
    for step in list(table):
        if step<=k-8:
            del table[step]
    p = env.parts["board"].get_world_pose()[0]
    # Sample the clearance sensor only in the receiving area.
    near = math.dist(p,env.spec["receiver"])<.03
    return dict(load0_N=load[0],load1_N=load[1],load2_N=load[2],shared_steps=shared,
                ordinary_N=ordinary, hazard_N=hazard, edge_N=edge,
                bay_clear=clear_bay(env) if near else -1,
                either_attached=int(bool(env.attached or env.other("attached"))))
