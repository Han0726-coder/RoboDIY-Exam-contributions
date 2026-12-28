"""Gravity-fed sample sorter. The bay and arm layout adapt RoboDIY Exam's
pull-bushing-with-two-arms and align-and-insert-pin under CC BY 4.0.
"""
import numpy as np
from robodiy_sim import author as S

TASK_ID = "route-six-sample-balls"
FIXED_CONFIG_ID = "gravity-six-r04"
TITLE = "Route six sample balls"
GOAL = "Send all six sample balls into the wells of their own colors in one gravity-fed batch."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((.425,-.84,1.46), (.43,0.,.93), 36.)
PIP_OFF = (.095,-.27,.13)
PIP_FOCAL = 26.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True
INTRO_LINE = "Three independently gated sample feeders"
FOOTER = "Six samples · Two banks of receiving wells"
COLORS = {"red": (.90,.022,.025), "blue": (.035,.16,.94), "amber": (1.,.55,.008),
          "green": (.025,.62,.12), "violet": (.57,.04,.82), "white": (.94,.94,.91)}
GATES = ("gate0", "gate1", "gate2")
PARTS = {n: ROOT+"/Moving/"+n for n in (*COLORS,*GATES)}
SEALABLE = {n: False for n in PARTS}
DECLARED_JOINTS = [ROOT+f"/Carriage/Draw{i}" for i in range(3)]


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    def sample(lo, hi):
        return round(float(rng.uniform(lo, hi)), 6)
    cx, cy = sample(.405,.443), sample(-.013,.013)
    p = sample(.032,.0335)
    colors = list(COLORS)
    rng.shuffle(colors)
    starts, wells = [], []
    # Each rigid plate supports both samples of one pair. The middle pair
    # lands in one bank and the two outer pairs in the opposing bank.
    outer = int(rng.choice([-1,1]))
    for j in range(3):
        bank = outer if j!=1 else -outer
        longer = int(rng.choice([-1,1]))
        middle = cx+(j-1)*2*p
        for side in (-1,1):
            name = colors[len(starts)]
            reach = (.060 if side==longer else .040) + sample(-.002,.002)
            starts.append(dict(name=name, xyz=[round(middle+side*p/2,7), cy, BT+.28315]))
            wells.append(dict(color=name, center_xy=[round(middle-side*.0225,7),round(cy+bank*reach,7)]))
    wells.sort(key=lambda q: tuple(q["center_xy"]))
    # Keep the receiving geometry independent of the three cassette lengths.
    # The middle cassette projects either the most or the least.
    depths = [.086, .132, .178]
    middle = depths.pop(int(rng.choice([0,2])))
    rng.shuffle(depths)
    depths.insert(1,middle)
    gates = []
    for i,depth in enumerate(depths):
        gates.append(dict(name=GATES[i], start=[round(cx+2*(i-1)*p,7),cy,BT+.2715],
                          samples=[b["name"] for b in starts[2*i:2*i+2]],
                          grip_offset=[0.,-round(depth+sample(-.003,.003),6),.0145]))
    return dict(task=TASK_ID, config=FIXED_CONFIG_ID, seed=int(seed), units="m", worktop_z=BT,
        robot_base=[0.,-.32,BT+.012],
        arms={a:dict(base=[0.,y,BT+.012],station_key=t) for a,y,t in
              [("right",-.32,"station"),("left",.32,"station_left")]},
        station=dict(center_xy=[-.05,-.92], top_z=BT+.30, opening=[.35,.25], depth=.27),
        station_left=dict(center_xy=[-.05,.92], top_z=BT+.30, opening=[.35,.25], depth=.27),
        clear_top_z=BT+.31, origin=[cx,cy,BT], pitch=p, balls=starts, radius=.009, wells=wells,
        well_opening=[.038,.036], wall=.0025, floor_z=BT+.006, rim_z=BT+.042,
        gates=gates, gate_size=[.061,.028,.005], grip_size=[.028,.012,.034],
        gate_axis=[0.,-1.,0.], travel=.034, aperture=.0195, outlet_z=BT+.203,
        gate_damping_per_s=[sample(7.,15.) for _ in gates], ball_friction=[sample(.14,.26) for _ in starts],
        hidden=["gate_damping_per_s","ball_friction"])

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



def fixture_boxes(spec):
    """Static shapes, in world coordinates. The upper and lower blocks straddle a through slot."""
    cx, cy, z = spec["origin"]
    def rect(key, x, y, lo, hi, w, d, finish):
        return dict(name=key, center=[cx+x,cy+y,z+(lo+hi)/2], size=[w,d,hi-lo], finish=finish)
    for j, side in enumerate((-1,1)):
        yield rect(f"Column{j}", side*.119,0,0,.299,.014,.050,"iron")
        yield rect(f"Brace{j}",side*.119,.046,0,.012,.014,.042,"iron")
    yield rect("CrossTie",0,-.017,.1125,.1155,.224,.003,"iron")
    # Close the back of the slide pockets. The orange tabs and links remain accessible.
    yield rect("RearStop",0,.019, .265,.294,.224,.006,"iron")
    half = spec["aperture"]/2
    centers = [p["xyz"][0]-cx for p in spec["balls"]]
    for side in (-1,1):
        y = side*(half+.003)
        label = "Near" if side < 0 else "Far"
        for k,lo,hi in [("Mouth",.275,.295),("Exit",spec["outlet_z"]-z,.268)]:
            yield rect(label+k,0,y,lo,hi,.224,.006,"steel")
        yield rect(label+"Lip",0,side*(.007+half+.006)/2,.295,.299,.224,half+.006-.007,"iron")
    for j,(a,b) in enumerate(zip([-.112]+[x+half for x in centers],
                                  [x-half for x in centers]+[.112])):
        for k,lo,hi in [("Top",.275,.295),("Bottom",spec["outlet_z"]-z,.268)]:
            yield rect(k+str(j),(a+b)/2,0,lo,hi,b-a,2*half,"steel")
    for i,q in enumerate(spec["wells"]):
        x,y = q["center_xy"][0]-cx,q["center_xy"][1]-cy
        width,depth = spec["well_opening"]
        w = spec["wall"]
        color = q["color"]
        h0,h1 = spec["floor_z"]-z,spec["rim_z"]-z
        yield rect("Floor"+str(i),x,y,0,h0,width+2*w,depth+2*w,color)
        for j,s in enumerate((-1,1)):
            yield rect(f"End{i}_{j}",x,y+s*(depth+w)/2,h0,h1,width+2*w,w,color)
            yield rect(f"Side{i}_{j}",x+s*(width+w)/2,y,h0,h1,w,depth,color)


def paint_marks(spec):
    """Front paint repeats the loaded colors for the audience looking across the slot."""
    for i,ball in enumerate(spec["balls"]):
        x,y,_ = ball["xyz"]
        yield dict(name=f"Mark{i}",center=[x,y-spec["aperture"]/2-.0061,BT+.285],
                   size=[.020,.0002,.014],finish=ball["name"])


def gate_boxes(spec, gate):
    a = -spec["gate_size"][1]/2
    b = gate["grip_offset"][1]+spec["grip_size"][1]/2
    return [dict(name="Blade",center=[0.,0.,0.],size=spec["gate_size"],finish="bronze"),
            dict(name="Link",center=[0.,(a+b)/2,0.],size=[.014,a-b,.005],finish="bronze"),
            dict(name="Handle",center=gate["grip_offset"],size=spec["grip_size"],finish="orange")]


def add_task(A, spec):
    from pxr import UsdGeom, UsdShade, PhysxSchema
    colors = dict(COLORS, steel=(.46,.55,.62),iron=(.095,.145,.19),bronze=(.58,.30,.13),orange=(1.,.18,.016))
    mats = {k:A.mat("Feed_"+k,v,.35,.56 if k in ("bronze","steel","iron") else .04) for k,v in colors.items()}
    slide = A.pmat("Rail",.055,.04,"min")
    catch = A.pmat("Catch",.57,.43)
    handle = A.pmat("Grip",.65,.5)
    def block(parent, b, pm):
        path = parent+"/"+b["name"]
        A.box(path,b["center"],b["size"],mats[b["finish"]],.00025)
        A.collider_box(path+"Col",b["center"],b["size"],pm,.00015)
    for b in fixture_boxes(spec):
        block(ROOT+"/Fixture",b,catch if b["finish"] in COLORS else slide)
    for b in paint_marks(spec):
        A.box(ROOT+"/Fixture/"+b["name"],b["center"],b["size"],mats[b["finish"]],.00004)
    for gate,damping in zip(spec["gates"],spec["gate_damping_per_s"]):
        path = PARTS[gate["name"]]
        prim = S.rigid(A,path,gate["start"],0.,.105)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateLinearDampingAttr(damping)
        for b in gate_boxes(spec,gate):
            block(path,b,handle if b["name"]=="Handle" else slide)
    for item,mu in zip(spec["balls"],spec["ball_friction"]):
        n = item["name"]
        prim = S.rigid(A,PARTS[n],item["xyz"],0.,.008)
        # Contact is an analytic sphere. Rolling resistance is represented by rotational drag.
        body = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        body.CreateAngularDampingAttr(9.)
        g = UsdGeom.Sphere.Define(A.stage,PARTS[n]+"/Sample")
        g.CreateRadiusAttr(spec["radius"])
        UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(mats[n])
        A.make_collider(g.GetPrim(),A.pmat("Shell_"+n,mu,mu*.85,"min"),.00015)
    return dict(parts=list(PARTS),wells=len(spec["wells"]))


def post_build(H, spec):
    from robodiy_sim import bimanual
    from pxr import Gf, Sdf, UsdPhysics, PhysxSchema
    info = dict(bimanual.add_second_arm(H,spec,None))
    for gate,path in zip(spec["gates"],DECLARED_JOINTS):
        j = UsdPhysics.PrismaticJoint.Define(H["stage"],path)
        j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[gate["name"]])])
        j.CreateLocalPos0Attr(Gf.Vec3f(*gate["start"]))
        j.CreateLocalPos1Attr(Gf.Vec3f(0.,0.,0.))
        j.CreateAxisAttr("Y")
        j.CreateLowerLimitAttr(-spec["travel"])
        j.CreateUpperLimitAttr(0.)
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    return info


def name_of(path):
    if "/Fixture/" in path:
        return "rack"
    if "/Bench/" in path:
        return "bench"
    return None


def extra_state(env):
    return {"attached_count": int(bool(env.attached))+int(bool(env.other("attached")))}


def privileged_observation(env):
    s = env.spec
    objects = {}
    for name in PARTS:
        p = env.part_state(name)
        size = s["gate_size"] if name in GATES else [2*s["radius"]]*3
        objects[name] = dict(pos=list(p["pos"]),quat_wxyz=list(p["quat_wxyz"]),size=size)
    for gate in s["gates"]:
        objects[gate["name"]]["boxes_local"] = gate_boxes(s,gate)
    fx = {k:s[k] for k in ("origin","pitch","balls","radius","wells","well_opening","wall",
          "gates","gate_size","grip_size","gate_axis","travel","aperture",
          "rim_z","floor_z","outlet_z","arms","station","station_left","worktop_z","robot_base")}
    fx["fixed_boxes"] = list(fixture_boxes(s))
    return dict(objects=objects,fixtures=fx)


def public_inventory(open_set=True):
    return [dict(id="T00",name="stock fingers",kind="parallel_jaw",notes="0 to 80 mm, both arms")]


def CAMERAS(spec):
    return dict(overview=MAIN_CAM,
                handles=((.422,-.129,1.57),(.422,-.130,1.09),30.),
                feed=((.422,-.006,1.52),(.422,0.,1.08),31.),
                near_bank=((.427,-.356,1.068),(.427,-.045,.835),28.),
                far_bank=((.427,.356,1.068),(.427,.045,.835),28.),
                rail=((.458,-.48,1.38),(.422,-.061,.99),32.),
                gap=((.467,-.432,.972),(.42,0.,.92),31.))
