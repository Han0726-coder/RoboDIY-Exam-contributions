"""Four independent sliding eyes and a loose pin.
The cell, bench and lighting adapt RoboDIY Exam's pull-bushing-with-two-arms, CC BY 4.0.
"""
import math
import numpy as np
from robodiy_sim import author as S

TASK_ID = "align-and-insert-pin"
TITLE = "Align four eyes and insert the pin"
GOAL = "Line up the four colored eyes and pass the pin through them and both fixed guides."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.15, .89, 1.42), (.38, 0., .88), 36.)
PIP_OFF = (.14, .15, .105)
PIP_FOCAL = 39.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
INTRO_LINE = "Cross-pin assembly on a fitting bench"
FOOTER = "Four vertical slides · Loose pin · Two fixed guides"
EYES = ("blue", "orange", "violet", "lime")
PARTS = {k: ROOT + "/Moving/" + k for k in ("pin", *EYES)}
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Slides/" + k for k in EYES]


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    def sample(lo, hi):
        return round(float(rng.uniform(lo, hi)), 6)
    cx, cy = sample(.460, .494), sample(-.047, -.018)
    z = BT + sample(.114, .122)
    pitch = sample(.039, .042)
    # Even at the common bore height, alternating lands do not share one support plane.
    levels = np.empty(4)
    levels[::2] = rng.permutation([.048, .056])
    levels[1::2] = rng.permutation([.067, .075])
    if rng.integers(2):
        levels = levels[::-1]
    lifts = rng.permutation([.017, .024, .032, .039])
    eyes = []
    for i, name in enumerate(EYES):
        x = round(cx + (i-1.5)*pitch, 6)
        rise = round(float(lifts[i]) + sample(-.0015, .0015), 6)
        offset = round(z - BT - float(levels[i]) + sample(-.001, .001), 6)
        eyes.append(dict(name=name, x=x, start_z=z-rise, sole_offset=offset,
                         max_up=rise+.006))
    radius = sample(.0056, .0063)
    pin_length = sample(.213, .217)
    start = [cx-.113-pin_length, cy, z+.0003]
    return dict(task=TASK_ID, seed=int(seed), units="m", worktop_z=BT,
        robot_base=[0., -.32, BT+.012],
        arms={a: dict(base=[0., y, BT+.012], station_key=t) for a, y, t in
              [("right", -.32, "station"), ("left", .32, "station_left")]},
        station=dict(center_xy=[-.05, -.92], top_z=BT+.30, opening=[.25,.25], depth=.27),
        station_left=dict(center_xy=[-.05, .92], top_z=BT+.30, opening=[.25,.25], depth=.27),
        clear_top_z=BT+.24, origin=[cx, cy, z], eyes=eyes,
        bore_radius=.010, rim_outer=.016, rim_depth=.016, sides=12,
        guide_x=[cx-.091, cx+.091], pitch=pitch, sole_y=.036,
        foot_size=[.020,.014,.008], pin_radius=radius, pin_length=pin_length,
        head_size=[.036,.026,.039], pin_start=start,
        slide_mass_kg=[sample(.047, .112) for _ in EYES], hidden=["slide_mass_kg"])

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


# ------------------------------------------------------------------------------------------------ runtime hooks
def ring(A, path, pos, s, mat, phys):
    """A genuinely open dodecagonal bore, one convex trapezoid per wall."""
    count = s["sides"]
    half = s["rim_depth"] / 2
    for i in range(count):
        points = []
        for dx in (-half, half):
            for radius in (s["bore_radius"], s["rim_outer"]):
                for sign in (-1, 1):
                    angle = (2*i+sign) * math.pi/count
                    r = radius / math.cos(math.pi/count)
                    points.append((pos[0]+dx, pos[1]+r*math.cos(angle), pos[2]+r*math.sin(angle)))
        segment = A.hull(path + f"/Facet{i}", points, mat)
        A.make_collider(segment, phys, .00015)


def add_task(A, spec):
    cx, cy, z = spec["origin"]
    depth = spec["rim_depth"]
    x0, x1 = spec["guide_x"]
    fixture = ROOT + "/Fixture"
    dark = A.mat("Gunmetal", (.12,.16,.22), .34, .6)
    steel = A.mat("SteelPin", (.74,.78,.82), .24, .78)
    yellow = A.mat("AmberGrip", (1.,.55,.04), .42)
    green = A.mat("Guide", (.03,.55,.30), .35, .35)
    pm = A.pmat("Bush", .19, .14)
    grip = A.pmat("Grip", .68, .54)
    def box(path, pos, size, mat, phys=pm):
        A.box(path, pos, size, mat, .00035)
        A.collider_box(path+"Col", pos, size, phys, .00015)
    # A feeding shelf under the shaft supports the full pin. The head is flat underneath.
    tip_start = spec["pin_start"][0] + spec["pin_length"]
    a, b = spec["pin_start"][0]-.044, x0-depth/2-.001
    shelf_z = z - spec["pin_radius"]
    box(fixture+"/Shelf", ((a+b)/2,cy,shelf_z-.006), (b-a,.061,.012), dark)
    height = shelf_z-.012-BT
    for i, x in enumerate((a+.017,b-.017)):
        box(fixture+f"/Post{i}", (x,cy,BT+height/2), (.020,.045,height), dark)
    for i, x in enumerate((x0,x1)):
        g = fixture + f"/Guide{i}"
        ring(A, g, (x,cy,z), spec, green, pm)
        ht = z-spec["rim_outer"]-BT
        box(g+"/Stand", (x,cy,BT+ht/2), (depth,.029,ht), dark)
    # The dividers leave four separate open fronts. There is a vertical slot for each eye.
    width = x1-x0-depth
    box(fixture+"/Back", (cx,cy-.021,BT+.068), (width,.006,.136), dark)
    for i in range(5):
        x = cx+max(-.079,min(.079,(i-2)*spec["pitch"]))
        box(fixture+f"/Rib{i}", (x,cy+.033,BT+.045), (.005,.102,.090), dark)
    colors = [(.05,.33,.95),(.96,.23,.04),(.62,.16,.88),(.58,.84,.03)]
    for i, e in enumerate(spec["eyes"]):
        path = PARTS[e["name"]]
        mat = A.mat("Eye"+e["name"], colors[i], .39, .18)
        S.rigid(A, path, [e["x"],cy,e["start_z"]], 0., spec["slide_mass_kg"][i])
        ring(A, path, (0.,0.,0.), spec, mat, pm)
        y = spec["sole_y"]
        off = e["sole_offset"]
        start, end = spec["rim_outer"], y+.005
        box(path+"/Bridge", (0,(start+end)/2,0), (.016,end-start,.008), mat)
        h = off-.004-spec["foot_size"][2]
        box(path+"/Shank", (0,y,-.004-h/2), (.014,.010,h), mat)
        box(path+"/Foot", (0,y,-off+spec["foot_size"][2]/2), spec["foot_size"], mat)
    path = PARTS["pin"]
    r, length = spec["pin_radius"], spec["pin_length"]
    S.rigid(A, path, spec["pin_start"], 0., .098)
    shaft = A.prism(path+"/Shaft", (length/2,0.,0.), r, length, steel, 32, axis="X")
    A.make_collider(shaft, pm, .00015)
    lx, _, lz = spec["head_size"]
    box(path+"/Head", (-lx/2,0,lz/2-r), spec["head_size"], yellow, grip)
    return dict(moving=list(PARTS), shelf=[a,b], tip_start=tip_start)


def post_build(H, spec):
    from robodiy_sim import bimanual
    from pxr import Gf, Sdf, UsdPhysics, PhysxSchema
    info = dict(bimanual.add_second_arm(H, spec, None))
    for path, e in zip(DECLARED_JOINTS, spec["eyes"]):
        j = UsdPhysics.PrismaticJoint.Define(H["stage"], path)
        j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[e["name"]])])
        j.CreateLocalPos0Attr(Gf.Vec3f(e["x"], spec["origin"][1], e["start_z"]))
        j.CreateLocalPos1Attr(Gf.Vec3f(0.,0.,0.))
        j.CreateAxisAttr("Z")
        j.CreateLowerLimitAttr(0.)
        j.CreateUpperLimitAttr(e["max_up"])
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    return info


def name_of(path):
    if "/Fixture/" in path:
        return "fixture"
    if "/Bench/" in path:
        return "bench"
    return None


def extra_state(env):
    return {}


def privileged_observation(env):
    s = env.spec
    items = {}
    for name in PARTS:
        state = env.part_state(name)
        items[name] = dict(pos=list(state["pos"]), quat_wxyz=list(state["quat_wxyz"]))
    r, length = s["pin_radius"], s["pin_length"]
    lx, ly, lz = s["head_size"]
    items["pin"].update(size=[length+lx,ly,lz], head_size=s["head_size"],
                        head_offset=[-lx/2,0,lz/2-r],shaft_radius=r, shaft_length=length)
    for e in s["eyes"]:
        items[e["name"]].update(sole_offset=[0,s["sole_y"],-e["sole_offset"]],
            foot_size=s["foot_size"], bore_apothem=s["bore_radius"],
            size=[s["foot_size"][0], .043+s["rim_outer"],
                  e["sole_offset"]+s["rim_outer"]])
    fx = {k:s[k] for k in ("origin","guide_x","eyes","pitch","bore_radius","rim_outer",
            "rim_depth","sides","arms","station","station_left","worktop_z","robot_base")}
    fx.update(rib_size=[.005,.102,.090], rib_offsets_x=[-.079,-s["pitch"],0.,s["pitch"],.079],
              rib_offset_y=.033, back_offset_y=-.021, back_thickness=.006, back_height=.136,
              shelf_x=[s["pin_start"][0]-.044, s["guide_x"][0]-s["rim_depth"]/2-.001],
              shelf_width=.061, shelf_z=s["origin"][2]-r)
    return dict(objects=items, fixtures=fx)


def public_inventory(open_set=True):
    return [dict(id="T00", name="stock fingers", kind="parallel_jaw", notes="0 to 80 mm, both arms")]


def CAMERAS(spec):
    return dict(overview=MAIN_CAM,
                pin=((.58,-.12,1.55),(.34,-.035,.89),32.),
                fronts=((.48,.46,.912),(.48,-.032,.865),35.),
                eyes=((.14,.095,1.043),(.457,-.030,.903),28.),
                exit=((.84,-.026,.957),(.47,-.032,.916),32.),
                top=((.46,.01,1.46),(.46,-.023,.85),35.))
