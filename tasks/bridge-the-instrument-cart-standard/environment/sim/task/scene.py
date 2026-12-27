"""Precision sled on two interrupted rails. The bay adapts RoboDIY Exam's
pull-bushing-with-two-arms and the radial module bench under CC BY 4.0."""
import math
import numpy as np
from robodiy_sim import author as S

TASK_ID = "bridge-the-instrument-cart"
FIXED_CONFIG_ID = "cart-bridge-r01"
TITLE = "Bridge the instrument cart"
GOAL = "Bridge the two broken rails and move the instrument cart across to the green receiving tracks without lifting it off its runners."
LEVEL = "hard"
TOOL_NAMES = {"T00":"stock fingers"}
ROOT = S.ROOT
BT = .80
Q0 = [0.,-.45,0.,-2.25,0.,1.85,.785,.03,.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
FAST_CONTACTS = True
IK_SMOOTH = True
MAIN_CAM = ((.72,-.82,1.54),(.414,0.,.925),32.)
PIP_OFF = (.02,-.47,.103)
PIP_FOCAL = 34.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
INTRO_LINE = "Cross the interrupted instrument rails"
FOOTER = "Two rails · Free gravity-loaded instrument cart"
PARTS = {"cart":ROOT+"/InstrumentCart"}
SEALABLE = {"cart":False}
DECLARED_JOINTS = []


def make_spec(seed,variant=None):
    rng = np.random.default_rng(int(seed))
    def draw(a,b):
        return round(float(rng.uniform(a,b)),6)
    origin = [draw(.403,.427),draw(-.010,.010),BT]
    gauge = draw(.039,.042)
    heights = rng.permutation([draw(.006,.009),draw(.013,.016)])
    lips = rng.permutation([draw(.072,.075),draw(.079,.082)])
    arrivals = rng.permutation([draw(.072,.075),draw(.079,.082)])
    rails = [dict(name=k,y=sgn*gauge,start_end=-float(lips[i]),finish_start=float(arrivals[i]),
                  start_z=.112,finish_z=round(.112+float(heights[i]),6),width=.030)
             for i,(k,sgn) in enumerate((("near",-1),("far",1)))]
    return dict(task=TASK_ID,config=FIXED_CONFIG_ID,seed=int(seed),units="m",origin=origin,worktop_z=BT,
                rail_pair=rails,cart_xyz=[round(origin[0]-.152,6),origin[1],BT+.14815],
                half_gauge=gauge,half_wheelbase=.033,shoe_width=.016,heel=.008,toe=.017,
                toe_rise=.004,bottom=-.036,rail_end=.214,side_guide=.007,guard_half_slot=.029,
                guard_z=[.176,.192],guard_length=.100,guard_outer=.060,
                robot_base=[0.,-.32,BT+.012],clear_top_z=BT+.235,
                arms={a:dict(base=[0.,y,BT+.012],station_key=k) for a,y,k in
                      [("right",-.32,"station"),("left",.32,"station_left")]},
                station=dict(center_xy=[-.05,-.92],top_z=BT+.30,opening=[.25,.25],depth=.27),
                station_left=dict(center_xy=[-.05,.92],top_z=BT+.30,opening=[.46,.29],depth=.30),
                skid_friction=draw(.052,.081),hidden=["skid_friction"])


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


def box(name,lo,hi,finish):
    return dict(name=name,center=[(a+b)/2 for a,b in zip(lo,hi)],
                size=[b-a for a,b in zip(lo,hi)],finish=finish)


def blocks(s):
    # Positions in the track frame. The central obstruction rises above both running surfaces.
    yield box("Interlock",(-.018,-.014,0.),(.018,.014,.130),"hazard")
    for j,x in enumerate((-.046,.046)):
        yield box(f"Pier{j}",(x-.009,-.058,0.),(x+.009,.058,.096),"pier")
    for i,r in enumerate(s["rail_pair"]):
        y = r["y"]
        side = 1 if y>0. else -1
        end = s["rail_end"]
        for k,lo,hi,h,color in (("Start",-end,r["start_end"],r["start_z"],"start"),
                                 ("Finish",r["finish_start"],end,r["finish_z"],"finish")):
            a = r["width"]/2
            yield box(f"{k}{i}",(lo,y-a,0.),(hi,y+a,h),color)
            gy = y+side*(a+.002)
            yield box(f"Fence{k}{i}",(lo,gy-.002,0.),(hi,gy+.002,h+s["side_guide"]),"rim")
        for j,sgn in enumerate((-1,1)):
            x = sgn*(end+.006)
            cap = s["guard_z"][j]
            low = s["guard_half_slot"] if side>0 else -s["guard_outer"]
            yield box(f"Post{i}_{j}",(x-.006,low,0.),(x+.006,low+s["guard_outer"]-s["guard_half_slot"],cap),"rim")


def canopies(s):
    u,v=s["guard_z"]
    d=s["guard_length"]
    e=s["rail_end"]+.012
    for i,sign in enumerate((-1.,1.)):
        for j,(x0,x1,z0,z1) in enumerate(((-e,-d,u,u),(-d,d,u,v),(d,e,v,v))):
            yield dict(name=f"Pane{i}_{j}",points=[
                [x,sign*y,z+offset] for x,z in ((x0,z0),(x1,z1))
                for y in (s["guard_half_slot"],s["guard_outer"]) for offset in (0.,.005)])


def chassis(s):
    h=s["half_gauge"]
    yield box("Cabin",(-.046,-h-.008,.002),(.046,h+.008,.016),"ivory")
    yield box("Drive",(-.038,-.007,.016),(-.016,.007,.066),"orange")
    for i,y in enumerate((-h,h)):
        for j,x in enumerate((-s["half_wheelbase"],s["half_wheelbase"])):
            yield box(f"Stand{i}_{j}",(x-.008,y-.007,-.026),(x+.008,y+.007,.002),"metal")


def runners(s):
    a,b,w = s["toe"],s["heel"],s["shoe_width"]/2
    z=s["bottom"]
    profile=((-a,z+s["toe_rise"]),(-b,z),(b,z),(a,z+s["toe_rise"]),(-a,-.026),(a,-.026))
    for i,y in enumerate((-s["half_gauge"],s["half_gauge"])):
        for j,x in enumerate((-s["half_wheelbase"],s["half_wheelbase"])):
            yield dict(name=f"Skid{i}_{j}",points=[[x+dx,y+dy,h] for dx,h in profile for dy in (-w,w)])


def add_task(A,spec):
    colors={"hazard":(.98,.107,.018),"pier":(.17,.23,.31),"start":(.15,.44,.71),
            "finish":(.045,.65,.29),"rim":(.09,.12,.16),"ivory":(.91,.86,.65),
            "metal":(.26,.32,.41),"orange":(1.,.31,.023),"runner":(.98,.65,.075)}
    mats={k:A.mat("Track_"+k,c,.46,.19) for k,c in colors.items()}
    clear=A.mat("TransparentShield",(.48,.83,.96),.16,.04,opacity=.23)
    fixed=A.pmat("Track",.41,.33)
    mu=spec["skid_friction"]
    feet=A.pmat("PolishedShoe",mu,.84*mu,"min")
    frame=ROOT+"/Track"
    A.xform(frame,spec["origin"])
    def cuboid(parent,b):
        path=parent+"/"+b["name"]
        A.box(path,b["center"],b["size"],mats[b["finish"]],.00035)
        A.collider_box(path+"Col",b["center"],b["size"],fixed,.0002)
    for block in blocks(spec):
        cuboid(frame,block)
    for panel in canopies(spec):
        prim=A.hull(frame+"/"+panel["name"],panel["points"],clear)
        A.make_collider(prim,fixed,.0002)
    root=PARTS["cart"]
    S.rigid(A,root,spec["cart_xyz"],0.,.44)
    for b in chassis(spec):
        cuboid(root,b)
    for shoe in runners(spec):
        prim=A.hull(root+"/"+shoe["name"],shoe["points"],mats["runner"])
        A.make_collider(prim,feet,.0002)
    # A flush graphic on the instrument housing follows the cart in the overhead view.
    A.box(root+"/Display",(.009,0.,.01605),(.028,.029,.0001),mats["rim"],0.)
    for i in range(3):
        A.box(root+f"/Bar{i}",(.009,(i-1)*.006,.01616),(.011+i*.004,.003,.0001),mats["finish"],0.)
    return {"cart":root,"frame":frame}


def post_build(H,spec):
    from robodiy_sim import bimanual
    return dict(bimanual.add_second_arm(H,spec,None))


def name_of(path):
    if "/Track/" in path:
        segment=path.rsplit("/",1)[-1]
        if segment.startswith("Start"): return "blue"
        if segment.startswith("Finish"): return "green"
        if segment.startswith("Pane"): return "shield"
        return "frame"
    if "/Bench/" in path: return "bench"
    return None


def privileged_observation(env):
    s=env.spec
    v=env.part_state("cart")
    cart=dict(pos=v["pos"],quat_wxyz=v["quat_wxyz"],size=[.100,2*s["half_gauge"]+.016,.102],
              boxes_local=list(chassis(s)),runners_local=list(runners(s)))
    for k in ("half_wheelbase","half_gauge","shoe_width","heel","toe","toe_rise","bottom"):
        cart[k]=s[k]
    fx={k:s[k] for k in ("origin","rail_pair","rail_end","side_guide","guard_half_slot","guard_outer",
                          "guard_z","guard_length","arms","worktop_z","station","station_left","robot_base")}
    fx.update(blocks_in_track_frame=list(blocks(s)),panes_in_track_frame=list(canopies(s)))
    return {"objects":{"cart":cart},"fixtures":fx}


def public_inventory(open_set=True):
    return [dict(id="T00",name="stock fingers",kind="parallel_jaw",notes="0 to 80 mm opening, both arms")]


def CAMERAS(spec):
    return dict(overview=MAIN_CAM,
                plan=((.415,.0001,1.63),(.415,0.,.90),28.),
                near=((.415,-.505,.927),(.415,0.,.922),34.),
                far=((.415,.505,.927),(.415,0.,.922),34.),
                opening=((.479,.483,1.224),(.415,0.,.9),31.),
                destination=((.655,-.239,1.395),(.52,0.,.935),30.))


def pip_focus(env):
    return env.part_state("cart")["pos"]


def _frame(obj):
    p,q=obj.get_world_pose()
    w,x,y,z=map(float,q)
    k=2./(w*w+x*x+y*y+z*z)
    R=np.array([[1-k*(y*y+z*z),k*(x*y-w*z),k*(x*z+w*y)],
                [k*(x*y+w*z),1-k*(x*x+z*z),k*(y*z-w*x)],
                [k*(x*z-w*y),k*(y*z+w*x),1-k*(x*x+y*y)]])
    return np.asarray(p,dtype=float).copy(),R


def _support_frame(env,side,step):
    cache=env._support_cache
    if side not in cache or cache[side][0]!=step:
        arm=env.robot if env.arm==side else env.arms[side]["robot"]
        p,R=_frame(arm.end_effector)
        jaws=np.asarray(arm.get_joint_positions(),dtype=float)[7:9].copy()
        # observe().arms exposes jaw opening only for a finger mount, including a closed pair.
        # A rigid flange or suction mount stays fixed even if the bare finger joints move.
        articulated=env.arm_state(side)["jaw_opening_m"] is not None
        cache[side]=(step,(p,R,jaws,articulated))
    return cache[side][1]


def _drift(start,end,point,on_finger):
    # Reconstruct the position of the SAME patch, allowing new patches to enter contact.
    p,R,q,_=start
    p1,R1,q1,_=end
    local=R.T@(point-p)
    if on_finger:
        if local[1]>=0.:
            local[1]+=q1[0]-q[0]
        else:
            local[1]-=q1[1]-q[1]
    return float(np.linalg.norm(p1+R1@local-point))


def _history(env):
    if not hasattr(env,"_support_cache"):
        env._support_cache={}
        env._first_support={}
        env._max_drift=0.
        env._bridge_bands={side:[0,0] for side in ("left","right")}
        env._loaded=[0,0]
        env._green=[0,0]


def on_contact_wants(n0,n1):
    return "cart" in (n0,n1)


def on_contact(env,n0,n1,points,friction=()):
    if not on_contact_wants(n0,n1):
        return
    other=n1 if n0=="cart" else n0
    hand=other.startswith(("tool:","robot:"))
    if not hand and other not in ("blue","green"):
        return
    _history(env)
    step=int(env.world.current_time_step_index)
    if getattr(env,"_cart_step",None)!=step:
        env._cart_step=step
        env._cart_pose=_frame(env.parts["cart"])
    p,R=env._cart_pose
    s=env.spec
    for world,impulse in points:
        # The recorder sorts the two names, not the direction of the reported impulse.
        # Use an actual point on a sloping or flat sole and a nonzero local normal component.
        point=np.asarray(world,dtype=float)
        dx,dy,dz=R.T@(point-p)
        i=int(dy>0.)
        rail=s["rail_pair"][i]
        a=abs(abs(dx)-s["half_wheelbase"])
        if abs(dy-rail["y"])>s["shoe_width"]/2+.001 or a>s["toe"]+.001:
            continue
        sole=s["bottom"]+max(0.,a-s["heel"])*s["toe_rise"]/(s["toe"]-s["heel"])
        if abs(dz-sole)>.0015 or abs(float(R[:,2]@impulse))==0.:
            continue
        x=point[0]-s["origin"][0]
        if abs(point[1]-s["origin"][1]-rail["y"])>rail["width"]/2:
            continue
        if hand:
            t=(x-rail["start_end"])/(rail["finish_start"]-rail["start_end"])
            if t<0. or t>1.:
                continue
            side="left" if other.startswith(("robot:L.","tool:L.")) else "right"
            frame=_support_frame(env,side,step)
            finger=other.startswith("tool:") and frame[3]
            saved,first,from_finger=env._first_support.setdefault(side,(frame,point.copy(),finger))
            env._max_drift=max(env._max_drift,_drift(saved,frame,first,from_finger),
                                _drift(frame,saved,point,finger))
            env._bridge_bands[side][i]|=1<<min(2,int(3*t))
        if other=="green":
            env._green[i]+=1
        env._loaded[i]+=1


def extra_state(env):
    _history(env)
    return dict(near_loads=env._loaded[0],far_loads=env._loaded[1],
                near_green=env._green[0],far_green=env._green[1],
                near_left=env._bridge_bands["left"][0],near_right=env._bridge_bands["right"][0],
                far_left=env._bridge_bands["left"][1],far_right=env._bridge_bands["right"][1],
                support_drift_m=env._max_drift,
                attached_count=int(bool(env.attached))+int(bool(env.other("attached"))))
