"""Coffee grinder with a removable bayonet hopper, threaded adjuster and keyed burr seat."""
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "service-the-coffee-grinder"
TITLE = "Coffee grinder service: hopper, adjusting ring and burr"
GOAL = "Replace the worn upper burr, remove the pebble, and return the grinder to service."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = 0.8
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.02,-.36,1.75),(.395,-.005,.885),29.)
PIP_OFF = (.16,-.16,.16)
PIP_FOCAL = 38.
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True
COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1 = -.34,1.08,-.45,.78
PARTS = {k: ROOT + "/" + k.capitalize() for k in ("lid","hopper","ring","pebble","worn","new","lock_pin")}
SEALABLE = {k: k == "lid" for k in PARTS}
MECH = ROOT + "/Mech/"
DECLARED_JOINTS = [MECH+name for name in ("hopperSeat","ringSeat","ringThread","CoffeeResidue","PinSlide","RingLock")]
FOOTER = "The guided adjuster locks when its spring pin rises. Coffee residue resists extraction of the worn burr."
INTRO_LINE = "Service the burr and clear the stone from the throat."
HOPPER, RING, BURR, STONE = BT+.145, BT+.110, BT+.096, BT+.038
LID = HOPPER + .070
PIN_BASE, PIN_RADIUS, PIN_TRAVEL, PIN_RELEASE = BT+.152, .064, .007, .0025
TRAVEL = {"hopper":40., "ring":540.}

DIMENSIONS_M = {"lock_pin":{"cap_diameter":.012,"cap_thickness":.002},
    "lid":{"diameter":.095,"thickness":.0035,"sticker_diameter":.028},
    "hopper":{"diameter":.110,"inner_diameter":.100,"height":.075,
              "dog_spacing_x":.024,"dog_spacing_y":.088,"dog_height_z":.048},
    "ring":{"diameter":.070,"thickness":.010,"pin_hole_diameter":.009,
            "pin_hole_pitch":.044,"port_diameter":.0134},
    "worn":{"diameter":.060,"bore":.034,"thickness":.008},
    "new":{"diameter":.060,"bore":.034,"thickness":.008},
    "pebble":{"diameter":.0118,"height":.010}}

def make_spec(seed, variant=None):
    rng = np.random.default_rng(130000 + int(seed))
    def xy(x,y,d):
        return [round(x+float(rng.uniform(-d,d)),5),round(y+float(rng.uniform(-d,d)),5)]
    axis = xy(.455,.015,.016)
    places = {k:xy(x,y,.008) for k,x,y in [
        ("lid_mat",.365,-.245),("hopper_mat",.545,-.21),("tray",.515,.235),
        ("spare",.337,.22),("scrap",.317,-.091),("bin",.312,.089)]}
    return {"task":TASK_ID,"seed":int(seed),"units":"m","worktop_z":BT,
        "robot_base":[0.,0.,BT+.012],"clear_top_z":LID+.06,"axis":axis,"places":places,
        "home_yaw":{k:round(float(rng.uniform(-18,18)),3) for k in ("hopper","ring","worn","new")},
        "hand":{k:int(rng.choice([-1,1])) for k in TRAVEL},
        "pull_N":round(float(rng.uniform(32.,36.)),3),
        "station":{"center_xy":[-.02,-.60],"top_z":BT+.32,"opening":[.25,.15],"depth":.27},
        "touch_deg":round(float(rng.uniform(20.,140.)),3),
        "pin_bearing_deg":round(float(rng.uniform(-180.,180.)),3),
        "pin_release_N":round(float(rng.uniform(5.,9.)),3),
        "hidden":["hand.hopper","hand.ring","pull_N","touch_deg","pin_release_N"]}

def workspace(spec):
    return {"x": [-0.45, 1.05], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only kitchen: tiled floor, walls, a splashback behind the counter, wall cabinets, a window, a fridge, a
    kettle and a fruit bowl. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 3.0)
    XW = COUNTER_X1 + 0.06
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("KitchenWall", (.90, .87, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("KitchenWall2", (.86, .84, .78), .85), .002, 3.0)
    A.box(P + "/Splashback", (XW - 0.005, 0.15, BT + 0.30), (0.01, 1.4, 0.56), A.mat("SplashTiles", (.62, .72, .74), .3), .001, 6.0)
    cab = A.mat("KitchenCabinetSage", (.48, .56, .47), .5); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.30, 0.25, 0.80)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.31), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (XW - 0.355, yy + 0.20, 2.06), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.box(P + "/Fridge", (-0.80, 1.25, 0.95), (0.70, 0.66, 1.90), A.mat("FridgeSteel", (.78, .79, .80), .25, .8), .02)
    A.prism(P + "/Kettle", (0.80, 0.60, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.20, 0.60, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.60 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return info


def add_counter(A, spec):
    """The counter: a 40 mm laminate top (collider) on sage cabinets, the robot's riser plate."""
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .6, .55))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"counter_top_z": BT}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["counter"] = add_counter(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = []
            for (ri, ro, z) in (prof[m], prof[m + 1]):
                for a in (a0, a1):
                    for r in ((ri * c if pm is not None else ri), ro):
                        pts.append([cx + r * math.cos(a), cy + r * math.sin(a), z])
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.),
             ("ServiceLamp", (.49,.02,1.51), (.24,.18), 250., 5100.)]
    return S.add_rect_lights(A, rects, (0.46, -0.04, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "finger_width_further_up": 21,
                         "finger_thickness_further_up": 24, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def box(A, path, xyz, size, look, pm):
    A.box(path,xyz,size,look,.0005)
    A.collider_box(path+"Col",xyz,size,pm,.0003)


def disc(A,path,xy,rad,z0,z1,look,pm,n=40):
    hull=A.hull(path,_prism(_poly(rad,n),z0,z1,*xy),look)
    A.make_collider(hull,pm,.00025)


def annulus(A,path,ri,ro,z0,z1,look,pm,n=32,**kwargs):
    return S.ring_colliders(A,path,(0.,0.),ri,ro,z0,z1,pm,n=n,visual_mat=look,**kwargs)


def body(A,sp,key,z,mass,inertia,xy=None):
    yaw=sp["home_yaw"].get(key,0.)
    prim=S.rigid(A,PARTS[key],(*(sp["axis"] if xy is None else xy),z),yaw,mass)
    ma=UsdPhysics.MassAPI(prim)
    ma.CreateDiagonalInertiaAttr(Gf.Vec3f(inertia,inertia,inertia*1.5))
    PhysxSchema.PhysxRigidBodyAPI(prim).CreateAngularDampingAttr(.6)
    return PARTS[key]


def add_grinder(A,sp,steel,pm):
    p=ROOT+"/Grinder"
    A.xform(p,(*sp["axis"],BT),sp["home_yaw"]["worn"])
    paint=A.mat("BakedEnamel",(.16,.31,.29),.32,.35)
    black=A.mat("Graphite",(.055,.060,.058),.4)
    box(A,p+"/Foot",(.039,0,.008),(.234,.150,.016),black,pm)
    A.xform(p+"/Receiver",(.112,0,.016),0.)
    cup=A.mat("CatchCup",(.58,.61,.59),.29,.75)
    disc(A,p+"/Receiver/Base",(0.,0.),.031,0.,.003,cup,pm)
    annulus(A,p+"/Receiver/Wall",.029,.031,.003,.045,cup,pm,24)
    box(A,p+"/Chute",(.077,0,.085),(.048,.026,.018),paint,pm)
    box(A,p+"/Outlet",(.095,0,.075),(.016,.024,.019),black,pm)
    switch=A.mat("PowerSwitch",(.61,.25,.10),.33)
    A.prism(p+"/Switch",(.048,-.046,.049),.008,.007,switch,24,axis="Y")
    for name,r in (("hopper",.058),("ring",.040)):
        a=math.radians(sp["home_yaw"][name]-sp["home_yaw"]["worn"])
        A.prism(p+"/"+name+"Index",(r*math.cos(a),r*math.sin(a),.1435),.0024,.0003,switch,16)
    disc(A,p+"/Motor",(0,0),.067,.016,.038,paint,pm)
    annulus(A,p+"/Throat",.014,.063,.038,.096,paint,pm)
    annulus(A,p+"/Pocket",.0315,.063,.096,.1084,steel,pm)
    annulus(A,p+"/ThreadBarrel",.037,.063,.1084,.1434,paint,pm)
    disc(A,p+"/IndexPin",(.028,0),.0018,.096,.103,steel,pm,16)
    for k in range(4):
        A.prism(p+f"/FootScrew{k}",((1 if k%2 else -1)*.065,(1 if k//2 else -1)*.061,.017),.004,.003,steel,12)
    return p


def add_feet(A,p,r,n,pm):
    """Invisible round feet, 0.1 mm proud of the underside: a flat part can catch its edges on the seams between
    the collision pieces of the face it lies on, and then it jams."""
    for k,(x,y) in enumerate(_poly(r,n,math.pi/n)):
        foot=UsdGeom.Sphere.Define(A.stage,p+f"/Foot{k}")
        foot.CreateRadiusAttr(.0015)
        foot.CreateExtentAttr([Gf.Vec3f(-.0015),Gf.Vec3f(.0015)])
        foot.AddTranslateOp().Set(Gf.Vec3d(x,y,.0014))
        A.make_collider(foot.GetPrim(),pm,.00025)
        foot.MakeInvisible()


def add_burr(A,sp,key,z,xy,pm):
    p=body(A,sp,key,z,.112,.000035,xy)
    color=(.36,.29,.22) if key=="worn" else (.93,.92,.88)
    mat=A.mat("WornSteel",color,.31,.80) if key=="worn" else A.mat("WhiteCeramic",color,.42,.02)
    annulus(A,p+"/Land",.017,.024,.0,.008,mat,pm)
    annulus(A,p+"/Rim",.0238,.030,.0,.008,mat,pm,skip=lambda a:min(a,360-a)<15)
    for k in range(26):
        a=(k+1)*2*math.pi/28
        pts=[[r*math.cos(t),r*math.sin(t),.00808] for r,t in
             ((.0175,a),(.027,a+.12),(.028,a+.17),(.018,a+.05))]
        if abs(math.degrees(a)-360)>16 and math.degrees(a)>16:
            A.mesh(p+f"/GroundFace{k}",pts,[[0,1,2,3]],A.mat(key+"Flute",tuple(c*.78 for c in color),.4,.7 if key=="worn" else .02))
    return p


def add_ring(A,sp,steel,pm):
    # Tessellate the flat pierced part, preserving all three bores in the collision mesh.
    from scipy.spatial import Delaunay
    p=body(A,sp,"ring",RING,.140,.000060)
    circles=[(0.,.0067),(-.022,.0045),(.022,.0045)]
    pts=_poly(.035,48)
    for x,r in circles:
        pts.extend([[x+a,b] for a,b in _poly(r,16)])
    pts=np.array(pts)
    A.prism(p+"/Index",(.031,0.,.0101),.0022,.0003,A.mat("RingIndex",(.73,.35,.12),.43),16)
    for i,ids in enumerate(Delaunay(pts).simplices):
        tri=pts[ids]
        cx,cy=tri.mean(axis=0)
        if any(math.hypot(cx-x,cy)<r*.98 for x,r in circles):
            continue
        h=A.hull(p+f"/Face{i}",_prism(tri,.0,.010),steel)
        A.make_collider(h,pm,.00025)
    add_feet(A,p,.0332,8,pm)


def add_hopper(A,sp,steel,pm):
    p=body(A,sp,"hopper",HOPPER,.175,.00016)
    rim=A.mat("HopperCollar",(.21,.21,.19),.32,.7)
    amber=A.mat("AmberPolycarbonate",(.46,.30,.13),.34,.08)
    annulus(A,p+"/Collar",.007,.055,0,.006,rim,pm)
    # Funnel walls slope into the feed port. The four dogs straddle opposed wrench lands.
    prof=[(.007,.011,.006),(.048,.055,.034)]
    _shell(A,p+"/Cone",prof,24,look=amber)
    _shell(A,p+"/ConeCol",prof,24,pm=pm)
    annulus(A,p+"/Wall",.050,.055,.034,.070,amber,pm)
    for k,(x,y) in enumerate([(x,y) for x in (-.012,.012) for y in (-.044,.044)]):
        box(A,p+f"/Dog{k}",(x,y,.048),(.006,.010,.015),steel,pm)
    annulus(A,p+"/LidLand",.044,.055,.067,.070,rim,pm)
    annulus(A,p+"/Lip",.0525,.055,.070,.075,rim,pm)
    A.prism(p+"/Index",(.0535,0.,.0751),.0014,.0003,steel,16)
    lp=body(A,sp,"lid",LID,.065,.00005)
    disc(A,lp+"/Cover",(0,0),.0475,0,.0035,A.mat("CreamLacquer",(.72,.66,.50),.36),pm)
    disc(A,lp+"/PriceLabel",(0,0),.014,.0035,.00385,A.mat("PricePaper",(.92,.49,.16),.91),pm)
    A.prism(lp+"/LacquerTop",(0,0,.00349),.04745,.00012,A.mat("CreamLacquer",(.72,.66,.50),.36),64)
    A.prism(lp+"/PaperTop",(0,0,.00385),.01398,.00006,A.mat("PricePaper",(.92,.49,.16),.91),36)
    for k in range(9):
        A.box(lp+f"/PriceBar{k}",((k-4)*.0017,0,.00387),(.0006,.009,.00005),rim,.00001)


def add_places(A,sp,pm):
    for key,xy in sp["places"].items():
        p=ROOT+"/Dishes/"+key
        A.xform(p,(*xy,BT),0.)
        mat=A.mat(key+"Poly",{"lid_mat":(.22,.35,.31),"hopper_mat":(.22,.35,.31),"tray":(.16,.39,.55),
             "spare":(.56,.60,.52),"scrap":(.49,.21,.15),"bin":(.72,.52,.25)}[key],.70)
        width={"lid_mat":.131,"hopper_mat":.134,"tray":.105,"scrap":.104,"spare":.088,"bin":.067}[key]
        box(A,p+"/Floor",(0,0,.002),(width,width,.004),mat,pm)
        if key in ("tray","scrap","bin"):
            for side in (-1,1):
                a="P" if side>0 else "N"
                box(A,p+"/X"+a,(side*(width-.003)/2,0,.011),(.003,width,.022),mat,pm)
                box(A,p+"/Y"+a,(0,side*(width-.003)/2,.011),(width-.006,.003,.022),mat,pm)
        if key in ("tray","spare"):
            for s in (-1,1):
                box(A,p+("/Left" if s<0 else "/Right"),(s*.023,0,.007),(.008,.035,.006),mat,pm)


def lock_pin_xy(sp):
    a=math.radians(sp["pin_bearing_deg"])
    return np.array(sp["axis"])+PIN_RADIUS*np.array([math.cos(a),math.sin(a)])


def add_lock_pin(A,sp,steel):
    xy=lock_pin_xy(sp)
    root=ROOT+"/Grinder/PinGuide"
    # A boss on the outside of the casting supports the stem. Its bore is
    # represented by the prismatic joint; only the moving head meets the tool.
    local_ang=math.radians(sp["pin_bearing_deg"]-sp["home_yaw"]["worn"])
    A.prism(root,(PIN_RADIUS*math.cos(local_ang),PIN_RADIUS*math.sin(local_ang),.1395),
            .007,.008,steel,32)
    p=body(A,sp,"lock_pin",PIN_BASE,.025,5e-7,xy)
    A.prism(p+"/Stem",(0.,0.,-.006),.0028,.012,steel,24)
    brass=A.mat("ReleaseBrass",(.82,.55,.17),.32,.63)
    disc(A,p+"/Head",(0.,0.),.006,0.,.002,brass,A.pmat("polished_button",.05,.035,"min"))


def add_task(A,sp):
    steel=A.mat("MachinedNickel",(.68,.68,.63),.39,.53)
    pm=A.pmat("service_metal",.54,.45)
    add_places(A,sp,pm)
    add_grinder(A,sp,steel,pm)
    # The dusty bore limits a hard nylon grip. Rubber retains traction on the ground steel.
    burr_surface=A.pmat("burr_steel",.70,.64,combine="multiply")
    add_burr(A,sp,"worn",BURR,sp["axis"],burr_surface)
    add_feet(A,add_burr(A,sp,"new",BT+.0101,sp["places"]["spare"],pm),.0225,12,pm)
    p=body(A,sp,"pebble",STONE,.010,.000002)
    peb=A.mat("RiverStone",(.31,.29,.24),.78)
    h=A.hull(p+"/Stone",_prism(_poly(.0059,7),.000,.008)+[[.001,0.,.010]],peb)
    A.make_collider(h,pm,.00025)
    add_lock_pin(A,sp,steel)
    add_ring(A,sp,steel,pm)
    add_hopper(A,sp,steel,pm)
    return dict(PARTS)
def thread_joint(stage,sp,key,limited):
    sign=sp["hand"][key]
    j=UsdPhysics.Joint.Define(stage,MECH+key+("Seat" if limited else "Thread"))
    p=j.GetPrim()
    j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[key])])
    q=Gf.Quatf(math.sqrt(.5),0.,-math.sqrt(.5),0.)
    z=HOPPER if key=="hopper" else RING
    j.CreateLocalPos0Attr(Gf.Vec3f(*sp["axis"],z))
    j.CreateLocalRot0Attr(_quat_z(sp["home_yaw"][key])*q)
    j.CreateLocalPos1Attr(Gf.Vec3f(0.,0.,0.))
    j.CreateLocalRot1Attr(q)
    for axis in ("transY","transZ","rotY","rotZ"):
        limit=UsdPhysics.LimitAPI.Apply(p,axis)
        limit.CreateLowAttr(1.); limit.CreateHighAttr(-1.)
    limit=UsdPhysics.LimitAPI.Apply(p,"transX")
    limit.CreateLowAttr(-.00025)
    limit.CreateHighAttr(.0036 if key=="ring" else .00025)
    if limited:
        limit=UsdPhysics.LimitAPI.Apply(p,"rotX")
        stop=sign*(43. if key=="hopper" else 115.)
        limit.CreateLowAttr(min(0.,stop)); limit.CreateHighAttr(max(0.,stop))
    drag=UsdPhysics.DriveAPI.Apply(p,"rotX")
    drag.CreateTypeAttr("force"); drag.CreateStiffnessAttr(0.)
    drag.CreateDampingAttr(10000.); drag.CreateMaxForceAttr(.035 if key=="ring" else .065)
    if key=="ring":
        lead=UsdPhysics.DriveAPI.Apply(p,"transX")
        lead.CreateTypeAttr("force"); lead.CreateStiffnessAttr(50000.)
        lead.CreateDampingAttr(100.); lead.CreateMaxForceAttr(180.)
        lead.CreateTargetPositionAttr(0.)
    PhysxSchema.PhysxJointAPI.Apply(p)
    j.CreateCollisionEnabledAttr(True)
    j.CreateJointEnabledAttr(limited)


def post_build(H,spec):
    stage=H["stage"]
    UsdGeom.Scope.Define(stage,MECH.rstrip("/"))
    for key in TRAVEL:
        thread_joint(stage,spec,key,True)
    thread_joint(stage,spec,"ring",False)
    pin=UsdPhysics.PrismaticJoint.Define(stage,MECH+"PinSlide")
    pin.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["lock_pin"])])
    pin.CreateAxisAttr("Z")
    pin.CreateLocalPos0Attr(Gf.Vec3f(*lock_pin_xy(spec),PIN_BASE))
    pin.CreateLocalPos1Attr(Gf.Vec3f(0.,0.,0.))
    pin.CreateLowerLimitAttr(-PIN_TRAVEL)
    pin.CreateUpperLimitAttr(0.)
    spring=UsdPhysics.DriveAPI.Apply(pin.GetPrim(),"linear")
    spring.CreateTypeAttr("force")
    spring.CreateStiffnessAttr(750.)
    spring.CreateDampingAttr(8.)
    # At release the external downward force offsets the spring less pin weight.
    spring.CreateTargetPositionAttr((spec["pin_release_N"]+.025*9.81)/750.-PIN_RELEASE)
    spring.CreateMaxForceAttr(30.)
    PhysxSchema.PhysxJointAPI.Apply(pin.GetPrim())

    lock=UsdPhysics.Joint.Define(stage,MECH+"RingLock")
    lock.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["ring"])])
    lock.CreateLocalPos0Attr(Gf.Vec3f(*spec["axis"],RING))
    q=Gf.Quatf(math.sqrt(.5),0.,-math.sqrt(.5),0.)
    lock.CreateLocalRot0Attr(_quat_z(spec["home_yaw"]["ring"])*q)
    lock.CreateLocalRot1Attr(q)
    twist=UsdPhysics.LimitAPI.Apply(lock.GetPrim(),"rotX")
    twist.CreateLowAttr(1.); twist.CreateHighAttr(-1.)
    lock.CreateJointEnabledAttr(True)
    lock.CreateCollisionEnabledAttr(True)
    j=UsdPhysics.Joint.Define(stage,MECH+"CoffeeResidue")
    j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["worn"])])
    j.CreateLocalPos0Attr(Gf.Vec3f(*spec["axis"],BURR))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.,0.,0.))
    la=UsdPhysics.LimitAPI.Apply(j.GetPrim(),"transZ")
    la.CreateLowAttr(-.001); la.CreateHighAttr(0.)
    j.CreateBreakForceAttr(spec["pull_N"])
    j.CreateBreakTorqueAttr(1e4)
    j.CreateCollisionEnabledAttr(True)
    return {"retainers":MECH}


def angles(state):
    R=_R(state["quat_wxyz"])
    return math.degrees(math.atan2(R[1,0],R[0,0])), math.degrees(math.acos(np.clip(R[2,2],-1.,1.)))


def wrap(a):
    return (a+180.)%360.-180.


def place_guide(env,key,st):
    """The guide takes a part up where it lies: its frame starts there and runs to the nominal axis, sideways at
    3 mm/s and in height with the turn that is left. In the first 1/3 s it lifts the part up to 1 mm clear of the face
    it lay on: the height drive gives 0.02 mm/N, so a tool leaning on the part would else grind it on that face."""
    gap=st["gap"]
    side=float(np.linalg.norm(gap[:2]))
    if side>0.:
        gap[:2]*=max(0.,1.-.0001/side)
    st["lift"]=min(.001,st["lift"]+.0001)
    at=np.array([*gap[:2],min(0.,gap[2]+st["lift"])*float(np.clip(st["turned"]/st["entry"],0.,1.))])
    if np.abs(at-st["at"]).max()>1e-6 or (st["at"].any() and not at.any()):
        z=HOPPER if key=="hopper" else RING
        for kind in (("Seat",) if key=="hopper" else ("Seat","Thread")):
            j=UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+key+kind))
            j.GetLocalPos0Attr().Set(Gf.Vec3f(*(float(v) for v in np.array([*env.spec["axis"],z])+at)))
        st["at"]=at


def fit_touch_stop(env,st):
    """A fitted replacement brings the burr faces together earlier on the same thread."""
    sp=env.spec
    part=env.part_state("new")
    p=part["pos"]
    installed=np.linalg.norm(np.array(p[:2])-sp["axis"])<.002 and abs(p[2]-BURR)<.001
    st["stop"]=sp["touch_deg"] if installed else 0.
    seat=UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+"ringSeat"))
    origin=sp["home_yaw"]["ring"]+sp["hand"]["ring"]*st["stop"]
    seat.GetLocalRot0Attr().Set(_quat_z(origin)*Gf.Quatf(math.sqrt(.5),0.,-math.sqrt(.5),0.))


def steady(env,st,on):
    """The guide pulls the ring out of a tool that still holds it: a brake keeps that from spinning it."""
    if on!=st["braked"]:
        for kind in ("Seat","Thread"):
            drag=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+"ring"+kind),"rotX")
            drag.GetMaxForceAttr().Set(1. if on else (.40 if st["stop"] else .035))
        st["braked"]=on


def lead_to(env,st,kind,target):
    last=st.setdefault("lead",{})
    if abs(target-last.get(kind,0.))>=.00001:
        lead=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+"ring"+kind),"transX")
        lead.GetTargetPositionAttr().Set(target)
        last[kind]=target


def update_retainer(env,key):
    sp=env.spec
    if not hasattr(env,"_retainers"):
        env._retainers={}
    st=env._retainers.setdefault(key,dict(yaw=sp["home_yaw"][key],stop=0.,turned=0.,mode="Seat",away=False,
        low=0.,back=0.,settle=0,lift=0.,braked=False,entry=TRAVEL[key],gap=np.zeros(3),at=np.zeros(3)))
    part=env.part_state(key)
    yaw,tilt=angles(part)
    dz=float(part["pos"][2])-(HOPPER if key=="hopper" else RING)
    off=np.linalg.norm(np.asarray(part["pos"][:2])-sp["axis"])
    sign=sp["hand"][key]
    travel=TRAVEL[key]
    def switch(mode):
        old=st["mode"]
        for kind,enabled in [(old,False),(mode,True)]:
            if kind:
                j=UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+key+kind))
                j.GetJointEnabledAttr().Set(enabled)
        st["mode"]=mode
        st["settle"]=10
        env.event("retainer_change",part=key,previous=old,current=mode,turn_deg=round(st["turned"],2))
    # Taking hold or letting go can jolt the part by several degrees: 1/3 s after a change such turns do not count.
    settling=st["settle"]>0
    st["settle"]-=settling
    if st["mode"]:
        st["turned"]+=sign*wrap(yaw-st["yaw"])
        st["low"]=st["turned"] if settling and st["low"]>0. else min(st["low"],st["turned"])
        place_guide(env,key,st)
        # A part caught at its entry lets go again after 3 degrees of opening turn, the ring after 10: a tool that
        # leaves its port can turn it a little.
        if st["turned"]>=max(travel-.65,st["low"]+(3. if key=="hopper" else 10.)):
            switch("")
            st.update(away=False,back=0.)
        elif key=="ring":
            if st["mode"]=="Seat" and st["turned"]>st["stop"]+75.:
                switch("Thread")
            elif st["mode"]=="Thread" and st["turned"]<st["stop"]+45.:
                switch("Seat")
            target=.003*float(np.clip(st["turned"]/travel,0.,1.))
            lead_to(env,st,st["mode"],target)
            if not settling and not st["gap"][:2].any():
                steady(env,st,False)
    else:
        if off>.025 or dz>.040:
            st["away"]=True
        mismatch=sign*wrap(yaw-sp["home_yaw"][key]-sign*travel)
        # A free part rests 1.6 mm below its seated height; the ring has 2 mm of side play in its bore.
        in_place=off<.004 and -.0025<dz<.0038 and tilt<2.5
        st["back"]=max(0.,st["back"]-sign*wrap(yaw-st["yaw"])) if in_place and not settling else 0.
        # Brought back to the entry index, or turned towards closed through it without having been taken away.
        if in_place and ((st["away"] and abs(mismatch)<9.) or (st["back"]>5. and -15.<mismatch<-1.)):
            turned=travel+mismatch
            height=-.00025 if key=="hopper" else .003*min(1.,turned/travel)
            st.update(turned=turned,low=turned,entry=turned,lift=0.,
                      gap=np.array([*(np.asarray(part["pos"][:2])-sp["axis"]),min(0.,dz-height)]))
            place_guide(env,key,st)
            if key=="ring":
                fit_touch_stop(env,st)
                lead_to(env,st,"Thread",height)
                steady(env,st,True)
            switch("Seat" if key=="hopper" else "Thread")
    st["yaw"]=yaw
    return st


def update_ring_lock(env,st):
    depth=PIN_BASE-env.part_state("lock_pin")["pos"][2]
    locked=bool(st["mode"]) and depth<PIN_RELEASE
    if locked!=st.get("locked",True):
        lock=UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+"RingLock"))
        if locked:
            q=Gf.Quatf(math.sqrt(.5),0.,-math.sqrt(.5),0.)
            lock.GetLocalRot0Attr().Set(_quat_z(st["yaw"])*q)
        lock.GetJointEnabledAttr().Set(locked)
        env.event("ring_lock",locked=locked,depth_mm=round(1000*depth,3))
    st["locked"]=locked
    return depth,locked


def extra_state(env):
    # Preserve the physical jaw identity when the recorder groups collider impulses by
    # body name. Otherwise both stock fingers (or both printed jaws) share one name.
    if not hasattr(env,"_retainers"):
        base_name=env.name_of
        def jaw_name(path):
            name=base_name(path)
            if "/Franka/panda_leftfinger" in path:
                return name+":left"
            if "/Franka/panda_rightfinger" in path:
                return name+":right"
            return name
        env.name_of=jaw_name
    out={}
    for key in TRAVEL:
        st=update_retainer(env,key)
        out[key+"_engaged"]=bool(st["mode"])
        out[key+"_turn"]=round(st["turned"],3)
    depth,locked=update_ring_lock(env,env._retainers["ring"])
    out.update(pin_depth_mm=round(1000*depth,4),ring_locked=locked)
    f,m=env.wrist_wrench()
    out["wrist_N"]=round(float(np.linalg.norm(f)),3)
    # Translate the measured moment from the flange to the fixed thread axis.
    p=env.hand_pose()[0]
    axis=env.spec["axis"]
    mz=m[2]+(p[0]-axis[0])*f[1]-(p[1]-axis[1])*f[0]
    out["closing_Nm"]=round(float(mz*env.spec["hand"]["ring"]),5)
    out["ceramic_stop"]=bool(env._retainers["ring"]["stop"])
    return out


def privileged_observation(env):
    sp=env.spec
    objects={}
    for key in PARTS:
        st=env.part_state(key); yaw,tilt=angles(st)
        ob={"pos":np.round(st["pos"],6).tolist(),"quat_wxyz":np.round(st["quat_wxyz"],7).tolist(),"yaw":yaw,"tilt":tilt}
        if key in TRAVEL:
            mode=getattr(env,"_retainers",{}).get(key,{})
            # A visible index stripe records the part's raw continuous turn relative to the housing.
            ob["index_deg"]=round(mode.get("turned",0.)*sp["hand"][key],3)
            ob["engaged"]=bool(mode.get("mode","Seat"))
        ob["dimensions_m"]=DIMENSIONS_M[key]
        objects[key]=ob
    return {"objects":objects,"fixtures":{"axis":sp["axis"],"places":sp["places"],
        "burr_z":BURR,"ring_z":RING,"hopper_z":HOPPER,"lid_z":LID,"worktop_z":BT,
        "pin_yaw":sp["home_yaw"]["worn"],"index_marks":{k:sp["home_yaw"][k] for k in TRAVEL}}}


def name_of(path):
    if "/Grinder/" in path: return "grinder"
    if "/Bench/" in path: return "counter"
    if "/Dishes/" in path: return path.split("/Dishes/")[1].split("/")[0]
    return None


def CAMERAS(spec):
    return {"overview":MAIN_CAM,"top":((.455,.015,1.58),(.454,.015,.91),32.),
        "service":((.73,-.21,1.20),(.455,.015,.945),38.),
        "tray":((.68,.34,1.22),(.43,.21,.83),30.)}
