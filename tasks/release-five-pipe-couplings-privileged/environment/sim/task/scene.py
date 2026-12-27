"""A five-port quick disconnect. Bench, bay, stations and lights adapted from RoboDIY Exam's
pull-bushing-with-two-arms, CC BY 4.0. All release motion comes from contact and passive slides."""
import math
import numpy as np
from robodiy_sim import author as S
TASK_ID="release-five-pipe-couplings"
TITLE="Release five pipe couplings"
GOAL="Unplug the five linked pipes together and rest their carrier on both green stands."
LEVEL="hard"
TOOL_NAMES={"T00":"stock fingers"}
ROOT=S.ROOT
BT=.80
DECK=BT+.060
Q0=[0.,-.45,0.,-2.25,0.,1.85,.785,.03,.03]
Q0_LEFT=list(Q0)
BIMANUAL=True
MAIN_CAM=((1.30,-.62,1.45),(.405,-.08,.89),33.)
PIP_OFF=(.14,-.14,.105)
PIP_FOCAL=38.
HDRI=S.TEX+"/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS=True
INTRO_LINE="Five linked pipes and five spring-loaded collars"
FOOTER="Independent collar springs · One rigid carrier"
KEYS=("blue","orange","lime","violet","cyan")
PARTS={k:ROOT+"/Moving/"+k for k in ("carrier",*KEYS)}
SEALABLE={k:False for k in PARTS}
DECLARED_JOINTS=[ROOT+"/Slides/"+k for k in KEYS]

def make_spec(seed,variant=None):
    rng=np.random.default_rng(int(seed))
    def sample(a,b): return round(float(rng.uniform(a,b)),6)
    cx=sample(.379,.419)
    cy=sample(-.015,.015)
    # A stepped center flanked by two ports on the opposite side of the height band.
    # The two staggered ports fill the intermediate and remaining positions.
    levels = np.empty(5)
    outer = rng.permutation([.013,.0175,.022])
    levels[[0,2,4]] = [outer[0],.031,outer[1]]
    levels[[1,3]] = rng.permutation([outer[2],.0265])
    if rng.integers(2):
        levels = .044-levels
    slots = rng.permutation([-1,-1,1,1,int(rng.choice([-1,1]))])
    handed = rng.permutation([1,-1,1,-1,int(rng.choice([-1,1]))])
    first_row = int(rng.choice([-1,1]))
    ports=[]
    for i,k in enumerate(KEYS):
        x=(i-2)*.045+sample(-.001,.001)
        y=first_row*(-1)**i*sample(.014,.018)
        r=sample(.006,.009)
        h=round(float(levels[i])+sample(-.0004,.0004),6)
        stroke=sample(.0035,.005)
        ports.append(dict(name=k,offset_x=x,offset_y=y,radius=r,height=h,stroke=stroke,
                          half_width=r+.007, max_down=stroke+.003, slide_sign=int(handed[i]),
                          window_x=int(slots[i])*(r+.004),window_width=.012,
                          guard_y=.032, guard_thickness=.004, guard_height=.054,
                          hood_clearance=.0094, hood_extent=.051,
                          sill_y=.145, sill_thickness=.004, sill_rise=.026))
    spec=dict(task=TASK_ID,seed=int(seed),units="m",worktop_z=BT,robot_base=[0.,-.32,BT+.012],
      arms={a:dict(base=[0.,y,BT+.012],station_key=t) for a,y,t in
            [("right",-.32,"station"),("left",.32,"station_left")]},
      station=dict(center_xy=[-.05,-.92],top_z=BT+.30,opening=[.25,.25],depth=.27),
      station_left=dict(center_xy=[-.05,.92],top_z=BT+.30,opening=[.25,.25],depth=.27),
      clear_top_z=BT+.301,deck=DECK,origin=[cx,cy,DECK],carrier=[cx,cy,DECK+.076],
      stand=[cx+sample(-.02,.02),cy-sample(.20,.26),DECK+.068],
      ports=ports,spring_N_m=[sample(340.,620.) for _ in KEYS],hidden=["spring_N_m"])
    lift_x=sample(-.003,.003)
    half=sample(.019,.032)
    spec["lift_ports"]=[
        dict(side=side,center_x=round(lift_x+hand*half,6),width=.013,inner_y=.006,
             mouth_y=.024,outer_y=.035,floor_z=.008,lip_z=.025,top_z=.032)
        for side in (-1,1) for hand in (-1,1)]
    return spec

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
def add_task(A,spec):
    cx,cy,d=spec['origin']
    stand=spec['stand']
    body=A.mat("Manifold",(.13,.18,.23),.44,.7)
    pipe=A.mat("Nickel",(.68,.72,.74),.26,.8)
    white=A.mat("Crosspiece",(.84,.83,.73),.5,.26)
    green=A.mat("Support",(.05,.53,.22),.45)
    pm=A.pmat("Sleeve",.20,.16)
    pad=A.pmat("Grip",.75,.65)
    def box(path,pos,size,mat,phys=pm):
        A.box(path,pos,size,mat,.00025)
        A.collider_box(path+"Col",pos,size,phys,.00015)
    # The five stems and crossbar form one free body. There is no release callback.
    beam=PARTS['carrier']
    S.rigid(A,beam,spec['carrier'],0.,.20)
    box(beam+"/Crossbar",(0,0,0),(.256,.094,.016),white,pad)
    # One flush insulated cover integral with the carrier. Four open recesses
    # run under its two outer ledges. All pieces are simple convex solids.
    cap=A.mat("Cap",(.22,.30,.38),.41,.35)
    def slab(tag,x0,x1,y0,y1,z0,z1,paint):
        box(beam+"/"+tag,((x0+x1)/2,(y0+y1)/2,(z0+z1)/2),
            (x1-x0,y1-y0,z1-z0),paint,pad)
    first=spec['lift_ports'][0]
    slab("Spine",-.128,.128,-first['inner_y'],first['inner_y'],first['floor_z'],first['top_z'],white)
    for side,label in [(-1,"Front"),(1,"Back")]:
        row=[q for q in spec['lift_ports'] if q['side']==side]
        q=row[0]
        floor,lip,top=q['floor_z'],q['lip_z'],q['top_z']
        def band(name,x0,x1,lo,hi,z0,z1,paint):
            a,b=sorted((side*lo,side*hi))
            slab(label+name,x0,x1,a,b,z0,z1,paint)
        start=-.128
        for j,port in enumerate(row):
            lo=port['center_x']-port['width']/2
            hi=port['center_x']+port['width']/2
            band("Web%d"%j,start,lo,q['inner_y'],q['outer_y'],floor,top,cap)
            band("Lip%d"%j,lo,hi,q['mouth_y'],q['outer_y'],lip,top,white)
            start=hi
        band("End",start,.128,q['inner_y'],q['outer_y'],floor,top,cap)
        band("Rim",-.128,.128,q['outer_y'],.047,floor,top,white)
    # Non-colliding section paint shows the actual void below the outer edge
    # of each opening. The two rows have the same section at both ends.
    ink=A.mat("Section",(.98,.43,.04),.36,.11)
    for end,x in [("West",-.12806),("East",.12806)]:
        for q,label in [(spec["lift_ports"][0],"Front"),(spec["lift_ports"][2],"Back")]:
            for band_name,lo,hi,z in [("Entry",q["inner_y"],q["mouth_y"],q["top_z"]),
                                      ("Under",q["mouth_y"],q["outer_y"],q["lip_z"])]:
                floor=q["floor_z"]
                A.box(beam+"/Print"+end+label+band_name,(x,q["side"]*(lo+hi)/2,(floor+z)/2),
                      (.0001,hi-lo,z-floor),ink,0.)
    box(ROOT+"/Manifold/Base",(cx,cy,d-.0511),(.230,.112,.0178),body)
    for side,sign in [('West',-1),('East',1)]:
        hh=stand[2]-BT
        box(ROOT+"/Stand"+side,(stand[0]+sign*.117,stand[1],BT+hh/2),(.018,.064,hh),green,pad)
    for i,p in enumerate(spec['ports']):
        name=p['name'];dx=p['offset_x'];r=p['radius'];w=p['half_width'];h=p['height']
        x=cx+dx
        dy=p['offset_y']
        y0=cy+dy
        direction=p['slide_sign']
        mat=A.mat("Ring"+name,[(.02,.38,.99),(1.,.32,.04),(.58,.85,.04),(.73,.16,.91),(.02,.85,.88)][i],.32,.24)
        tooth=p['stroke']/math.sqrt(3)
        for label,lo,hi,rad in [('Pipe',-.005,.068,r),('Neck',-.018,-.005,r-tooth-.00085),('Tip',-.042,-.018,r)]:
            prim=A.prism(beam+"/"+label+name,(dx,dy,(lo+hi)/2-.076),rad,hi-lo,pipe,32)
            A.make_collider(prim,pm,.00015)
        # A snug square socket supports each cylindrical tail below its groove.
        root=ROOT+"/Manifold/"+name
        gap=r+.00065
        for sign,tag in [(-1,'N'),(1,'P')]:
            box(root+"/WallX"+tag,(x+sign*(.021+gap)/2,y0,d-.0306),(.021-gap,.056,.0228),body)
            box(root+"/WallY"+tag,(x,y0+sign*(.028+gap)/2,d-.0306),(2*gap,.028-gap,.0228),body)
            # Side guards over the socket leave the central pawl free to translate.
            box(root+"/Shield"+tag,(x+sign*(.021+gap)/2,y0,d-.0106),(.021-gap,.056,.0172),body)
        box(root+"/Front",(x,y0-direction*(.028+gap)/2,d-.0106),(2*gap,.028-gap,.0172),body)
        # Solid protective cheeks, reflecting the slot at the opposite face.
        # Each opening leaves one side strip accessible without crossing the stem.
        for face,side in [('Near',-1),('Far',1)]:
            slot=side*p['window_x']
            lo=slot-p['window_width']/2
            hi=slot+p['window_width']/2
            for tag,u,v in [('L',-.021,lo),('R',hi,.021)]:
                box(root+'/'+face+tag,(x+(u+v)/2,y0+side*p['guard_y'],d+(p['guard_height']-.0422)/2),
                    (v-u,p['guard_thickness'],.0422+p['guard_height']),body)
            # Stationary steel shroud. The bridge closes only the slot inside
            # the cheeks. The outer overhang bears on both cheeks at its root.
            z0=h+p['hood_clearance']
            z1=p['guard_height']
            lip=p['guard_y']+p['guard_thickness']/2
            reach=p['hood_extent']
            box(root+'/'+face+'Bridge',(x+slot,y0+side*p['guard_y'],d+(z0+z1)/2),
                (p['window_width'],p['guard_thickness'],z1-z0),body)
            box(root+'/'+face+'Hood',(x,y0+side*(reach+lip)/2,d+(z0+z1)/2),
                (.042,reach-lip,z1-z0),body)
            top=d+h+p['sill_rise']
            box(root+'/'+face+'Sill',(x,y0+side*p['sill_y'],(BT+top)/2),
                (.042,p['sill_thickness'],top-BT),body)
        # Mirror the entire slider, including the driven axis and the pawl.
        rim=PARTS[name]
        S.rigid(A,rim,[x,y0,d+h],0.,.024)
        a=r+.001
        front=-a-p['max_down']/math.sqrt(3)
        back=a
        for tag,sign in [('W',-1),('E',1)]:
            box(rim+"/Side"+tag,(sign*(w+a)/2,direction*(front+back)/2,-.002), (w-a,back-front,.004),mat)
        for tag,y in [('F',front-.002),('B',back+.002)]:
            box(rim+"/End"+tag,(0,direction*y,-.002),(2*w,.004,.004),mat)
        # Narrow stem and pawl run between the shields. Top of pawl is 1 mm below the groove shoulder.
        box(rim+"/Stem",(0,direction*(back+.002),(-.006-h-.004)/2),(.006,.004,h+.002),mat)
        edge=r-tooth
        box(rim+"/Catch",(0,direction*(edge+back+.004)/2,-h-.0075),(.006,back+.004-edge,.003),pipe)
    return {"moving":list(PARTS),"contact_only":True}

def post_build(H,spec):
    from robodiy_sim import bimanual
    from pxr import Gf,Sdf,UsdPhysics,PhysxSchema
    info=dict(bimanual.add_second_arm(H,spec,None))
    cx,cy,d=spec['origin']
    for i,p in enumerate(spec['ports']):
        rot=Gf.Quatf(math.cos(math.pi/12),p['slide_sign']*math.sin(math.pi/12),0.,0.)
        j=UsdPhysics.PrismaticJoint.Define(H['stage'],DECLARED_JOINTS[i])
        j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[p['name']])])
        j.CreateLocalPos0Attr(Gf.Vec3f(cx+p['offset_x'],cy+p['offset_y'],d+p['height']))
        j.CreateLocalPos1Attr(Gf.Vec3f(0.,0.,0.))
        j.CreateLocalRot0Attr(rot)
        j.CreateLocalRot1Attr(rot)
        j.CreateAxisAttr("Z")
        j.CreateLowerLimitAttr(-p['max_down']/math.cos(math.pi/6))
        j.CreateUpperLimitAttr(0.)
        drive=UsdPhysics.DriveAPI.Apply(j.GetPrim(),"linear")
        drive.CreateTypeAttr("force")
        drive.CreateTargetPositionAttr(.001)
        drive.CreateStiffnessAttr(spec['spring_N_m'][i])
        drive.CreateDampingAttr(4.)
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    return info

def name_of(p):
    if '/StandWest' in p:return 'west_pad'
    if '/StandEast' in p:return 'east_pad'
    if '/Manifold/' in p:return 'manifold'
    if '/Bench/' in p:return 'bench'
    return None

def extra_state(env):return {}

def privileged_observation(env):
    s=env.spec;items={}
    for name in PARTS:
        v=env.part_state(name)
        items[name]=dict(pos=list(v['pos']),quat_wxyz=list(v['quat_wxyz']))
    items['carrier'].update(size=[.256,.094,.040],size_offset=[0.,0.,.012],
                            beam_size=[.256,.094,.016],lift_ports=s['lift_ports'],tip_depth=.118)
    for p in s['ports']:
        a=p['radius']+.001
        items[p['name']].update(size=[2*p['half_width'],2*a+p['max_down']/math.sqrt(3)+.008,.004],
            opening_width=2*a,top_offset=0.,slide_axis=[0.,p['slide_sign']*.5,-math.sqrt(.75)])
    return dict(objects=items,fixtures={k:s[k] for k in ('origin','carrier','stand','ports','arms','station','station_left','worktop_z','robot_base')} |
                {'pad_offsets_x':[-.117,.117],'pad_size_xy':[.018,.064]})

def public_inventory(open_set=True):
    return [dict(id="T00",name="stock fingers",kind="parallel_jaw",notes="0 to 80 mm, both arms")]

def CAMERAS(spec):
    return dict(overview=MAIN_CAM,
                cap=((.40,-.012,1.49),(.40,0.,.954),32.),
                slot_front=((.40,-.42,1.40),(.40,0.,.883),36.),
                slot_rear=((.40,.42,1.40),(.40,0.,.883),36.),
                front=((.40,-.49,.99),(.40,0.,.895),33.),
                end=((.84,.025,.95),(.40,0.,.89),31.),
                rear=((.39,.43,1.02),(.40,0.,.881),30.))
