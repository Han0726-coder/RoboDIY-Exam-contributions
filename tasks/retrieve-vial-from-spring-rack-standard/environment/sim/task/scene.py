"""Two-tier spring-return vial rack and finite-strength contact adhesive."""
import numpy as np
from adhesive import Adhesive
from robodiy_sim import author as S
from robodiy_sim.env import quat_to_mat
from pxr import UsdLux, UsdPhysics, Gf

TABLE=.9
TASK_ID = "retrieve-vial-from-spring-rack"
Q0=[0.,-.45,0.,-2.25,0.,1.85,.785,.03,.03]
FAST_CONTACTS=IK_SMOOTH=True
TITLE='Retrieve B7 from a spring-loaded rack'
GOAL = 'Remove the orange-capped B7 from the lower rack, hold it clear for two seconds, then set it down and release it on the worktop outside the rack.'
LEVEL='hard'
INTRO_LINE='Spring-return drawer | orange B7 below'
FOOTER=FOOTER_PILOT='Remove B7 | keep other vials upright'
TOOL_NAMES={'T00':'stock fingers'}
MAIN_CAM=((.76,-.72,1.43),(.45,-.028,.966),57.)
PIP_OFF=(.065,-.19,.15)
PIP_FOCAL=45.
NAMES={tier:[('B7' if tier=='lower' and n==2 else tier+str(n)) for n in range(6)] for tier in ('upper','lower')}
PARTS={k:S.ROOT+'/Parts/'+k for k in ['tray','block','bottle','wood','card','rod',*NAMES['upper'],*NAMES['lower']]}
DECLARED_JOINTS=[S.ROOT+'/SlideJoint']
SEALABLE={k:True for k in PARTS}
def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    return dict(task=TASK_ID, seed=int(seed), worktop_z=TABLE, robot_base=[0,0,.912],
                clear_top_z=1.18, rack_x=float(rng.uniform(.440,.460)),
                spring_N_per_m=float(rng.uniform(7.,10.)), hidden=['spring_N_per_m'],
                station=dict(center_xy=[-.08,.58], top_z=1.05, opening=[.40,.46], depth=.42))

def workspace(spec): return dict(x=[-.8,.95],y=[-.8,.85],z=[.9,1.75])
def public_inventory(open_set=True): return [dict(id='T00',name='stock fingers',stroke_mm=80.)]
def name_of(path): return 'tabletop' if '/Bench/Table' in path else ('bench' if '/Bench/' in path else None)
def privileged_observation(env): return {'objects':{k:env.part_state(k) for k in PARTS}}
def extra_state(env):
    return {"glue_dot":getattr(env,"dot",None),"bond":getattr(env,"bond_status","none")}

def on_contact_wants(a,b):
    return "tabletop" in (a, b)

def on_contact(env,a,b,pts):
    # Advance the adhesive once per physics tick, using the preceding tick's footprint.
    tick = env.world.current_time_step_index
    if getattr(env, 'adhesive_tick', None) != tick:
        advance_adhesive(env)
        env.adhesive_tick = tick
    name=b if a=="tabletop" else a
    if name not in ("bottle", "block", "card", "wood"):
        return
    p,q=env.parts[name].get_world_pose()
    rot=quat_to_mat(q)
    if name=="bottle" and getattr(env,"dot",None) is None:
        tip=p+rot@np.array([0.,0.,-.026])
        touch=next((v for v,imp in pts if np.linalg.norm(np.asarray(v)-tip)<.004),None)
        if touch is not None:
            env.dot=[float(tip[0]),float(tip[1]),TABLE]
            env.event("glue_dispensed",point=env.dot)
            from pxr import UsdGeom,Gf
            marker=UsdGeom.Cylinder.Define(env.stage,S.ROOT+"/WetSpot")
            marker.CreateRadiusAttr(.008)
            marker.CreateHeightAttr(.00015)
            marker.AddTranslateOp().Set(Gf.Vec3d(*env.dot))
            marker.CreateDisplayColorAttr([(0.95,0.70,0.20)])
    footprint={"block":(.025,.016,.008),"wood":(.031,.0075,.006),"card":(.030,.019,.001)}
    if name in footprint and getattr(env,"dot",None) is not None:
        local=rot.T@(np.asarray(env.dot)-p)
        dx,dy,dz=footprint[name]
        if abs(local[0])+.008<dx and abs(local[1])+.008<dy and abs(local[2]+dz)<.001 and rot[2,2]>.97:
            env.wet_contact=(name,local)

def advance_adhesive(env):
    if getattr(env,"dot",None) is None:return
    if not hasattr(env,"patch"):env.patch=Adhesive(env.dot)
    patch=env.patch
    name,local=getattr(env,"wet_contact",(None,None))
    env.wet_contact=(None,None)
    t=float(env.world.current_time)
    previous=patch.anchor
    patch.wet(name,local,t)
    if previous is None and patch.anchor is not None:
        env.bond_status="gel"
        env.event("glue_gel",part=name)
    if patch.anchor is None or patch.broken:return
    name,local,_=patch.anchor
    part=env.parts[name]
    p,q=part.get_world_pose()
    lever=quat_to_mat(q)@local
    point=p+lever
    v=part.get_linear_velocity()+np.cross(part.get_angular_velocity(),lever)
    force=patch.force(point,v,t)
    if patch.broken:
        env.bond_status="broken"
        env.event("glue_broken",peak_N=patch.peak)
    else:
        part._rigid_prim_view.apply_forces_and_torques_at_pos(forces=np.asarray([force],dtype=np.float32),positions=np.asarray([point],dtype=np.float32),is_global=True)

def pip_focus(env): return env.tcp()

def build_scene(A,spec,backdrop=True):
    X = spec['rack_x']
    blue=A.mat('RackBlue',(.08,.27,.47),.55)
    cream=A.mat('Vial',(.87,.86,.74),.55)
    teal=A.mat('Cap',(.12,.52,.52),.55)
    amber=A.mat('TargetCap',(.95,.42,.08),.55)
    dark=A.mat('Ink',(.12,.09,.06),.55)
    gray=A.mat('BenchGray',(.35,.39,.42),.65)
    yellow=A.mat('Paddle',(.90,.65,.18),.6)
    friction=A.pmat('polymer',.65,.48)
    def box(path,xyz,size,mat):
        A.box(path+'Visual',xyz,size,mat,0.)
        A.collider_box(path,xyz,size,friction,.0002)
    bench=S.ROOT+'/Bench'
    box(bench+'/Table',(.43,0,TABLE-.015),(.82,.82,.030),gray)
    A.collider_box(S.ROOT+'/Ground',(0,0,-.025),(20,20,.05),friction)
    S.add_station(A,spec,base_color=(.78,.80,.79),stripe=(.15,.55,.55),cabinet=True)
    for i,dx in enumerate([-.034,.034]):
        for j,dy in enumerate([-.024,.024]):
            box(bench+f'/Post{i}{j}',(X+dx,dy,TABLE+.029),(.008,.008,.058),blue)
    for y in (-.034,.034):
        box(bench+('/NearRail' if y<0 else '/FarRail'),(X+.060,y,TABLE+.046),(.224,.007,.008),gray)
    for i,sign in enumerate((-1,1)):
        box(bench+f'/LowerSide{i}',(X,sign*.044,TABLE+.021),(.104,.003,.042),teal)
        box(bench+f'/LowerEnd{i}',(X+sign*.052,0,TABLE+.021),(.003,.091,.042),teal)
    def slots(path,x,z):
        for i,dx in enumerate([-.0375,-.0125,.0125,.0375]):
            box(path+f'/Row{i}',(x+dx,0,z+.007),(.002,.052,.014),blue)
        for j,dy in enumerate([-.025,0,.025]):
            box(path+f'/Col{j}',(x,dy,z+.007),(.077,.002,.014),blue)
    slots(bench+'/Bottom',X,TABLE)
    tray=PARTS['tray']
    S.rigid(A,tray,(X,0,TABLE+.0692),0.,.061)
    box(tray+'/Floor',(0,0,0),(.080,.058,.010),blue)
    slots(tray,0,.005)
    box(tray+'/Arm',(-.033,-.046,.003),(.008,.040,.008),blue)
    box(tray+'/Tab',(-.033,-.067,-.033),(.008,.018,.070),blue)
    joint=UsdPhysics.PrismaticJoint.Define(A.stage,DECLARED_JOINTS[0])
    joint.CreateBody1Rel().SetTargets([tray])
    joint.CreateAxisAttr('X')
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(X,0,TABLE+.0692))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0,0,0))
    joint.CreateLowerLimitAttr(0.)
    joint.CreateUpperLimitAttr(.132)
    spring=UsdPhysics.DriveAPI.Apply(joint.GetPrim(),'linear')
    spring.CreateTypeAttr('force')
    spring.CreateTargetPositionAttr(0.)
    spring.CreateStiffnessAttr(spec['spring_N_per_m'])
    spring.CreateDampingAttr(3.)
    spring.CreateMaxForceAttr(3.)
    for tier,z in [('lower',0),('upper',.0743)]:
        for n,name in enumerate(NAMES[tier]):
            path=PARTS[name]
            S.rigid(A,path,(X+.025*(n//2-1),.0125*(2*(n%2)-1),TABLE+z+.0202),0.,.013)
            for section,h,radius,height,mat in [('Tube',0,.007,.04,cream),('Cap',.018,.009,.004,amber if name=='B7' else teal)]:
                mesh=A.prism(path+'/'+section,(0,0,h),radius,height,mat)
                A.make_collider(mesh,friction,.00015)
            if name=='B7':
                for i,line in enumerate([[(-4,-2),(-4,2),(-2,2),(-1,1),(-2,0),(-4,0),(-2,0),(-1,-1),(-2,-2),(-4,-2)],[(0,2),(3,2),(1,-2)]]):
                    A.curve(path+'/Mark'+str(i),[(a*.001,b*.001,.02015) for a,b in line],.00055,dark)
    for name,xyz,size,mass,mat in [
        ("block",(.29,-.13,TABLE+.0082),(.050,.032,.016),.065,blue),
        ("wood",(.34,.14,TABLE+.0062),(.062,.015,.012),.023,yellow),
        ("card",(.47,.15,TABLE+.0012),(.060,.038,.002),.006,cream)]:
        S.rigid(A,PARTS[name],xyz,0.,mass)
        box(PARTS[name]+"/Body",(0,0,0),size,mat)
    # Round stock lies horizontally on the worktop.
    S.rigid(A,PARTS["rod"],(.58,.14,TABLE+.0062),0.,.014)
    rod=A.prism(PARTS["rod"]+"/Body",(0,0,0),.006,.060,gray,axis="X")
    A.make_collider(rod,friction,.00015)
    for i,dx in enumerate((-.013,.013)):
        box(bench+f"/Rest{i}",(.28+dx,-.02,TABLE+.006),(.006,.036,.012),gray)
    bottle=PARTS["bottle"]
    S.rigid(A,bottle,(.28,-.02,TABLE+.0302),0.,.045)
    box(bottle+"/Body",(0,0,0),(.036,.036,.036),cream)
    nozzle=A.prism(bottle+"/Nozzle",(0,0,-.022),.0025,.008,teal)
    A.make_collider(nozzle,friction,.00015)
    return {}
def add_lights(A,spec):
    UsdLux.DomeLight.Define(A.stage,'/World/Lighting/Ambient').CreateIntensityAttr(500.)
    return S.add_rect_lights(A,[('Key',(1.,-.7,2.5),(1.2,.9),4800.,5600.),('Fill',(-.4,.4,2.3),(1.,1.),3000.,6200.)],(.45,0.,.94))

def CAMERAS(spec):
    return {'overview': MAIN_CAM, 'side': ((.7,-.56,1.16),(.455,0,.96),42.)}
