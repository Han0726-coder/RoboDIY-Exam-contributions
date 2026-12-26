"""Contact-driven meal preparation candidate. No runtime workpiece pose writes.

Loose containers and rigid egg proxies retain gravity. The only workpiece joint
is the publicly declared carton hinge. Formal validation and model admission are independently gated.
"""
import math
from pxr import UsdPhysics, PhysxSchema, Gf, UsdLux
from robodiy_sim import author as S
from scene_spec import make_spec, TASK_ID

PRACTICE_SEED=11
Q0=[0.,-.45,0.,-2.25,0.,1.85,.785,.03,.03]
MAIN_CAM=((1.35,-1.50,2.05),(.30,-.12,.98),30.)
PIP_OFF=(.16,-.18,.22)
PIP_FOCAL=36.
TITLE='Dock the egg tray'
GOAL='Place just the orange egg in the left tray cup, dock the tray under the shelf and store the closed carton with the other three eggs in their original cups.'
LEVEL='hard'
FOOTER='Rigid egg proxies · gravity and real contacts · declared carton hinge'
FOOTER_PILOT=FOOTER
INTRO_LINE='Tools optional; no required sequence or switch count. Keep three eggs in their original cups.'
TOOL_NAMES={'T00':'stock fingers'}
VARIANT_META={}
SEALABLE={}
FAST_CONTACTS=True
IK_SMOOTH=True
PARTS={n:S.ROOT+'/Parts/'+n for n in ['carton','lid','plate','egg_orange','egg_white','egg_blue','egg_green']}
DECLARED_JOINTS=[S.ROOT+'/CartonHinge']

def workspace(spec):
    return {'x':[-.80,.95],'y':[-.8,.85],'z':[.9,1.75]}

def public_inventory(open_set=True):
    return [{'id':'T00','name':'stock fingers','stroke_mm':80.,
             'printer':{'prints_max':3,'time_per_print_s':60.}}]

def build_scene(A,spec,backdrop=True):
    pm=A.pmat('containers',.55,.45)
    mu=spec['egg_friction']
    ep=A.pmat('egg_support',mu+.1,mu)
    cartonmat=A.mat('Carton',(.62,.45,.29),.8)
    platemat=A.mat('Plate',(.18,.48,.60),.6)
    colors=[(.95,.40,.07),(.91,.89,.81),(.12,.30,.83),(.16,.65,.25)]
    eggmats=[A.mat('Egg'+str(i),c,.65) for i,c in enumerate(colors)]
    bench=A.mat('Bench',(.27,.29,.30),.7)
    def box(path,c,size,mat=cartonmat,phys=pm):
        A.box(path+'Visual',c,size,mat,.001)
        A.collider_box(path,c,size,phys,.0001)
    # Physical rear-left notch clears the low tool station and inserted fork.
    box(S.ROOT+'/Bench/Right',(.54,.075,.8875),(.82,1.25,.025),bench)
    box(S.ROOT+'/Bench/Left',(-.26,-.125,.8875),(.78,.85,.025),bench)
    A.collider_box(S.ROOT+'/Ground',(0.,0.,-.025),(20.,20.,.05),pm)
    S.add_station(A,spec,base_color=(.78,.8,.79),stripe=(.18,.48,.60),cabinet=True)
    # Wide catch perimeter, no invisible out-of-bounds penalty or reset.
    for sign in (-1,1):
        if sign>0:box(S.ROOT+'/Catch/X'+str(sign),(.89,.06,.912),(.008,.912,.024),bench)
        if sign>0:box(S.ROOT+'/Catch/Y'+str(sign),(.49,.68,.912),(.81,.008,.024),bench)
    # Open retrieval bin with broad clearances. Rigid fixtures only, no latch/snap.
    b=spec['retrieval_box'];bx,by=b['center_xy'];ix,iy=b['inside_xy'];rim=b['rim_z'];w=b['wall_m']
    bm=A.mat('RetrievalBin',(.38,.47,.43),.8)
    box(S.ROOT+'/RetrievalBox/Floor',(bx,by,.894),(ix+2*w,iy+2*w,.012),bm)
    for sign in (-1,1):
        box(S.ROOT+'/RetrievalBox/X'+str(sign),(bx+sign*(ix/2+w/2),by,(.9+rim)/2),(w,iy+2*w,rim-.9),bm)
        box(S.ROOT+'/RetrievalBox/Y'+str(sign),(bx,by+sign*(iy/2+w/2),(.9+rim)/2),(ix,w,rim-.9),bm)
    for name,mat,size in [('carton',cartonmat,spec['carton_inside_size']),('plate',platemat,spec['plate_inside_size'])]:
        root=PARTS[name]
        S.rigid(A,root,spec[name+'_initial'],0.,.18)
        sx,sy=size
        box(root+'/Floor',(0.,0.,0.),(sx,sy,.008),mat)
        wall_h=.064 if name=='carton' else .04
        wall_z=.028 if name=='carton' else .016
        for sign in (-1,1):
            box(root+'/WallX'+str(sign),(sign*(sx/2+.004),0.,wall_z),(.008,sy+.016,wall_h),mat)
            box(root+'/WallY'+str(sign),(0.,sign*(sy/2+.004),wall_z),(sx,.008,wall_h),mat)
        # Raised broad handles keep native fingers clear of rims and the lid.
        if name=='plate':
            # Feet preserve an actual open underside for a supporting fork.
            for side in (-1,1):
                box(root+'/Foot'+str(side),(side*.103,0.,-.013),(.014,.17,.018),mat)
        else:
            box(root+'/Handle',(.175,0.,.065),(.044,.06,.012),mat)
            for sign in (-1,1):
                box(root+'/HandleFoot'+str(sign),(.15,sign*.025,.008),(.06,.01,.016),mat)
                box(root+'/HandlePost'+str(sign),(.175,sign*.025,.035),(.012,.01,.06),mat)
        if name=='carton':
            # 48 mm underside clearance. Feet belong to the free carton.
            # No added joint, constraint, pose write, magnetic or adhesive support.
            feet=spec['carton_support_feet']
            for xi,x in enumerate(feet['x_centres']):
                for yi,y in enumerate(feet['y_centres']):
                    box(root+'/SupportFoot'+str(xi)+str(yi),
                        (x,y,feet['z_centre']),feet['size'],mat)
        if name=='carton':
            # Symmetric broad extraction handle; no hook-size slot or latch.
            box(root+'/LeftHandle',(-.175,0.,.065),(.044,.06,.012),mat)
            for sign in (-1,1):
                box(root+'/LeftHandleFoot'+str(sign),(-.15,sign*.025,.008),(.06,.01,.016),mat)
                box(root+'/LeftHandlePost'+str(sign),(-.175,sign*.025,.035),(.012,.01,.06),mat)
        dividers=[0.] if name=='carton' else [0.]
        for i,x in enumerate(dividers):
            box(root+'/Divider'+str(i),(x,0.,.012),(.006,sy,.024),mat)
        # Shallow physical cup ramps retain rolling eggs without a grasp latch.
        # The wide mouth permits ordinary vertical approach and recovery.
        slots=spec['carton_slots'] if name=='carton' else spec['plate_slots']
        for i,(cx,cy,_) in enumerate(slots):
            for axis in (0,1):
                for sign in (-1,1):
                    points=[]
                    for cross in (-.035,.035):
                        for distance,z in [(.014,.004),(.035,.016),(.035,.003),(.014,.003)]:
                            xy=[cx,cy];xy[axis]+=sign*distance;xy[1-axis]+=cross
                            points.append((*xy,z))
                    q=A.hull(root+'/Cup'+str(i)+'A'+str(axis)+'S'+str(sign),points,mat)
                    A.make_collider(q,pm,.0001)
    # Fixed delivery shelf: real roof/back/side collisions; front stays open.
    shelf=spec['delivery_shelf'];sx,sy=shelf['center_xy'];roof=shelf['roof_underside_z'];ix,iy=shelf['inside_xy']
    box(S.ROOT+'/Shelf/Roof',(sx,sy,roof+.006),(ix+.024,iy+.024,.012),platemat)
    for sign in (-1,1):
        box(S.ROOT+'/Shelf/Side'+str(sign),(sx+sign*(ix/2+.006),sy,(.9+roof)/2),(.012,iy+.024,roof-.9),platemat)
    box(S.ROOT+'/Shelf/Back',(sx,sy+iy/2+.006,(.9+roof)/2),(ix,.012,roof-.9),platemat)
    h=spec['lid_hinge_local'];c=spec['carton_initial']
    S.rigid(A,PARTS['lid'],[c[i]+h[i] for i in range(3)],0.,.06)
    box(PARTS['lid']+'/Panel',(0.,-.126,0.),(.296,.252,.006),cartonmat)
    box(PARTS['lid']+'/Handle',(0.,-.27,.016),(.065,.035,.026),cartonmat)
    j=UsdPhysics.RevoluteJoint.Define(A.stage,DECLARED_JOINTS[0])
    j.CreateBody0Rel().SetTargets([PARTS['carton']]);j.CreateBody1Rel().SetTargets([PARTS['lid']])
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*h));j.CreateLocalPos1Attr().Set(Gf.Vec3f(0,0,0))
    j.CreateAxisAttr('X');j.CreateLowerLimitAttr(-115.);j.CreateUpperLimitAttr(0.)
    j.CreateCollisionEnabledAttr(True)
    for i,name in enumerate(spec['egg_names']):
        local=spec['carton_slots'][i]
        S.rigid(A,PARTS[name],[c[k]+local[k] for k in range(3)],0.,.055)
        # Convex ellipsoid proxy, supported by the real compartment floor.
        pts=[]
        for a in range(1,12):
            theta=math.pi*a/12
            for b in range(24):
                phi=2*math.pi*b/24
                pts.append((spec['egg_radii'][0]*math.sin(theta)*math.cos(phi),spec['egg_radii'][1]*math.sin(theta)*math.sin(phi),spec['egg_radii'][2]*math.cos(theta)))
        pts.extend([(0.,0.,spec['egg_radii'][2]),(0.,0.,-spec['egg_radii'][2])])
        # Disclosed flat-bottom rigid proxy for stable seating; no shell fracture.
        pts=[(x,y,max(z,-.020)) for x,y,z in pts]
        q=A.hull(PARTS[name]+'/ShellProxy',pts,eggmats[i]);A.make_collider(q,ep,.0001)
    # Destination patches are purely visible markings, never physical snap zones.
    for name,xy,size,mat in [('Store',spec['carton_storage_xy'],(.29,.21),cartonmat),('Deliver',spec['plate_delivery_xy'],(.23,.19),platemat)]:
        A.box(S.ROOT+'/Mark/'+name,(*xy,.9001),(*size,.00015),mat,.00001)
    return {'commissioning_only':bool(spec.get('commissioning_only',False)),'declared_joints':DECLARED_JOINTS,'gravity_enabled_for_all_parts':True}

def add_lights(A,spec):
    d=UsdLux.DomeLight.Define(A.stage,'/World/Lighting/Ambient');d.CreateIntensityAttr(500.)
    return S.add_rect_lights(A,[('Key',(1.,-.7,2.5),(1.2,.9),4800.,5600.),('Fill',(-.4,.4,2.3),(1.,1.),3000.,6200.)],(.48,0.,.94))

def name_of(path):
    return 'retrieval_box' if '/RetrievalBox/' in path else 'delivery_shelf' if '/Shelf/' in path else 'catch_tray' if '/Catch/' in path else 'bench' if '/Bench/' in path else None

def extra_state(env):
    return {'commissioning_only':bool(env.spec.get('commissioning_only',False))}

def privileged_observation(env):
    return {'objects':{n:env.part_state(n) for n in PARTS},'fixtures':{k:env.spec[k] for k in ('retrieval_box','delivery_shelf','station','carton_slots','plate_slots','lid_hinge_local','carton_storage_xy','plate_delivery_xy','egg_radii','plate_inside_size','carton_inside_size','requested','retained')}}

def hud(env):
    return GOAL

def pip_focus(env):
    return env.tcp()


def post_build(H, spec):
    # Release v1: report contacts on all robot rigid links, matching validated controls.
    # No collider, mass, joint, actuator or control threshold changes.
    paths=[]
    for prim in H['stage'].Traverse():
        if str(prim.GetPath()).startswith('/World/Franka/') and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
            paths.append(str(prim.GetPath()))
    return {'arm_contact_diagnostic': True, 'reported_links': paths}

def CAMERAS(spec):
    # The agent's overview is a little wider than the video's: storage mark and shelf are whole in it for every seed.
    return {'overview':(*MAIN_CAM[:2],26.), 'bin':((.8,-.65,1.62),(.45,-.43,.95),32.), 'shelf':((.78,-.32,1.21),(.62,.44,.94),33.)}
