"""Raised horizontal tube and preassembled rack, both free gravity bodies.

No runtime body pose writes, attachment joints, collision switches or stage gates.
Preassembled rack and free tube. Brush actual inner-wall stains using recorded contacts and strokes.
"""
import math
import numpy as np
from pxr import UsdGeom, UsdPhysics, PhysxSchema, Gf, UsdLux
from robodiy_sim import author as S
from rack_spec import make_spec, TASK_ID
from brushing_contract import Coverage, cells
from support import state_predicates

Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((1.25, -.9, 1.65), (.43, .04, .96), 32.)
PIP_OFF = (.16, -.22, .16)
PIP_FOCAL = 36.
LEVEL = 'hard'
TITLE = 'Place the tube and clean its inner wall'
GOAL = 'Leave the tube upright, released and supported in the rack with the marked inner-wall regions clean and the cleaning tool fully withdrawn.'
FOOTER = 'Tube placement and inner-wall cleaning'
FOOTER_PILOT = FOOTER
INTRO_LINE = 'The tube starts horizontal in two passive cradles. Tool design and choice are open.'
TOOL_NAMES = {'T00': 'stock fingers'}
VARIANT_META = {}
SEALABLE = {}
DECLARED_JOINTS = []
FAST_CONTACTS = True
PARTS = {n: S.ROOT+'/Parts/'+n for n in ('rack', 'tube')}

def workspace(spec):
    return {'x': [-.35, .95], 'y': [-.8, .85], 'z': [.9, 1.75]}

def public_inventory(open_set=True):
    return [{'id': 'T00', 'name': 'stock fingers', 'stroke_mm': 80., 'printer': {'prints_max': 3, 'time_per_print_s': 60.}}]

def build_scene(A, spec, backdrop=True):
    bench = A.mat('Bench', (.22, .24, .25), .6)
    steel = A.mat('RackSteel', (.32, .36, .4), .3, .8)
    blue = A.mat('RackBlue', (.06, .25, .52), .45, .3)
    orange = A.mat('LockKeys', (.85, .33, .05), .5)
    glass = A.mat('TubeGlass', (.65, .85, .9), .3, opacity=.35)
    pm = A.pmat('rack', .55, .45)
    tg = A.pmat('glass', .55, .45)
    offset = .0001
    A.box(S.ROOT+'/Bench/Top', (.25, -.05, .8875), (1.2, 1., .025), bench, .001)
    A.collider_box(S.ROOT+'/Bench/Col', (.25, -.05, .8875), (1.2, 1., .025), A.pmat('bench', .6, .5))
    A.collider_box(S.ROOT+'/Ground', (0., 0., -.025), (20., 20., .05), pm)
    S.add_station(A, spec, base_color=(.9, .9, .88), stripe=(.15, .4, .6), cabinet=True)

    def body(name, pos, mass, quat=None):
        # New task: rack is one preassembled free gravity body from initialization.
        # Child geometry transforms are authored once before reset, never at runtime.
        if name == 'base':
            root = PARTS['rack']
            S.rigid(A, root, pos, 0., spec['rack']['assembled_mass_kg'])
        elif name in ('post_left', 'post_right', 'crossbar'):
            root = PARTS['rack']+'/'+name
            prim = UsdGeom.Xform.Define(A.stage, root).GetPrim()
            x = UsdGeom.Xformable(prim)
            if name == 'crossbar':
                local = [0., 0., spec['rack']['crossbar_bottom_above_bench']]
            else:
                side = -1 if name == 'post_left' else 1
                local = [side*spec['rack']['post_pitch']/2, 0., spec['rack']['socket_floor_above_bench']]
            x.AddTranslateOp().Set(Gf.Vec3d(*local))
        elif name == 'tube':
            root = PARTS['tube']
            S.rigid(A, root, pos, 0., mass)
            if quat:
                x = UsdGeom.Xformable(A.stage.GetPrimAtPath(root))
                x.AddOrientOp().Set(Gf.Quatf(quat[0], Gf.Vec3f(*quat[1:])))
        else:
            raise ValueError(name)
        return root

    def box(root, name, center, size, material=blue, physics=pm):
        A.box(root+'/'+name+'Visual', center, size, material, .0002)
        A.collider_box(root+'/'+name, center, size, physics, offset)

    def ring(root, name, rin, rout, z0, z1, material, physics, n=48):
        shapes = S.ring_colliders(A, root+'/'+name, (0., 0.), rin, rout, z0, z1, physics, n=n, visual_mat=material)
        for prim in shapes:
            PhysxSchema.PhysxCollisionAPI.Apply(prim).CreateContactOffsetAttr(offset)

    def tapered_ring(root,name,rin0,rin1,rout,z0,z1,material,physics,n=48):
        half=math.pi/n
        for k in range(n):
            angle=2*math.pi*k/n;points=[]
            for da in (-half,half):
                c,ss=math.cos(angle+da),math.sin(angle+da)
                for z,rin in ((z0,rin0),(z1,rin1)):
                    for rr in (rin/math.cos(half),rout):points.append([rr*c,rr*ss,z])
            prim=A.hull(root+'/'+name+'/Seg%02d'%k,points,material);A.make_collider(prim,physics,offset)

    def square_sleeve(root,name,cx,rin0,rin1,rx,ry,z0,z1,material,physics):
        for side in (-1,1):
            points=[]
            for z,rin in ((z0,rin0),(z1,rin1)):
                for x in (side*rin,side*rx):
                    for y in (-ry,ry):points.append([cx+x,y,z])
            q=A.hull(root+'/'+name+'X'+str(side),points,material);A.make_collider(q,physics,offset)
            points=[]
            for z,rin in ((z0,rin0),(z1,rin1)):
                for x in (-rin,rin):
                    for y in (side*rin,side*ry):points.append([cx+x,y,z])
            q=A.hull(root+'/'+name+'Y'+str(side),points,material);A.make_collider(q,physics,offset)

    cx, cy = spec['rack']['center_xy']
    root = body('base', [cx, cy, .9], 4.49)
    box(root, 'Plate', (0., 0., .005), (.26, .22, .01), steel)
    # Raised socket collars: a 10-mm plate cannot contain an 18-mm-deep hole.
    for i,x in enumerate((-.05,.05)):
        box(root,'SocketFloor'+str(i),(x,0.,.011),(.038,.038,.002),steel)
        square_sleeve(root,'SocketCore'+str(i),x,.013,.013,.019,.019,.012,.027,steel,pm)
        square_sleeve(root,'SocketLead'+str(i),x,.013,.015,.019,.019,.027,.030,steel,pm)
    box(root, 'CupFloor', (0., 0., .012), (.050, .050, .004), steel)
    ring(root, 'Cup', .020, .025, .014, .023, steel, pm)
    tapered_ring(root,'CupLeadIn',.020,.022,.025,.023,.026,steel,pm)

    # Posts start upright on the table. Cross-key holes are modeled as open spaces.
    for n, x in (('post_left', .29), ('post_right', .65)):
        root = body(n, [x, -.22, .9004], .15)
        box(root,'Tenon',(0.,0.,.009),(.02,.02,.018))
        box(root,'Shaft',(0.,0.,.072),(.032,.032,.108))
        box(root,'TopPeg',(0.,0.,.136),(.02,.02,.020))

    root = body('crossbar', [.48, -.36, .9084], .18)
    ring(root, 'TubeOpening', .022, .028, 0., .012, blue, pm)
    for side in (-1,1):
        x=side*.05
        square_sleeve(root,'PegCore'+str(side),x,.013,.013,.020,.025,.003,.012,blue,pm)
        square_sleeve(root,'PegLead'+str(side),x,.014,.013,.020,.025,0.,.003,blue,pm)
        box(root,'Arm'+str(side),(side*.0325,0.,.006),(.013,.016,.012))
    for xx,yy in ((-.025,-.024),(-.025,.024),(.025,.024),(.037,-.058)):
        box(root,'Foot%d_%d'%(int(xx*1000),int(yy*1000)),(xx,yy,-.004),(.006,.006,.008))
    box(root,'FrontStandBrace',(.037,-.0415,.002),(.006,.033,.004))

    t = spec['tube']
    root = body('tube', t['initial_center'], t['mass_kg'], t['initial_quat_wxyz'])
    working_radius = spec['working_bore_radius_m']
    ring(root, 'Wall', working_radius, .017, -.092, .064, glass, tg, n=64)
    tapered_ring(root, 'MouthTransition', working_radius, t['mouth_radius'], .017, .064, .074, glass, tg, n=64)
    ring(root, 'Mouth', t['mouth_radius'], .017, .074, .095, glass, tg, n=64)
    bottom = A.prism(root+'/Bottom', (0., 0., -.0935), .017, .003, glass, n=64)
    A.make_collider(bottom, tg, offset)
    # The two V supports are tangent to the cylinder and leave its middle exposed.
    cradle = spec['initial_cradles']
    x_center, _, z_center = t['initial_center']
    tangent_intercept = z_center - math.sqrt(2) * t['outer_radius']
    for index, y_center in enumerate(cradle['y_centers_m']):
        half_width = cradle['width_m'] / 2
        for side in (-1, 1):
            vertices = [
                (x_center + side * x, y, z)
                for x in (cradle['inner_x_m'], cradle['outer_x_m'])
                for y in (y_center - half_width, y_center + half_width)
                for z in (spec['worktop_z'], tangent_intercept + x)
            ]
            path = f'{S.ROOT}/Cradles/Support{index}_{side}'
            A.hull(path + 'Visual', vertices, steel)
            collider = A.hull(path + 'Col', vertices)
            A.make_collider(collider, pm, offset)
            UsdGeom.Imageable(collider).MakeInvisible()
    soil = A.mat('InnerWallSoil', (.64, .22, .035), .9)
    for cell in cells(working_radius):
        path = PARTS['tube']+'/Soil/Cell%02d'%cell['id']
        prim = UsdGeom.Xform.Define(A.stage, path).GetPrim()
        xf = UsdGeom.Xformable(prim)
        radius = working_radius - .00025
        theta = cell['theta']
        xf.AddTranslateOp().Set(Gf.Vec3d(radius*math.cos(theta), radius*math.sin(theta), cell['point'][2]))
        xf.AddRotateZOp().Set(math.degrees(theta))
        # Visual stain only: no collider, rigid body, forces or attachment.
        A.box(path+'/Visual', (0.,0.,0.), (.0003,.0035,.004), soil, .00005)
    return {'task_parts': list(PARTS), 'declared_joints': DECLARED_JOINTS}

def add_lights(A, spec):
    lights=S.add_rect_lights(A, [('Key', (1., -.7, 2.6), (1.2, .9), 5200., 5600.), ('Fill', (-.4, .4, 2.4), (1., 1.), 3600., 6200.)], (.4, 0., 1.))
    dome=UsdLux.DomeLight.Define(A.stage, '/World/Lighting/Ambient')
    dome.CreateColorAttr(Gf.Vec3f(.92,.96,1.))
    dome.CreateIntensityAttr(450.)
    lights['ambient']={'color':[.92,.96,1.],'intensity':450.}
    return lights

def name_of(path):
    if '/Bench/' in path: return 'bench'
    if '/Cradles/' in path: return 'initial_cradle'
    return None

def on_contact_wants(n0,n1):
    return 'tube' in (n0,n1)

def on_contact(env,n0,n1,points):
    # Read-only raw contact observations. No forces, poses, or drive targets are changed.
    if not points:return
    other=n1 if n0=='tube' else n0
    if not hasattr(env,'_tube_contact_buffer'):env._tube_contact_buffer={}
    tick=round(float(env.world.current_time),6);key=(tick,other)
    if key not in env._tube_contact_buffer:
        pos,q=env.parts['tube'].get_world_pose();w,x,y,z=map(float,q)
        r=np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                    [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                    [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
        env._tube_contact_buffer[key]={'t':tick,'other':other,'normal_N':None,'normal_not_reported_by_hook':True,'impulse_norm_N':0.,'local_points_m':[],
             'tool_tcp_in_tube_frame_m':((env.tcp()-np.asarray(pos))@r).tolist(),
             'tube_pos_m':np.asarray(pos).tolist(),'tube_quat_wxyz':list(map(float,q))}
    sample=env._tube_contact_buffer[key]
    sample['mounted_tool']=env.tool
    sample['printed_mount']=getattr(env,'printed',{}).get(env.tool,{}).get('mount')
    pos=np.asarray(sample['tube_pos_m']);w,x,y,z=sample['tube_quat_wxyz']
    r=np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
    for point,impulse in points:
        imp=np.asarray(impulse,dtype=float)
        sample['impulse_norm_N']+=float(np.linalg.norm(imp))*240.
        sample['local_points_m'].append(((np.asarray(point)-pos)@r).tolist())

def extra_state(env):
    samples = list(getattr(env, '_tube_contact_buffer', {}).values())
    env._tube_contact_buffer = {}
    now = round(float(env.world.current_time), 5)
    if not hasattr(env, '_brush_coverage'):
        env._brush_coverage = Coverage(env.spec['working_bore_radius_m'])
        env._placed_since = None
        env._placed_at = None
        env._hidden_soil = set()
    states = state_predicates({
        'parts': {name: env.part_state(name) for name in PARTS},
        'attached': env.attached,
        'contacts': {pair: {'F': round(value['force_max_N'], 3)}
                     for pair, value in env.contact_tick.items()},
    })
    released = all(states.values())
    supported = all(value for key, value in states.items() if key != 'all_workpieces_released')
    supported = supported and env.attached is None
    if env._placed_at is None:
        if released:
            if env._placed_since is None:env._placed_since=now
            if now-env._placed_since>=2.:env._placed_at=now
        else:env._placed_since=None
    for sample in sorted(samples, key=lambda x: x['t']):
        env._brush_coverage.feed(sample, env._placed_at, supported=supported)
    for k in env._brush_coverage.cleaned-env._hidden_soil:
        prim=env.stage.GetPrimAtPath(PARTS['tube']+'/Soil/Cell%02d'%k)
        if prim.IsValid():UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
        env._hidden_soil.add(k)
    return {
            'raw_tube_contact_samples':samples,'placement_released_now':released,
            'placement_released_checkpoint_t':env._placed_at,**env._brush_coverage.state()}


def privileged_observation(env):
    return {'objects': {n: env.part_state(n) for n in PARTS},
            'fixtures': {'rack': env.spec['rack'], 'tube': env.spec['tube']}}

def hud(env): return TITLE
def pip_focus(env): return env.tcp()
