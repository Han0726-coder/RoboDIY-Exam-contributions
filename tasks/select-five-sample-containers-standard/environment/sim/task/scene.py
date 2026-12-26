"""Select a spatially distributed batch from a filled rack.

The lab furniture, backdrop and lighting are adapted from RoboDIY Exam's
tube-from-the-full-rack under CC BY 4.0. Both grids, selection and sample
bodies are new. All 25 containers are dynamic. There is no retention joint.
"""
import numpy as np
from robodiy_sim import author as S

TASK_ID = "select-five-sample-containers"
TITLE = "Select five sample containers"
GOAL = "Transfer all five red-capped containers together to the receiving rack without moving the blue-capped containers."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BENCH_Z = BT = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((1.22, -.62, 1.54), (.40, .0, .865), 26.)
PIP_OFF = (.19, -.18, .19)
PIP_FOCAL = 37.
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True
INTRO_LINE = "Five recessed handles and two analyzer banks"
FOOTER = "All containers are free bodies. Fill mass is hidden."
NAMES = tuple(f"sample_{i:02d}" for i in range(25))
PARTS = {n: ROOT+"/Samples/"+n for n in NAMES}
SEALABLE = {n: True for n in NAMES}
DECLARED_JOINTS = []


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    def pick(a,b):
        return round(float(rng.uniform(a,b)),6)
    # The split receiver has two banks with different capacities. The rack
    # orientation and the end occupied by the larger bank vary independently.
    axis = int(rng.integers(2))
    long_end = int(rng.choice([-1,1]))
    pitch = pick(.047,.048)
    gap = pick(.0355,.036) if rng.integers(2) else pick(.0575,.058)
    source = [pick(.393,.417), pick(.155,.175)]
    receiver = [pick(.393,.417), pick(-.187,-.169)]
    # One selected sample on each line along the split axis. Distribute
    # their transverse positions and keep at least one inside the rack.
    while True:
        inner,outer,end = (int(x) for x in rng.integers(5,size=3))
        if max(inner,outer,end)-min(inner,outer,end)>=3 and (0<inner<4 or 0<outer<4):
            break
    positions = [outer,inner,inner,outer,end]
    if long_end<0:
        positions.reverse()
    cut = 2 if long_end>0 else 3
    wells,targets,seats,openings = {},[],{},{}
    for i,n in enumerate(NAMES):
        index = [i%5,i//5]
        delta = [(j-2)*pitch for j in index]
        wells[n] = [round(c+u,6) for c,u in zip(source,delta)]
        openings[n] = -1 if index[axis]<cut else 1
        if index[1-axis] == positions[index[axis]]:
            targets.append(n)
            delta[axis] += (-.5 if index[axis]<cut else .5)*gap
            seats[n] = [round(c+u,6) for c,u in zip(receiver,delta)]
    return dict(task=TASK_ID, seed=int(seed), units="m", worktop_z=BT,
                # The arm may change its posture above clear_top_z when nothing touches the tool, as at the start of
                # a lift with the hooks still free. The containers then hang 64 mm below it; the caps end at BT+.092.
                robot_base=[0.,0.,BT+.012], clear_top_z=BT+.18,
                station=dict(center_xy=[-.02,-.60],top_z=BT+.32,opening=[.38,.27],depth=.27),
                targets=targets,source=source,receiver=receiver,wells=wells,seats=seats,pitch=pitch,
                split_axis=axis,split_after=cut,bank_gap=gap,
                floor_z=BT+.007,deck_z=BT+.052,body_h=.060,cap_h=.025,
                body_r=.010,openings=openings,source_width=.025,receiver_width=.030,
                fill_mass_kg={n:pick(.018,.032) for n in NAMES},hidden=["fill_mass_kg"])


def workspace(spec):
    return {"x":[-.35,.95],"y":[-.80,.85],"z":[.795,1.55]}


def add_backdrop(A, spec):
    """Visual-only molecular-biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles,
    a benchtop centrifuge and a pipette stand. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/ReagentShelf", (X0 + 0.12, 1.30, 1.30), (0.22, 0.70, 0.02), shelf, .003)
    for i in range(7):
        col = [(.55, .30, .10), (.85, .85, .80), (.20, .35, .70), (.80, .75, .20)][i % 4]
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2, opacity=None), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    # centrifuge (right corner of the bench) and pipette stand (left corner): visual only
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Stool", "stool_a01", (1.25, -0.95), 30.0), ("Bin", "trashcan_a02", (1.35, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def add_bench(A, spec):
    """Epoxy lab bench (x -0.34..0.80, y -0.42..0.78; the tool station stands beyond its -y end) with white cabinets,
    the robot on a riser plate."""
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05)
    frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.42, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.30, 0.0, 0.30, 0.60)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BENCH_Z - 0.16), (0.006, 0.26, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def handle_boxes(spec, name):
    """Box centres and sizes in each container's local frame, in metres."""
    axis = spec["split_axis"]
    side = spec["openings"][name]
    def piece(cross, along, z, w, depth, h):
        c = [cross, side*along, z]
        size = [w, depth, h]
        if axis == 0:
            c[0], c[1] = c[1], c[0]
            size[0], size[1] = size[1], size[0]
        c = [v*.001 for v in c]
        c[2] += .5*spec["body_h"]
        return {"center":c, "size":[v*.001 for v in size]}
    return {"SideA":piece(-6.9,0,11,1.8,12,22),
            "SideB":piece(6.9,0,11,1.8,12,22),
            "Back":piece(0,-5,11,12,2,22),
            "Lip":piece(0,5,20,12,2,4),
            "Crown":piece(0,-2,23.5,15.6,8,3),
            "Stripe":piece(0,4,23.5,15.6,4,3)}


def add_task(A,spec):
    steel = A.mat("SourceSteel",(.20,.30,.36),.42,.22)
    gold = A.mat("ReceiverGold",(.92,.61,.13),.4,.14)
    seat = A.mat("Seat",(.036,.049,.081),.6)
    sample = A.mat("Sample",(.91,.93,.97),.33)
    red = A.mat("RedCap",(.94,.027,.017),.32)
    blue = A.mat("BlueCap",(.015,.24,.9),.35)
    rack_pm = A.pmat("RackPolymer",.36,.27)
    sample_pm = A.pmat("ContainerPolymer",.48,.38)

    def box(path, pos, size, mat):
        A.box(path,pos,size,mat,.0003)
        A.collider_box(path+"Col",pos,size,rack_pm,.00018)

    pitch = spec["pitch"]
    floor = spec["floor_z"]
    height = spec["deck_z"]-floor
    zmid = floor+height/2
    # Each bank has a real floor, independent end walls and full-depth
    # plugged cells. The gap between the banks is open down to the bench.
    def bank(path,center,nx,ny,width,mat):
        cx,cy=center
        box(path+"/Floor",(cx,cy,(BT+floor)/2),(nx*pitch,ny*pitch,floor-BT),seat)
        def edge(k,n):
            thick=(pitch-width)*(.5 if k in (0,n) else 1.)
            return (k-n/2)*pitch+(.5*thick if k==0 else -.5*thick if k==n else 0.),thick
        for k in range(nx+1):
            dx,thick=edge(k,nx)
            box(path+f"/Rib{k}",(cx+dx,cy,zmid),(thick,ny*pitch,height),mat)
        for k in range(ny+1):
            dy,thick=edge(k,ny)
            for col in range(nx):
                box(path+f"/Web{k}_{col}",(cx+(col-(nx-1)/2)*pitch,cy+dy,zmid),
                    (width,thick,height),mat)
    bank(ROOT+"/source",spec["source"],5,5,spec["source_width"],steel)
    axis=spec["split_axis"]
    cut=spec["split_after"]
    width=spec["receiver_width"]
    for start,end,side in [(0,cut,-1),(cut,5,1)]:
        path=ROOT+("/receiver/Low" if side<0 else "/receiver/High")
        center=list(spec["receiver"])
        center[axis]+=((start+end-5)*pitch+side*spec["bank_gap"])/2
        shape=[5,5]
        shape[axis]=end-start
        bank(path,center,*shape,width,gold)
        for i,n in enumerate(NAMES):
            index=[i%5,i//5]
            if n in spec["targets"] or not start<=index[axis]<end:
                continue
            xy=[c+(j-2)*pitch for c,j in zip(spec["receiver"],index)]
            xy[axis]+=side*spec["bank_gap"]/2
            box(path+"/Plug_"+n,(*xy,zmid),(width,width,height),gold)
    for n,(x,y) in spec["wells"].items():
        body = PARTS[n]
        S.rigid(A,body,[x,y,floor+spec["body_h"]/2+.0001],0.,spec["fill_mass_kg"][n])
        stem = A.prism(body+"/body",(0.,0.,0.),spec["body_r"],spec["body_h"],sample,40)
        A.make_collider(stem,sample_pm,.00018)
        for label, shape in handle_boxes(spec,n).items():
            mat = sample if label=="Stripe" else (red if n in spec["targets"] else blue)
            path = body+"/"+label
            A.box(path,shape["center"],shape["size"],mat,.00012)
            A.collider_box(path+"Col",shape["center"],shape["size"],sample_pm,.00018)
    return {"moving":list(NAMES),"rack_count":3}


def privileged_observation(env):
    s = env.spec
    objects = {}
    for name in NAMES:
        pose = env.part_state(name)
        objects[name] = dict(pos=list(pose["pos"]),quat_wxyz=list(pose["quat_wxyz"]),
                             size=[2*s["body_r"],2*s["body_r"],s["body_h"]+s["cap_h"]],
                             body_radius_m=s["body_r"],body_height_m=s["body_h"],
                             cap_boxes_local_m=handle_boxes(s,name),cap_height_m=s["cap_h"],
                             cap_color="red" if name in s["targets"] else "blue")
    return {"objects":objects,"fixtures":{k:s[k] for k in (
        "robot_base","worktop_z","station","source","receiver","wells","seats","pitch",
        "floor_z","deck_z","source_width","receiver_width","split_axis","split_after","bank_gap")}}


def CAMERAS(spec):
    return {"overview":MAIN_CAM,
            "end_view":((.405,.717,.924),(.405,.165,.871),23.),
            "source":((.405,.165,1.45),(.405,.166,.85),23.),
            "receiver":((.405,-.178,1.45),(.405,-.177,.85),22.),
            "profile":((.94,.165,.922),(.40,.165,.84),23.)}


def name_of(p):
    if "/source/Floor" in p: return "source_floor"
    if "/receiver/" in p and "/Floor" in p: return "receiver_floor"
    if "/source/" in p: return "source"
    if "/receiver/" in p: return "receiver"
    if "/Bench/" in p: return "bench"
    return None


def extra_state(env):
    return {}


def public_inventory(open_set=True):
    return [dict(id="T00",name="stock fingers",kind="parallel_jaw",notes="Franka Hand, 0-80 mm opening")]
