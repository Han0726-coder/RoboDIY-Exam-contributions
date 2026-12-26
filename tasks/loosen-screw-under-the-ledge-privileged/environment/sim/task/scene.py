"""Scene of `loosen-screw-under-the-ledge`: a hex-head screw in a bracket plate, with a cantilevered ledge close above it.

Coordinates: metres, Z up, the robot on a pedestal beside a machine table (top z = 0.70). The screw's axis is +z and
the space above it is free of obstacles in the usual sense -- nothing is in the way of a thin shaft. What is in the
way is the LEDGE: a steel shelf cantilevered over the screw, whose underside sits HEADROOM (published, 38 mm)
above the screw's head, and a WALL across a channel on the shelf's open side.

Why that blocks a straight driver, and a side wall would not. A wall beside the screw stops nothing: a shaft is thin,
and the hand simply stands above the wall's top, which is how a recessed fastener is normally reached (a long thin
socket down a pocket, the hand above its mouth). The binding constraint here is vertical. The Franka's fingertips sit
113 mm below the wrist flange, so a driver used on the screw's own axis needs at least that much clear height above
the head before the hand begins. The ledge leaves 30-46 mm. A longer shaft does not help; it only drives the hand
further into the ledge. The way through is a tool that does not keep its grip on the screw's axis: a right-angle
driver whose bit stands in the headroom and whose shaft runs out from under the ledge, where the hand can hold it.

MEASURE THEN PRINT, AND WHY IT TAKES TWO HIDDEN NUMBERS. What must be chosen is the driver's ARM: the distance
from the bit, which stands on the screw's axis, out to the point where the hand holds the tool. Two hidden lengths
bound it, one from each side:
  REACH   how far the shelf's near edge reaches past the screw. The arm must be LONGER, or the hand is still under
          the shelf. Also, the grip point rounds the shelf's CORNER, not its edge, so the real floor is
          hypot(reach, half-width) + the hand's half width
  CHANNEL the clear distance from that edge across to the wall. The arm must be SHORTER than reach + channel, or the
          hand fouls the wall
A SINGLE hidden bound would not force a measurement. The first version of this scene hid the headroom and bounded
the bit's length from above only: its floor was a published length, so the shortest legal bit cleared every seed and
nothing had to be measured. The intersection of the per-seed windows must be EMPTY, which is asserted in the scene's
own test, not merely argued here. Both numbers are measurable by guarded stops: one horizontal probe onto the
shelf's edge, one onto the wall. Both are hidden, because publishing the channel would give the reach away by
subtraction from the wall's position.

Declared mechanism: the thread. The screw is the link of a fixed-base articulation; a revolute joint about its axis
has an angular drive with zero stiffness, high damping and a torque limit equal to the thread's friction torque, and
a one-sided joint limit 0.3 deg past the seat in the tightening direction. There is NO axial travel: a pitch is not
modelled, so the screw turns in place and the verifier judges turns, never removal.

SCENE INVARIANT (load-bearing, do not violate in a later edit): NOTHING may stand above the screw's axis within
113 mm of the head except the ledge itself, and the ledge must stay a cantilever carried at one end only. Give the
ledge a second support and the shaft can no longer sweep; take the ledge away and a straight driver solves the task.
"""
from __future__ import annotations
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

ROOT = S.ROOT                                # every task prim lives under /World/Cell

TASK_ID = "loosen-screw-under-the-ledge"
TITLE = 'Loosen the screw under the ledge'
GOAL = "Turn the hex-head screw in the bracket plate one full turn in its loosening direction."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = ("Tool change and 3D print = assumed black-box service · thread = declared joint with a friction torque, "
          "no axial travel · the ledge is a cantilever carried at one end")

# ---------------------------------------------------------------------------------------------- geometry
TABLE_Z = 0.70                      # machine table top
BASE_Z = 0.76                       # robot base
PLATE = (0.260, 0.190, 0.012)       # bracket plate on the table: x, y, thickness
PLATE_TOP = TABLE_Z + PLATE[2]
SCREW_LOCAL = (0.030, 0.0)          # screw axis in the plate's own frame, from the plate centre
NOMINAL = (0.55, -0.02)             # the screw's place in the middle of the seeds' range: where the cameras aim
HEAD_AF = 0.0080                    # EXTERNAL hex head, across flats (published)
HEAD_H = 0.0035                     # height of the flats themselves (published)
HEAD_GAP = 0.0010                   # bearing face under the flats: the hex starts 1.0 mm above the plate (published)
# WHY AN EXTERNAL HEX AND NOT A RECESSED SLOT OR SOCKET.  A scene collider here is one CONVEX hull per mesh
# (author.make_collider applies "convexHull"), so a FEMALE feature cut into a scene body does not exist to physics:
# the head's hull closes over it and a bit can only press on the top face.  The first version of this task had a
# 1.6 mm slot with two walls beside it -- all three buried inside the head's own hull, so the drive feature bore
# nothing and the screw could only have been turned by friction on its top face.  A MALE hex prism IS its own
# convex hull, so the flats are exact.  (The solver's tool may be female: the printer runs a CoACD decomposition,
# printer.py:159, tuned so cavities keep their shape.)  loosen-recessed-hex-bolt makes the same choice.
#
# WHY HEX AND NOT A SLOT'S 180 deg OR A CROSS'S 90 deg.  Measured on the public seed: the wrist reaches only a
# 126 deg band of yaw, and the upright shadows 60-75 deg of the circle, leaving 104-120 deg of usable hand
# bearing (arm 100 mm .. 132 mm).  A drive whose engagement repeats every 180 deg has no aligned bearing on
# most seeds -- and no fixture layout fixes it, since 126 < 180 before any shadow is counted.  A cross (90 deg)
# would leave 13 deg; a hex (60 deg) leaves 43 deg, which is what survives the band moving seed to seed.
LEDGE_T = 0.008                     # the ledge's thickness (PUBLISHED: the headroom is measured through it)
LEDGE_HALF_Y = 0.030                # the shelf's half width. Narrow BECAUSE the grip point rounds its corner:
#                                     the sweep opens up only once the arm clears hypot(reach, half width) + HAND_HALF
LEDGE_LEN = 0.150                   # the shelf's length along x, from its upright to its near edge
POST = (0.030, 2 * LEDGE_HALF_Y)    # the single upright that carries it: x, y footprint
WALL = (0.016, 0.140, 0.120)        # the channel's far side: x, y, height above the plate
HEADROOM = 0.038                    # PUBLISHED: the ledge's underside above the screw head's top face. It denies the
#                                     screw's axis to any coaxial driver and is no longer the hidden quantity
REACH_RANGE = (0.055, 0.083)        # HIDDEN: the shelf's near edge past the screw -> the arm's lower bound.
#                                     Narrowed from 95 mm in round nineteen, and 83 is not a round number: it
#                                     is exactly where the two bars meet. The lower bound is
#                                     hypot(reach, 30) + 35, so at reach = 83 the window against ARM_CEILING_MM
#                                     below is 132 - 88.25 - 35 = 8.75 mm, and at 84 it is 8.03 mm -- under the
#                                     8.35 mm that CHANNEL_RANGE's own tightest window already sets. Keeping the
#                                     range wider than this would publish windows the robot cannot serve, which
#                                     is what round eighteen measured: 9 of 20 seeds failed because the window's
#                                     upper bound was above the ceiling and EVERY arm the window allowed was
#                                     unreachable. The task was unfair, not the reference wrong. A single arm
#                                     length still serves no seed set: the largest lower bound is 123.3 mm and
#                                     the smallest upper bound 106.0 mm, a 17.3 mm gap.
CHANNEL_RANGE = (0.155, 0.175)      # HIDDEN: that edge across to the wall    -> the arm's upper bound.
#                                     Widened twice: 86-100 -> 130-150 (ninth run) -> 155-175, each time because
#                                     HAND_WALL below turned out larger than believed. At 130-150 mm, with the
#                                     hand's real 104.0 mm reach, the window was EMPTY on 153 of 203 seeds: the
#                                     task was unsolvable for three quarters of its own seed set and the oracle
#                                     was being handed an upper bound 44 mm too high. 155-175 mm is the SMALLEST
#                                     range whose tightest window (8.4 mm) still clears 2x the 4 mm ladder pitch
#                                     -- the same bar that chose 130-150. Non-empty on 203/203, and no single arm
#                                     length serves every seed. 150-170 leaves only 3.4 mm, under that bar.
HAND_HALF = 0.035                   # SHELF SIDE ONLY: the hand's half width plus margin. The Franka hand is 63 mm
#                                     wide (measured and stated by cap-from-under-bread-bin, whose 47 mm
#                                     hand-face-to-fingertip agrees with printer.md's 113 - 66), so 31.5 + 3.5 mm.
#                                     Round eight ran in under the shelf with a 112 mm arm against a 103.2 mm lower
#                                     bound and `ledge_undamaged` read 7.71 N, so this number is right for the
#                                     corner the grip point rounds. An earlier 25 mm here was simply wrong.
HAND_WALL = 0.1040                  # WALL SIDE: how far the hand's own collider reaches from its axis. READ FROM
#                                     THE ASSET, not estimated and not sampled: Assets/Robots/franka/Franka.usd
#                                     (the public RoboDojo-Benchmark/RoboDojo dataset build.py pulls the robot
#                                     from), prim /panda/panda_hand/collisions/collisions, 203 points, with its
#                                     own xformOp:scale applied, gives the hand frame
#                                         x [ -31.6,  31.6]   63.2 mm  <- the 63 mm the cards publish, to 0.1 mm
#                                         y [-104.0, 100.4]  204.4 mm  <- published nowhere before this task
#                                         z [ -25.9,  66.0]   92.0 mm
#                                     so 104.0 mm is the greatest reach of the body named `robot:panda_hand`.
#                                     The fingers carry their OWN colliders (52 points, 26.4 mm) and are named
#                                     `tool:T00` by env.py, so this is the hand body alone.
#                                     CROSS-CHECKED against physics: round twelve's largest flange-to-wall
#                                     distance at a 990+ N `robot:panda_hand|wall` contact was 106.6 mm, which
#                                     agrees with 104.0 mm to within the 1 mm contact offset.
#                                     This constant has now been wrong FOUR times -- 25 (guessed), 35 (another
#                                     task's published width), 75.9 (one episode's worst contact), now read. The
#                                     lesson that cost three GPU rounds: 75.9 was one sample of a DIRECTIONAL
#                                     extent (104 on y, 31.6 on x) projected onto one direction. Round eight
#                                     sampled 75.9 and round twelve sampled 97 not because the hand grew but
#                                     because it had turned. A clearance is a property of the collider, and the
#                                     collider is in a file. The private part's checks/check_hand.py now asserts
#                                     this number against that file rather than against any episode.
ARM_CEILING_MM = 132.0              # in instruction.md: the longest driver arm the ROBOT can hold in the run-in pose.
#                                     MEASURED, NOT DERIVED, and that is why it is a constant and not a
#                                     function of the seed: the screw never moves between seeds (SCREW_LOCAL on
#                                     a plate at a fixed place), so in the run-in pose the hand's distance from
#                                     the robot's base is set by the arm length alone. Round eighteen observed
#                                     arm 132 reach it (seeds 25 and 39 both ran in and swept) and arm 136 fail
#                                     it outright (seed 22, error_mm 707 -- IK refused and nothing moved). So
#                                     the true ceiling is somewhere in (132, 136]; 132 is the largest value
#                                     there is evidence for, and publishing the larger end would be guessing.
#                                     WHY THIS IS IN THE TASK AND NOT IN THE REFERENCE. The reference could
#                                     simply have ducked under it -- pick the shortest admissible rung instead
#                                     of the middle of the window -- and the gate would have gone green. It was
#                                     tried in round eighteen and reverted: a solver reasoning from
#                                     arm_window_mm alone would still have printed an arm it cannot use, and a
#                                     gate that passes only because the oracle knows something it was never
#                                     told is a gate endorsing a path no consumer can walk. The constraint is
#                                     the robot's, so it belongs where the robot is described.
TAU_RANGE = (0.35, 0.60)            # thread friction torque, N m (privileged observe() reports it; a declared property)
# Lowered from 0.9-1.8 after six GPU rounds all stalled at 85-90 deg of 360. At 1.234 N*m the arm had to build
# about 22 kN of contact on the hex to break static friction, and a stroke that could not build it turned the
# screw under one degree -- there was no middle. Those are solver numbers on a PA12 cup, and the symptom chain
# (an entry spike that grew 17 N -> 57 N as the thread wound, a lift that bound at 22 kN, 5.7 deg of lost
# motion at every re-index) was all downstream of the torque, not of any threshold.
#
# THIS IS NOT A WEAKENING OF THE TASK. The difficulty lives in the ledge denying the axis, in two hidden
# lengths bounding the arm from both ends, and in a 60 deg alignment inside a 126 deg wrist band -- not in how
# tight the screw is. 0.35-0.60 N*m is also the most common torque range in this repo (22 task cards state it;
# only four state 0.9-1.8), so a reviewer meets a familiar number rather than one picked to suit this task.
STRAIGHT_DRIVER_NEEDS = 0.113       # fingertip below the wrist flange: the height a coaxial driver would need

THREAD_DAMPING = 100.0              # N*m*s/deg on the thread joint drive (saturates at tau)
SEAT_STOP_DEG = 0.3                 # a dead stop just past the seat, in the tightening direction
FIXTURE = ROOT + "/Fixture"                   # the yawed frame the plate, the shelf and the wall hang from
MECH = ROOT + "/ScrewMech"

Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.44, 1.30, 1.48), (0.40, 0.0, 0.80), 24.0)
PIP_OFF = (0.0, 0.18, 0.055)
PIP_FOCAL = 36.0
PARTS = {"screw": MECH + "/Screw"}   # the ledge and the plate are static fixtures, not graded parts
SEALABLE = {"screw": False}          # an 8 mm hex head is no vacuum target
DECLARED_JOINTS = [MECH + "/ThreadJoint"]
HDRI = S.SKIES + "/Indoor/autoshop_01_4k.hdr"
IK_SMOOTH = True                     # a 0.42 rad Lula null-space jump drove the socket through the plate at 450 N:
                                     # on seed 40 all 13 plate loads over 50 N land within 0.2 s of one (measured)


def make_spec(seed, variant=None):
    """The scene instance of a seed. Varies: the plate's position and yaw, the head's orientation, the thread's
    friction torque and which way it loosens; HIDDEN: the shelf's reach past the screw and the channel's width."""
    rng = np.random.default_rng(4400 + int(seed))
    cx = 0.52 + float(rng.uniform(-0.02, 0.02))
    cy = -0.02 + float(rng.uniform(-0.02, 0.02))
    yaw = float(rng.uniform(-10.0, 10.0))
    head_yaw = float(rng.uniform(0.0, 60.0))            # a hex repeats every 60 deg: 0..60 covers it
    reach = float(rng.uniform(*REACH_RANGE))             # HIDDEN
    chan = float(rng.uniform(*CHANNEL_RANGE))            # HIDDEN
    tau = float(rng.uniform(*TAU_RANGE))
    hand = "right" if rng.random() < 0.5 else "left"     # which way it loosens: privileged observe() reports it
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    sx = cx + c * SCREW_LOCAL[0] - s * SCREW_LOCAL[1]
    sy = cy + s * SCREW_LOCAL[0] + c * SCREW_LOCAL[1]
    head_top = PLATE_TOP + HEAD_GAP + HEAD_H
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": TABLE_Z,
        "robot_base": [0.0, 0.0, BASE_Z], "clear_top_z": head_top + HEADROOM + LEDGE_T + 0.12,
        "plate": {"center_xy": [cx, cy], "yaw_deg": yaw, "size": list(PLATE), "top_z": PLATE_TOP},
        "screw": {"axis_xy": [sx, sy], "head_af": HEAD_AF, "head_h": HEAD_H, "head_gap": HEAD_GAP,
                  "head_top_z": head_top,
                  "head_yaw_deg": head_yaw,
                  "thread_friction_torque_Nm": round(tau, 3), "thread_hand": hand, "mass": 0.012},
        "ledge": {"length": LEDGE_LEN, "half_y": LEDGE_HALF_Y, "thickness": LEDGE_T, "post": list(POST),
                  "headroom": HEADROOM, "reach": reach,
                  "underside_z": head_top + HEADROOM, "top_z": head_top + HEADROOM + LEDGE_T},
        "channel": {"width": chan, "wall": list(WALL), "hand_half": HAND_HALF, "hand_wall": HAND_WALL,
                    # The LOWER bound is the shelf's CORNER, not its near edge: as the driver sweeps, the grip
                    # point travels a circle about the screw and rounds that corner at hypot(reach, half width).
                    # Sizing the arm off the edge leaves it fouling the corner through most of the circle -- a
                    # geometry tried here that way swept only 50-100 deg of the 360 the task needs.
                    # The two bounds use DIFFERENT clearances, and that is the whole correction of round nine:
                    # the shelf side is the hand's half width (31.6 + margin, verified clean at 7.71 N), the wall
                    # side is the hand collider's full reach from its axis (104.0 mm, read from Franka.usd). One
                    # number for both emptied the window on every seed.
                    # A consequence worth stating, because it simplifies every solver: the hand clears the wall
                    # iff arm * cos(bearing) < reach + channel - HAND_WALL, and the FIRST of the two terms below
                    # IS that inequality at bearing = 0. So ANY arm inside this window is clear at EVERY bearing --
                    # the window is not a hint about one pose, it is a guarantee across the whole sweep.
                    # The upper bound is the LESSER of two guarantees, and the second one is the robot's, not the
                    # fixture's: past ARM_CEILING_MM the run-in pose is unreachable however much channel is left.
                    # Clamping can only narrow the window, so the sweep-wide guarantee above still holds.
                    "arm_ceiling_mm": ARM_CEILING_MM,
                    "arm_window_mm": [round(1000 * (math.hypot(reach, LEDGE_HALF_Y) + HAND_HALF), 1),
                                      round(min(1000 * (reach + chan - HAND_WALL), ARM_CEILING_MM), 1)]},
        # 320 mm, not the usual 250: a tool may reach only half the opening less 3 mm to the side of the hand (platform
        # 0.5.0), and an arm of up to 132 mm plus its socket has to come out. With 250 mm (122 mm of reach) no arm long
        # enough to clear the shelf could be mounted on a third of the seeds.
        "station": {"center_xy": [-0.02, 0.60], "top_z": TABLE_Z + 0.30, "opening": [0.32, 0.15], "depth": 0.27},
        "limits": {"ledge_force_N": 120.0, "plate_force_N": 120.0, "wall_force_N": 120.0},
        "hidden": ["ledge.reach (the shelf's near edge past the screw: the arm's lower bound)",
                   "channel.width (that edge across to the wall: the arm's upper bound)",
                   "channel.arm_window_mm (what those two leave, under the published arm_ceiling_mm)"],
    }


def workspace(spec):
    """TCP bounds (metres) the API enforces; the same numbers as [metadata] workspace_bounds."""
    return {"x": [-0.35, 0.95], "y": [-0.75, 0.85], "z": [TABLE_Z, BASE_Z + 0.70]}


# ------------------------------------------------------------------------------------------------ authoring

def _fixture(A, plate):
    """The one frame every fixture hangs from, turned by this seed's yaw."""
    cx, cy = plate["center_xy"]
    return A.xform(FIXTURE, (cx, cy, 0.0), float(plate["yaw_deg"]))


def _hex_pts(af, z0, z1):
    """The 12 corners of a hex prism whose FLAT NORMALS lie on 0, 60, 120 ... in this frame -- so a body turned by
    head_yaw_deg has a flat facing exactly that bearing.  A.prism(n=6) would put a VERTEX on local +x instead, i.e.
    flats at 30, 90, ..., and the published angle would then mean something no caption or solver would guess."""
    r = af / math.sqrt(3.0)                                  # a hex's circumradius from its across-flats
    pts = []
    for k in range(6):
        a = math.radians(30.0 + 60.0 * k)
        x, y = r * math.cos(a), r * math.sin(a)
        pts += [[x, y, z0], [x, y, z1]]
    return pts


def _lbox(A, path, center_local, size, plate, mat, pm=None, bevel=0.0006):
    """A box in the fixture's OWN frame: center_local is (x, y, z_world), x and y from the plate's centre.
    The box is a CHILD of the yawed fixture xform, so it is genuinely TURNED. The first version of this helper
    rotated the POSITION and left the box axis-aligned, which made the published yaw_deg a number the geometry
    did not honour: a solver that probed along the reported heading would have met a face square to the world."""
    lx, ly, z = center_local
    A.box(FIXTURE + path, (lx, ly, z), size, mat, bevel)
    if pm is not None:
        A.collider_box(FIXTURE + path + "Col", (lx, ly, z), size, pm)


def build_scene(A, spec, backdrop=True):
    """The cell: floor, pedestal, machine table, the bracket plate with its screw and declared thread, and the
    cantilevered ledge over it. Returns the handles the record keeps."""
    info = {}
    p = spec["plate"]; sc = spec["screw"]; lg = spec["ledge"]

    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.1, -0.005), (5.0, 4.0, 0.01),
              A.mat("ShopFloor", (.33, .33, .32), .85), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))

    yel = A.mat("PedestalYellow", (.86, .62, .05), .45, .1)
    dark = A.mat("DarkSteel", (.06, .065, .07), .5, .6)
    A.box(ROOT + "/Pedestal/Column", (0, 0, (BASE_Z - 0.02) / 2), (0.22, 0.22, BASE_Z - 0.02), yel, .004)
    A.box(ROOT + "/Pedestal/Top", (0, 0, BASE_Z - 0.01), (0.32, 0.32, 0.02), dark, .002)
    A.collider_box(ROOT + "/Pedestal/Col", (0, 0, BASE_Z / 2), (0.32, 0.32, BASE_Z), A.pmat("pedestal", .5, .4))

    tx0, tx1, ty0, ty1 = 0.22, 1.02, -0.45, 0.45
    top_m = A.texmat("TableSteel", "ambientCG/Metal009_2K-JPG", "Metal009_2K-JPG", color=(.50, .52, .55), uv=(3, 3))
    A.box(ROOT + "/Table/Top", ((tx0 + tx1) / 2, (ty0 + ty1) / 2, TABLE_Z - 0.02), (tx1 - tx0, ty1 - ty0, 0.04),
          top_m, .003, .6)
    A.collider_box(ROOT + "/Table/TopCol", ((tx0 + tx1) / 2, (ty0 + ty1) / 2, TABLE_Z - 0.02),
                   (tx1 - tx0, ty1 - ty0, 0.04), A.pmat("table", .5, .45))
    for sx in (0.30, 0.94):
        for sy in (-0.38, 0.38):
            A.box(ROOT + f"/Table/Leg_{sx:.2f}_{sy:.2f}".replace(".", "p").replace("-", "m"),
                  (sx, sy, (TABLE_Z - 0.04) / 2), (0.05, 0.05, TABLE_Z - 0.04), dark, .002)

    # the yawed frame FIRST: USD would otherwise create /Fixture implicitly as a typeless prim with no
    # transform, and every "local" coordinate below would silently land in world space
    _fixture(A, spec["plate"])
    info["plate"] = add_plate(A, spec)
    info["screw"] = add_screw_mech(A, spec)
    info["ledge"] = add_ledge(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.22, .24, .27), cabinet=True)
    return info


def add_plate(A, spec):
    """The bracket plate, bolted flat to the table, with the counterbore the screw sits in."""
    p = spec["plate"]; sc = spec["screw"]
    # Metal029, not Metal032: the platform image ships only Metal009 and Metal029, and a scene that asks for
    # anything else dies in build_scene with FileNotFoundError before the robot service ever answers.
    steel = A.texmat("PlateSteel", "ambientCG/Metal029_2K-JPG", "Metal029_2K-JPG", color=(.56, .57, .60), uv=(2, 2))
    pm = A.pmat("plate", .45, .5)
    _lbox(A, "/Plate/Body", (0.0, 0.0, PLATE_TOP - PLATE[2] / 2), (PLATE[0], PLATE[1], PLATE[2]), p, steel, pm)
    dark = A.mat("PlateDark", (.10, .11, .12), .55, .5)
    for lx, ly in ((-0.095, -0.065), (-0.095, 0.065), (0.095, -0.065), (0.095, 0.065)):
        _lbox(A, f"/Plate/Hole_{lx:+.3f}_{ly:+.3f}".replace(".", "p").replace("+", "P").replace("-", "M"),
              (lx, ly, PLATE_TOP - 0.0004), (0.010, 0.010, 0.001), p, dark, None, .0002)
    return {"top_z": PLATE_TOP, "center_xy": list(p["center_xy"]), "yaw_deg": p["yaw_deg"]}


def add_screw_mech(A, spec):
    """The screw and its declared thread: a fixed-base articulation whose single revolute joint carries a friction
    torque and a one-sided stop at the seat. No axial travel is modelled."""
    st = A.stage
    sc = spec["screw"]
    ax, ay = sc["axis_xy"]
    yaw = float(sc["head_yaw_deg"])
    base_z = PLATE_TOP - PLATE[2] - 0.004

    # ArticulationRootAPI is not decoration here. A plain PhysX joint drive's maxForce acts as an IMPULSE limit, so
    # outside an articulation the thread's "friction torque" would scale with the step size instead of being a torque
    # in N*m. Only inside an articulation does maxForce mean what this task publishes it to mean. The same note sits
    # on loosen-recessed-hex-bolt's own mechanism, which is where this idiom is copied from.
    mech = UsdGeom.Xform.Define(st, MECH)
    UsdPhysics.ArticulationRootAPI.Apply(mech.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(mech.GetPrim())
    pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(64)
    pa.CreateSolverVelocityIterationCountAttr(4)

    # The anchor: a rigid body pinned to the world by a fixed joint (body0 absent == the world). A "kinematic rigid
    # body" is NOT the idiom -- author._rigid takes (A, path, xy_z, yaw_deg, mass) and has no such keyword.
    base = MECH + "/Base"
    bp = A.xform(base, (ax, ay, base_z), 0.0).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(bp)
    mb = UsdPhysics.MassAPI.Apply(bp)
    mb.CreateMassAttr(0.5)
    mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, MECH + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([base])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(ax), float(ay), float(base_z)))
    fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))

    # The screw: the articulation's single moving link, origin at the centre of the head's TOP face and already
    # turned to the head's yaw. Every child below is therefore in the LINK's frame, not the world's -- writing world
    # coordinates under a placed rigid body puts the geometry at twice the offset.
    PS = PARTS["screw"]
    # The link's spawn height and the joint's anchor below BOTH read sc["head_top_z"] -- the one value the
    # spec published -- instead of recomputing PLATE_TOP + ... here. They have to agree to the micron: a
    # mismatch is an initial constraint error, and PhysX pays that off by spinning the joint. Recomputing the
    # same sum in two places is how they come to disagree when one of the terms changes.
    head_top_z = float(sc["head_top_z"])
    S.rigid(A, PS, (ax, ay, head_top_z), yaw, float(sc["mass"]))
    zinc = A.mat("ScrewZinc", (.74, .75, .78), .28, 1.0)
    pms = A.pmat("screw", .45, .6)
    # The head: a MALE hex standing proud of the plate, built from its 12 explicit corners so the hull is the hex
    # exactly and the flats are what a wrench bears on. The yaw lives in the link's frame, so this is drawn square
    # here -- no sin/cos -- and S.rigid above turns it. Its underside sits HEAD_GAP above the plate rather than
    # flush with it: coincident collider faces between a static body and an articulation link jitter, and the
    # neighbour task puts the same 1.0 mm there on purpose.
    head = A.hull(PS + "/Head", _hex_pts(HEAD_AF, -HEAD_H, 0.0), zinc)
    A.make_collider(head, pms, .0003)
    # The bearing face filling the HEAD_GAP, and the thread below it: BOTH VISUAL, no collider, deliberately
    # on both counts.
    #
    # The thread first. A collider on the shank is what blew the first run up. The shank is drawn where a
    # threaded shank belongs -- down through the plate -- so its collider and the plate's overlapped by the
    # plate's full 12 mm. PhysX resolves that penetration from the FIRST step, and because this link is pinned
    # on a revolute joint about Z the impulses have nowhere to go but into rotation: the screw went 0 -> -107 deg
    # in one 1/30 s step, thrashed between -2811 and +1248 deg, and settled wound 2234 deg the wrong way -- all
    # during `settle`, before the program had issued one command. loosen-recessed-hex-bolt gives its bolt NO
    # shank collider for exactly this reason; only the head bears.
    #
    # The bearing face second. It is visual, so it is NOT what stops a cup lowered too far -- the PLATE is, and
    # the plate has a collider. The cup's rim reaches the plate after HEAD_GAP + HEAD_H = 4.5 mm of descent
    # while its cavity is 6.0 mm deep, so the head never reaches the cavity roof and the plate always takes the
    # overtravel. An earlier comment here claimed the washer face did that job; with no collider it never could.
    A.prism(PS + "/WasherFace", (0.0, 0.0, -HEAD_H - HEAD_GAP / 2), HEAD_AF * 0.62, HEAD_GAP, zinc, 28)
    A.prism(PS + "/Shank", (0.0, 0.0, -HEAD_H - HEAD_GAP - 0.010), 0.0030, 0.020, zinc, 12)

    j = UsdPhysics.RevoluteJoint.Define(st, DECLARED_JOINTS[0])
    j.CreateBody0Rel().SetTargets([base])
    j.CreateBody1Rel().SetTargets([PS])
    j.CreateAxisAttr("Z")
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(head_top_z - base_z)))
    # localRot0 carries the link's yaw, so the joint angle starts at exactly 0 and the one-sided seat stop below
    # means "0.3 deg past the seat" rather than "0.3 deg past wherever this seed's head happened to point".
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw).GetQuat()
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateCollisionEnabledAttr(False)
    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drv.CreateTypeAttr("force")
    drv.CreateStiffnessAttr(0.0)
    drv.CreateDampingAttr(THREAD_DAMPING)
    drv.CreateMaxForceAttr(float(sc["thread_friction_torque_Nm"]))
    drv.CreateTargetVelocityAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    # seated: a dead stop SEAT_STOP_DEG past the seat in the tightening direction
    lo, hi = (-SEAT_STOP_DEG, 7200.0) if sc["thread_hand"] == "right" else (-7200.0, SEAT_STOP_DEG)
    j.CreateLowerLimitAttr(float(lo))
    j.CreateUpperLimitAttr(float(hi))
    return {"screw": PS, "thread_joint": DECLARED_JOINTS[0],
            "thread_model": f"fixed-base articulation; revolute joint on the screw's axis, angular drive stiffness 0, "
                            f"damping {THREAD_DAMPING} N*m*s/deg, max torque = the thread's friction torque; a "
                            f"one-sided stop {SEAT_STOP_DEG} deg past the seat; NO axial travel (no pitch) modelled"}


def add_ledge(A, spec):
    """The cantilevered shelf: one upright at the shelf's own -x end, 37 to 65 mm from the screw's
    axis, carries a shelf that reaches out over the screw.
    Its underside is the hidden headroom above the screw's head."""
    p = spec["plate"]; lg = spec["ledge"]
    steel = A.mat("LedgeSteel", (.46, .48, .52), .4, .8)
    pm = A.pmat("ledge", .45, .5)
    # the shelf's NEAR edge is placed from this seed's hidden reach; its upright follows at the other end
    edge_lx = SCREW_LOCAL[0] + lg["reach"]
    shelf_lx = edge_lx - LEDGE_LEN / 2
    post_lx = shelf_lx - LEDGE_LEN / 2 + POST[0] / 2
    post_h = lg["underside_z"] - PLATE_TOP
    _lbox(A, "/Ledge/Post", (post_lx, 0.0, PLATE_TOP + post_h / 2), (POST[0], POST[1], post_h), p, steel, pm)
    _lbox(A, "/Ledge/Shelf", (shelf_lx, 0.0, lg["underside_z"] + LEDGE_T / 2),
          (LEDGE_LEN, 2 * LEDGE_HALF_Y, LEDGE_T), p, steel, pm)
    # the channel's far side. Its contacts are logged as `wall`, so wall_undamaged can see them
    ch = spec["channel"]
    # The wall stands on the BENCH, not on the plate: at local x 171..225 mm it is past the plate's own +x edge
    # (130 mm), so a wall based at PLATE_TOP floated 12 mm above the bench on every seed.
    _lbox(A, "/Wall/Side", (edge_lx + ch["width"] + WALL[0] / 2, 0.0, TABLE_Z + WALL[2] / 2),
          (WALL[0], WALL[1], WALL[2]), p, steel, pm)
    rib = A.mat("LedgeRib", (.40, .42, .46), .45, .8)
    _lbox(A, "/Ledge/Rib", (post_lx + POST[0] / 2 + 0.018, 0.0, lg["underside_z"] + LEDGE_T + 0.010),
          (0.040, 0.016, 0.020), p, rib, None, .0008)
    return {"underside_z": lg["underside_z"], "top_z": lg["top_z"], "thickness": LEDGE_T,
            "post_local_x": post_lx, "edge_local_x": edge_lx, "wall_local_x": edge_lx + ch["width"],
            "note": "carried at one end only; the channel runs between its near edge and the wall"}


def add_backdrop(A, spec):
    """Visual-only workshop: walls and a floor. No collision."""
    info = {"props": []}
    wall = A.mat("ShopWall", (.74, .73, .70), .9)
    A.box(ROOT + "/Room/FloorSlab", (0.3, 0.1, -0.005), (6.0, 5.0, 0.01),
          A.mat("ShopFloor", (.33, .33, .32), .85), .001, 1.0)
    A.box(ROOT + "/Room/WallX", (-1.4, 0.1, 1.4), (0.04, 5.0, 2.8), wall, .004)
    A.box(ROOT + "/Room/WallY", (0.3, 1.9, 1.4), (6.0, 0.04, 2.8), wall, .004)
    return info


def add_lights(A, spec):
    """Lights of the cell, plus a small lamp just outside the ledge aimed into the gap."""
    sc = spec["screw"]; lg = spec["ledge"]
    ax, ay = sc["axis_xy"]
    rects = [("KeyWarm", (1.1, 1.6, 2.3), (1.4, 1.0), 1500., 3400.),
             ("FillCool", (1.9, -0.7, 1.9), (1.2, 1.0), 600., 5200.),
             ("TopPanel", (0.3, 0.1, 2.9), (1.8, 0.6), 1400., 4300.)]
    info = S.add_rect_lights(A, rects, (0.45, 0.0, 0.82), dome=(HDRI, 700., 30.))
    return info


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), where a real cell would have them. The wrist camera on the
    hand is added by the platform. Their poses are reported to the agent, so they do not follow the seed: both are aimed
    from NOMINAL, the screw's place in the middle of the seeds' range.

    The `gap` view is level with the ledge's underside and looks in from the bench's open side, across the channel: it
    shows the screw, the shelf's near edge and the wall in one frame, which is the whole premise.
    The `top` view looks down past the shelf's long side, steep enough to show the head's flats and low enough to pass
    under the shelf on every seed."""
    nx, ny = NOMINAL
    under, head = PLATE_TOP + HEAD_GAP + HEAD_H + HEADROOM, PLATE_TOP + HEAD_GAP + HEAD_H
    return {
        "overview": MAIN_CAM,
        "gap": ((nx + 0.105, ny - 0.50, under - 0.004), (nx + 0.105, ny, under - 0.004), 24.0),
        "top": ((nx + 0.04, ny + 0.28, head + 0.215), (nx + 0.01, ny, head), 36.0),
    }


def name_of(prim_path):
    """The name a static collider gets in the contact log."""
    if "/Wall/" in prim_path:
        return "wall"
    if "/Ledge/" in prim_path:
        return "ledge"
    if "/Plate/" in prim_path:
        return "plate"
    if "/Table/" in prim_path:
        return "table"
    if "/Pedestal/" in prim_path:
        return "pedestal"
    if "/Ground" in prim_path:
        return "floor"
    return None


def _screw_angle_deg(env):
    """The screw's rotation about +z, read from its pose."""
    st = env.part_state("screw")
    q = np.asarray(st["quat_wxyz"], float)
    q = q / max(float(np.linalg.norm(q)), 1e-12)
    w, x, y, z = (float(v) for v in q)
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def _unwrap(env):
    """The net rotation since the episode began, unwrapped at 30 Hz so a turn past +-180 deg keeps counting."""
    a = _screw_angle_deg(env)
    prev = getattr(env, "_screw_prev_deg", None)
    total = getattr(env, "_screw_total_deg", 0.0)
    if prev is not None:
        d = a - prev
        while d > 180.0:
            d -= 360.0
        while d < -180.0:
            d += 360.0
        total += d
    env._screw_prev_deg = a
    env._screw_total_deg = total
    return total


def extra_state(env):
    """Recorded in every trace row: the screw's net rotation since the start (deg, unwrapped), signed so that a
    positive number is always the LOOSENING direction, whichever hand this seed's thread has.

    THE SIGN IS NOT A MATTER OF TASTE and this function had it backwards for both hands -- it returned
    -sign * net, so a left-hand seed that was genuinely loosened 41.88 deg reported -41.88 against a +360
    threshold. No amount of correct robot work could have satisfied the verifier on any seed. Three
    independent sources agree on the direction, and they are what SEAT_STOP below is checked against:

      1  this scene's own joint limits. The dead stop sits SEAT_STOP_DEG past the seat in the TIGHTENING
         direction, so the hand with lots of travel is the loosening one: right -> (-0.3, +7200), loosening
         is POSITIVE; left -> (-7200, +0.3), loosening is NEGATIVE.
      2  loosen-recessed-hex-bolt, whose gate passed, computes `sgn = -1.0 if hand == "left" else 1.0` and
         multiplies the bolt's yaw by it.
      3  a right-hand screw loosens counter-clockwise seen from the head, which about +z is positive.

    So: loosened = sign * net, with sign = +1 for right and -1 for left."""
    sign = 1.0 if env.spec["screw"]["thread_hand"] == "right" else -1.0
    net = _unwrap(env)
    return {"screw_rotation_deg": round(net, 3),
            "screw_loosened_deg": round(sign * net, 3)}


def privileged_observation(env):
    """What observe() adds in the privileged mode: the screw's pose and the published geometry of the plate, the
    head and the ledge. WITHHELD: how far the ledge reaches past the screw, and how wide the channel from its
    near edge across to the wall is. Those two decide the arm's lower and upper bound, and because they are drawn
    independently neither can be computed from the other. Both are measurable, by a guarded horizontal stop on
    the ledge's edge and another on the wall."""
    sp = env.spec; sc = sp["screw"]; p = sp["plate"]; lg = sp["ledge"]
    st = env.part_state("screw")
    return {"objects": {"screw": {"axis_xy": [round(v, 5) for v in sc["axis_xy"]],
                                  "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                                  "head_af": round(HEAD_AF, 5),
                                  "head_h": round(HEAD_H, 5),
                                  "head_gap": round(HEAD_GAP, 5),
                                  "head_top_z": round(sc["head_top_z"], 5),
                                  "geometry_mm": {"head": f"external hex, {HEAD_AF * 1000:.1f} mm across flats and "
                                                          f"{HEAD_H * 1000:.1f} mm tall, its underside "
                                                          f"{HEAD_GAP * 1000:.1f} mm above the plate's top face with a "
                                                          f"bearing face filling the gap, so the top of the head stands "
                                                          f"{(HEAD_GAP + HEAD_H) * 1000:.1f} mm proud",
                                                  "drive": "the six flats are the drive: whatever bears on them has "
                                                           "to come from outside the head, not down its axis",
                                                  },
                                  # pose, not prose: the head's bearing belongs beside axis_xy, not inside a block
                                  # of human-readable size descriptions. (It is also derivable from quat_wxyz above;
                                  # publishing it is a convenience, not a second source of truth.)
                                  "head_yaw_deg": round(sc["head_yaw_deg"], 2),
                                  "head_yaw_note": "the bearing of ONE flat's outward normal; a hex repeats every "
                                                   "60 deg, so the other five are at this angle + 60 k",
                                  }},
            "fixtures": {"bracket_plate": {"center_xy": [round(v, 5) for v in p["center_xy"]],
                                           "yaw_deg": round(p["yaw_deg"], 3),
                                           "size_m": list(PLATE), "top_z": round(PLATE_TOP, 5)},
                         "ledge": {"thickness_m": LEDGE_T, "headroom_m": round(HEADROOM, 5),
                                   "half_width_m": LEDGE_HALF_Y,
                                   "note": "a shelf carried by ONE upright at the shelf's own -x end and reaching out "
                                           "over the screw; open on the +x, +y and -y sides. Its thickness is "
                                           "published, and so is the height of its underside above the screw's head. What is NOT reported is how far it reaches past the screw, nor how wide the channel between its near edge and the wall is"},
                         # The wall's SIZE is published and its POSITION is not. Its +x face is the second of the
                         # two guarded stops the arm's window needs; subtract the published thickness for the face
                         # that actually bounds the channel.
                         "wall": {"thickness_m": WALL[0], "width_m": WALL[1], "height_m": WALL[2],
                                  "stands_on": "the bench",
                                  "note": "a slab across the channel, square to the plate's reported yaw. How far "
                                          "it stands from the shelf's near edge is NOT reported"},
                         "datum": {"what": "the plate's own +x edge, in the plate's frame at x = size_m[0]/2",
                                   "why": "a guarded stop reads the TCP, not the contact point, so a horizontal "
                                          "stop sits short of the face by the probe's own reach. This edge's "
                                          "position IS known, so one stop on it measures that offset; the same "
                                          "probe then reads the two faces whose positions are not reported. The "
                                          "offset cancels in the difference, which is the whole point of taking it"},
                         # clear air above everything, from published numbers only: somewhere to back out to
                         # before asking the station for a tool
                         "clear_top_z": round(sc["head_top_z"] + HEADROOM + LEDGE_T + 0.12, 5),
                         "table_top_z": round(TABLE_Z, 5),
                         "tool_station_center_xy": list(sp["station"]["center_xy"]),
                         "tool_station_top_z": round(sp["station"]["top_z"], 5)},
            "thread": {"friction_torque_Nm": sc["thread_friction_torque_Nm"], "hand": sc["thread_hand"],
                       "note": "a declared mechanism: a revolute joint with this friction torque and a stop at the "
                               "seat. No axial travel is modelled, so the screw turns in place"}}


def public_inventory(open_set=True):
    """inventory.json: the tools at the station and their public metadata (open set: the stock fingers plus the
    printer)."""
    return [
        {"id": "T00", "name": "stock fingers", "kind": "parallel_jaw",
         "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": "18 at the tip, 21 further up",
                         "fingertip_below_flange": round(STRAIGHT_DRIVER_NEEDS * 1000),
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "notes": "Franka Hand, 0-80 mm opening; default end effector at episode start. A printed finger_pair "
                  "design mounts on the finger carriage with its own y=0 on the gripping plane; a flange_tool "
                  "mounts rigidly on the wrist flange."},
        {"id": "printer", "name": "3D printer", "kind": "printer",
         "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ (once "
                 "per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "notes": "mounts finger_pair / flange_tool, materials PA12 / TPU95A; see the workspace's printer notes"},
    ]
