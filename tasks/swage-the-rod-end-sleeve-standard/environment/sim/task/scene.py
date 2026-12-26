"""Scene module of the RoboDIY Exam task swage-the-rod-end-sleeve.

Swage the aluminium sleeve onto the rod end, then lift the assembly by the sleeve: the proof weight must come up with
it. A rigging shop's bench. A 12 mm aluminium rod stands in a holder, a 0.36 kg proof ring resting on the step near its
foot. Over the rod, 250 mm up, a soft aluminium sleeve is a loose sliding fit: 13 mm bore, 3 mm wall, 28 mm long. Swaged
properly it clamps the rod hard enough to carry the ring; a sleeve squeezed flat on two sides only pinches it.

The sleeve is **six wall segments**, each on a radial prismatic joint with a spring drive whose force cap is that
segment's hidden breakaway force. As delivered the spring holds a segment out at the bore radius, so pressing it inward
costs up to that force. The declared part is one irreversible switch per segment: when a segment has been pressed down
onto the rod, its drive's target moves past the joint's lower limit and its stiffness rises to seg_N / interfere, so
the drive saturates at its cap and the segment bears on the rod with the breakaway force, permanently. That stands in
for the plastic work of swaging, which is not simulated. Everything the proof load actually tests is physics: six
segments bearing on the rod carry 6 x F x mu of contact friction, nothing is welded, nothing is attached, and the lift
is judged from the ring's height.

The stock fingers close on the sleeve with up to 70 N per jaw and squash it oval: a flat pad reaches one flat, or the two
beside a corner, so a pair of them moves two or four walls, and the palm of the hand can push in a fifth; a set needs
all six. A split die -- a half-hex cavity in each finger, the
printer mirroring the left one -- closes on all six flats at once.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything the rod, the sleeve,
the ring and the tools can touch is a real PhysX collider; the shop around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the sleeve: a free core ring (/World/Cell/Sleeve) with six segments (/World/Cell/Mech/Seg0 .. Seg5), each joined to
    the core by a radial prismatic joint, limits [-travel, 0] (3.4 to 4.1 mm of inward travel by seed), with a spring
    drive whose force cap is that segment's hidden breakaway force. Target 0 as delivered; once a segment has been
    pressed down onto the rod its target moves PAST the joint's lower limit and its stiffness rises to
    seg_N / interfere, once and irreversibly, so the drive saturates and the segment bears on the rod with the
    breakaway force. See post_build and _set_swaged.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "swage-the-rod-end-sleeve"
TITLE = "Swage the rod end sleeve"
GOAL = ("Swage the aluminium sleeve onto the rod end, then lift the assembly by the sleeve: the proof weight must come "
        "up with it.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
SEED_BASE = 72000
FOOTER = ("Tool change and 3D print = assumed black-box service (print time charged) · the sleeve = six declared wall "
          "segments on friction drives (each segment's breakaway force hidden)")
INTRO_LINE = "Open set: stock fingers + 3D printer (<= 3 prints). Hidden: the sleeve's bore and how hard each wall segment moves."
BT = 0.800
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.02, -0.74, 1.34), (0.46, 0.0, 0.98), 30.0)
# The close-up camera of the video sits at focus + PIP_OFF and looks at focus. It is video only: the agent's own
# cameras are CAMERAS(spec). At 0.157 m and 50 mm it framed 11 cm, so the die's 24 x 56 mm body filled the lens and
# hid the very thing it was pointed at -- the sleeve is INSIDE the closed die. 0.23 m at 35 mm frames 24 cm: the die,
# the rod under it and the proof ring 60 mm below, which is what there is to watch. The offset is LEVEL (z = 0):
# everything this task does is vertical -- the die comes down the axis, the ring goes up 60 mm -- and a camera placed
# above the focus looking down crops exactly the part below it, which is the part that moves.
PIP_OFF = (0.16, -0.21, 0.0)
PIP_FOCAL = 35.0
N_SEG = 6
PARTS = {"sleeve": ROOT + "/Sleeve", "rod": ROOT + "/Rod", "ring": ROOT + "/Ring"}
PARTS.update({f"seg{i}": ROOT + f"/Mech/Seg{i}/Link" for i in range(6)})   # the recorder tracks each wall segment,
# so how far each is pressed in is read from its pose, not from the joint: the verifier sees only the record
SEALABLE = {"sleeve": False, "rod": False, "ring": True}
SEALABLE.update({f"seg{i}": False for i in range(6)})
DECLARED_JOINTS = [ROOT + "/Mech/"]
SEG_J = [ROOT + f"/Mech/Seg{i}" for i in range(N_SEG)]
HDRI = S.SKIES + "/Indoor/ZetoCG_com_WarehouseInterior2b.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

# The rod is stepped, which is what actually stops the sleeve and the ring from sliding down it. A plain rod let the
# sleeve slide 163 mm to the ring on the first frame, rubbing four of its segments in on the way -- a scene that did the
# task's first stage by itself. Bottom to top: a 15 mm foot in the clamp, a 12 mm middle (the ring rests on the step at
# its bottom), a short 15 mm stop (the sleeve rests on it) and the 12 mm spigot that gets swaged.
ROD_R = 0.006                                 # the swaged spigot and the middle section: 12 mm
ROD_MAIN_R = 0.0075                           # the foot and the stop: 15 mm
ROD_FOOT_TOP = 0.880                          # the 15/12 step the proof ring rests on
ROD_STOP_Z0, ROD_STOP_Z1 = 1.080, 1.088       # the 15 mm stop the sleeve rests on
ROD_TOP = 1.128                               # 10 mm longer than the sleeve needs, so the spigot still backs the
                                              # sleeve's UPPER bearing land
ROD_MASS = 0.109                              # ALUMINIUM, like the sleeve: 4.04e-5 m^3 x 2700. In steel the rod
                                              # weighed 3.1 N of a 5.3 N proof load, so the thing being proof-tested
                                              # outweighed the proof weight -- and the margin on the grip was only
                                              # 1.34x, which cost four seeds out of ten. A light rod puts the load
                                              # back in the ring where it belongs and buys 1.64x.                               # the four sections, steel
RING_RI, RING_RO, RING_T = 0.007, 0.0356, 0.012  # the proof ring: its 14 mm bore passes the 12 mm middle, not the
RING_MASS = 0.360                                # step. A 71 x 12 mm steel washer: pi(ro^2 - ri^2) t x 7850 = 0.36 kg,
                                                 # so the geometry and the mass agree. Sized from what the die can
                                                 # deliver, not the other way round -- see SEG_N_RANGE.
SLEEVE_WALL, SLEEVE_LEN = 0.0030, 0.028       # the sleeve's wall and length; its bore varies by seed
SLEEVE_Z = 1.106                              # the middle of the sleeve, near the rod's top. Not lower: the stock
                                              # hand's lower face sits 46 mm above its fingertips, so with the sleeve
                                              # 80 mm down the rod the hand would strike the rod above it.
SOLVER_ITERS = 255                            # position iterations of the solver for every part. With the platform's 32
                                              # the 3 g walls gave way between the jaws and the rod: the stock pads
                                              # sank 2 mm into them, reached five walls and solved the task, and a push
                                              # on the sleeve drove it 1 mm into the rod's collar at 20 N and right
                                              # through it at 80 N. With 255 the pads stop on the seated walls and the
                                              # collar holds over 100 N.
SEG_INTERFERE = 0.0007                        # how far past the rod's surface a segment is pressed: the residual
                                              # squeeze that makes the swage grip. The travel is set per seed to
                                              # (bore - rod) + this, so a looser sleeve simply needs more squeezing --
                                              # and the swaged across-flats comes out the same on every seed,
                                              # 2 x (rod + wall - interfere) = 16.6 mm, so one cavity fits them all.
SEG_VERTEX_GAP = 0.0050                       # the gap left at each hexagon vertex between neighbouring segments.
                                              # Each segment is narrower than its flat by half of this. Without it the
                                              # six flats close the hexagon exactly, so neighbours touch at the
                                              # vertices from the first frame -- all six pairs showed contact -- and
                                              # pressing one in jams it into the next, because a rigid flat cannot get
                                              # shorter the way flowing metal does. It must exceed the worst-seed
                                              # closing, 2 x travel x tan(30 deg) = 4.73 mm on the loosest seed.
CONTACT_OFF = 0.0001                          # collider contact offset on the close-fitting pairs. It MUST be well
                                              # under the clearance it sits in: at 0.2-0.3 mm against a 0.24 mm
                                              # clearance everything was born interpenetrating and flew apart.
SEG_MU = 0.35                                 # aluminium on aluminium, dry
KEY_ANG = (0.0, 180.0)                        # TWO anti-rotation lugs on the stop's shoulder, 180 deg apart so their
KEY_W = 0.0010                                # reaction on the core is balanced, each KEY_W wide either side of its
KEY_RI, KEY_RO = ROD_R, 0.0072                # angle and standing KEY_H proud of the shoulder. They sit in a keyway
KEY_H = 0.0035                                # cut through the lower bearing land, and they are what stops the sleeve
LAND_N = 48                                   # TURNING on the rod (the rod itself can turn in its holder, and does). Without them the die does not seat the sleeve on
KEY_SLOT_HALF = 11.25                         # its flats at all: it drives it HALF A PITCH round, 30 deg, until the
                                              # hexagon's vertices wedge in the cavity's vertices, and stays there
                                              # (measured on seed 22: born correctly clocked at 30.2 deg, driven to
                                              # 59.6 deg at up to 10.5 rad/s while closing). Flats-on-faces is an
                                              # equilibrium but an UNSTABLE one: any angular error makes first contact
                                              # happen at one edge of each flat, and that edge's inward normal force
                                              # has a tangential moment arm about the axis, so the torque drives the
                                              # rotation on rather than back. Vertices-in-vertices is the well it falls
                                              # into, and there it puts two segments on the die's PARTING PLANE, where
                                              # neither finger has material: they were pinched tangentially by the two
                                              # cavity mouths, 5.8 and 7.8 N, with zero radial travel. The lugs take
                                              # that tangential load. The land is cut in LAND_N sectors and the ones
                                              # within KEY_SLOT_HALF of a lug are omitted, which leaves the slot
                                              # 11.25 deg either side against a lug that subtends 9.59 deg at KEY_RI:
                                              # 1.66 deg of play, well inside the +-13 deg the cavity itself allows.
                                              # KEY_RO is inside the stop's own 7.5 mm radius, which the cavity is
                                              # already proven to clear, so the lugs need no clearance of their own.
COLLAR_H = 0.004                              # the core's TWO bearing lands: the only colliders the core carries, thin
COLLAR_RO = 0.0069                            # ring at the sleeve's lower end that rides the rod's 12 mm spigot. It is
COLLAR_CLEAR = 0.00025                        # what keeps the sleeve concentric with the rod, and its outer radius is
                                              # far inside the die's 9.1 mm cavity, so no tool can ever touch it. With
                                              # no collider at all the sleeve had nothing locating it sideways: the
                                              # die's approach alone pushed it 1.27 mm off the rod's axis (measured),
                                              # the hexagonal cavity then bottomed on the near flats and the two far
                                              # segments recorded exactly 0.0 N of contact for the whole episode.
                                              # The lower land also carries the sleeve's weight on the rod's locating
                                              # step, so the wall segments hang clear and touch nothing until the die
                                              # presses them.
                                              #   TWO lands, one at each end, not one. A single 4 mm land located the
                                              # sleeve's foot but let it COCK on the rod: 0.25 mm of play over 4 mm is
                                              # 3.6 deg, and the segments sit up to 18 mm above the land, so the die's
                                              # own pressing walked the sleeve 1.34 mm off axis (measured) and left one
                                              # flat untouched. Two lands 32 mm apart hold the offset to the clearance
                                              # itself everywhere along the swaged length.
SWAGE_HOLD = 4                                # consecutive 30 Hz samples a segment must read as swaged before the
                                              # declared, irreversible drive change is made: 0.13 s, far longer than a
                                              # settling transient and far shorter than any real press.
SEG_SPRING_FRAC = 0.25                        # as delivered, a segment's drive reaches its force cap after this
                                              # fraction of the travel, so it is SATURATED over the rest: pressing a
                                              # segment in costs the breakaway force almost throughout, which is what
                                              # the card claims. It also stiffens the spring 4x, and the spring is what
                                              # pins a segment at its delivered radius against the sub-newton contacts
                                              # of the sleeve resting on the rod's stop (offset = F / k, 0.07 mm at the
                                              # worst measured 2.8 N, against a 0.43 mm swage depth on the tightest
                                              # seed). At 1x the worst seed had only 1.6x of margin there.
SEG_N_RANGE = (4.3, 4.9)                      # how hard each wall segment moves, hidden, drawn per segment. The
                                              # jaws are POSITION controlled at 6000 N/m (env.py:71) and 70 N is only
                                              # the effort cap, so a tool's force is 6000 x its commanded position
                                              # error. A flat pad can be commanded far past the work (10 mm of error,
                                              # ~60 N), but a cavity BOTTOMS OUT: the die's error is its overtravel,
                                              # (ROD_R + wall) - CAV_FLAT = 1.4 mm, so it can only ever press with
                                              # 8.4 N per flat. Everything here is sized from that 8.4 N:
                                              #   die arms a segment       16.8 N available vs 4.9 N needed   3.4x
                                              #   FIVE flats carry it       5 x mu x 4.3 = 7.5 N vs 4.60 N    1.64x
                                              #   two flats do not          2 x mu x 4.9 = 3.4 N vs 4.60 N    0.75x
                                              # A set needs all six at once (SWAGE_CONFINE): the stock fingers press
                                              # four walls and the hand's own face, tilted 75 deg and pushed on until the
                                              # holder stops the rod's lean, a fifth (measured: with five asked for, that
                                              # set the sleeve without a print).
                                              # The load is rod + ring (3.04 + 2.30 N), not the ring alone: lifting by
                                              # the sleeve draws the rod out of its holder and the ring rides its step.
                                              # The tools are separated by how many flats each can REACH, never by how
                                              # hard either can press -- on this gripper the flat pad presses harder.
SWAGE_FRAC = 0.60                             # a segment counts as pressed once the die has closed it this far
SWAGE_CONFINE = 6                             # toward the rod, and it is swaged -- the declared, irreversible change
                                              # -- only while SWAGE_CONFINE of the six, all of them, are pressed AT THE
                                              # SAME TIME.
                                              #   Aluminium flows only while it is confined. Squeeze two faces of a
                                              # tube and it goes oval: the displaced metal has to go somewhere, and it
                                              # goes into the four faces you are not holding. That is why hexagonal
                                              # crimpers exist, and it is the whole separation of this task.
                                              #   Latching each segment on its own instead let the stock fingers win:
                                              # they squeeze two flats, rotate 60 deg, squeeze two more, and because
                                              # each press latched for good they accumulated five (measured: stock
                                              # fingers reached the 'five segments swaged' stage). With the rule above
                                              # a pair is never enough, and an unlatched segment is pushed back out by
                                              # its own drive the moment the jaws open, so nothing accumulates.
SEG_DAMP = 20.0                               # N s/m on a segment's drive. Critical damping for a 3 g segment on
                                              # a ~13 kN/m spring is 2*sqrt(k*m) = 12 N s/m, so this is mildly
                                              # overdamped; the force it adds while the die presses at a few mm/s
                                              # is under 0.1 N.
CORE_MASS, SEG_MASS = 0.004, 0.003
HOLDER_TOP = 0.870                            # the rod's holder: its top face
HOLDER_GRIP = 0.060                           # how deep the rod stands in it. 30 mm of loose socket let a 320 mm
                                              # rod carrying 2.4 kg topple at spawn.
HOLDER_CLEAR = 0.0005                         # the bore's radial clearance on the rod: over the 60 mm grip that
                                              # still allows only 0.48 deg of tilt, and it clears CONTACT_OFF
LIFT_MM = 60.0                                # the ring's underside must end this far above where it hangs
SLIP_MM = 2.0                                 # the rod may not slide this far through the sleeve


def _q_yaw(deg):
    h = math.radians(deg) / 2.0
    return Gf.Quatf(math.cos(h), 0.0, 0.0, math.sin(h))


def seg_radius(sl):
    """Radius of a wall segment's OUTER face, as delivered. This is the surface every tool touches, so nothing else of
    the sleeve may stand proud of it."""
    return sl["bore_r"] + sl["wall"]


def core_radius(sl):
    """Radius of the core's visual collar. Flush with seg_radius and never a collider: see the note in build()."""
    return seg_radius(sl)


def seg_angle(i):
    """A segment's outward radial direction: the six flats of the hex, the split plane through two vertices.

    THE +30 IS LOAD-BEARING, do not tidy it away. It is what keeps every flat off the die's parting plane. A
    two-piece die leaves a band of +-(stall opening)/2 between its two faces that belongs to neither finger -- 2.82 mm
    at the measured 5.64 mm stall -- and a flat lying in that band cannot be pressed by anything, whatever shape the
    cavity is. With the +30 each flat spans 16.8 to 43.2 deg of arc, its centre 6.20 mm off the parting plane and even
    its near corner 3.58 mm off it, so all six are driven. Without it two flats sit at 0 and 180 deg, inside the band,
    and read 0.0 mm of travel while carrying the highest contact force in the scene. The anti-rotation lugs (KEY_ANG)
    keep the sleeve to the rod, which can itself turn in its holder; the cavity itself tolerates about +-13 deg of it before a corner crosses a vertex."""
    return 60.0 * i + 30.0


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    rx, ry = 0.46 + j(0.015), 0.02 + j(0.025)
    bore = float(rng.uniform(0.0086, 0.0094))     # hidden. The forming stroke is bore - ROD_R, 2.6 to 3.4 mm, and it
    # is deliberately an order above every alignment error in the cell: the bearing lands leave 0.25 mm of play and the
    # arm places the hand to a few tenths. A rigid hexagonal cavity presses all six flats only in so far as it is
    # concentric with the work, so whatever eccentricity is left makes the near flats bottom and BLOCK the far ones --
    # with a 1.0 mm stroke two of the six were still 0.3-0.5 mm short however the sleeve was located (measured over
    # four scene revisions). A 3 mm stroke makes 0.25 mm of play a twelfth of the press instead of a quarter of it.
    # Lengthening the stroke costs nothing in force: the die's force comes from its overtravel,
    # (ROD_R + wall) - CAV_FLAT, which does not involve the stroke at all.                       # hidden: the sleeve's bore radius
    seg_N = [float(rng.uniform(*SEG_N_RANGE)) for _ in range(N_SEG)]  # hidden, drawn one by one; see SEG_N_RANGE
    tx, ty, tyaw = 0.26 + j(0.020), -0.26 + j(0.020), j(8.0)
    kelvin = float(rng.uniform(5200.0, 5800.0))
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": SLEEVE_Z + 0.26,
        "rod": {"xy": [round(rx, 5), round(ry, 5)], "r": ROD_R, "main_r": ROD_MAIN_R,
                "bottom_z": round(HOLDER_TOP - HOLDER_GRIP, 5), "top_z": ROD_TOP, "mass": ROD_MASS,
                "foot_top_z": ROD_FOOT_TOP, "stop_z": [ROD_STOP_Z0, ROD_STOP_Z1]},
        "sleeve": {"center_z": SLEEVE_Z, "bore_r": round(bore, 6), "wall": SLEEVE_WALL, "len": SLEEVE_LEN,
                   "n_seg": N_SEG, "travel": round(bore - ROD_R + SEG_INTERFERE, 6), "interfere": SEG_INTERFERE,
                   "mu": SEG_MU,
                   "seg_N": [round(v, 2) for v in seg_N]},        # bore_r and seg_N are hidden
        "ring": {"ri": RING_RI, "ro": RING_RO, "t": RING_T, "mass": RING_MASS,
                 "bottom_z": round(ROD_FOOT_TOP, 5)},
        "holder": {"top_z": HOLDER_TOP, "socket_r": round(ROD_MAIN_R + HOLDER_CLEAR, 5), "grip_m": HOLDER_GRIP},
        "tray": {"center_xy": [round(tx, 5), round(ty, 5)], "yaw_deg": round(tyaw, 3)},
        "lights": {"kelvin": round(kelvin, 1)},
        "station": {"center_xy": [-0.05, -0.62], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["sleeve.bore_r (how loose the sleeve is on the rod, so how deep a cavity must close)",
                   "sleeve.seg_N (how hard each of the six wall segments moves, and so how hard it then grips)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.78], "y": [-0.80, 0.80], "z": [BT - 0.005, SLEEVE_Z + 0.30]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only rigging shop: painted floor, block wall, a rack of rod stock, a swaging press on a stand. No task
    collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (7.0, 7.0, 0.012), A.mat("ShopFloor", (.40, .42, .43), .70), .001, 3.0)
    X0 = -1.15
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.70), (0.12, 7.0, 3.4), A.mat("ShopBlock", (.70, .70, .67), .90), .002, 2.5)
    steel = A.mat("StockSteel", (.60, .62, .64), .35, .85)
    rack = A.mat("StockRack", (.30, .38, .48), .55, .3)
    for k in range(3):
        A.box(P + f"/Rack/Shelf{k}", (X0 + 0.26, 1.05, 0.50 + 0.40 * k), (0.44, 0.90, 0.025), rack, .003)
        for m in range(6):
            A.prism(P + f"/Rack/Rod{k}{m}", (X0 + 0.14 + 0.055 * m, 1.05, 0.54 + 0.40 * k), 0.010, 0.86, steel, 16)
    A.box(P + "/Press/Stand", (X0 + 0.40, -1.25, 0.45), (0.40, 0.40, 0.90), rack, .006)
    A.box(P + "/Press/Head", (X0 + 0.40, -1.25, 1.05), (0.26, 0.22, 0.30), A.mat("PressGrey", (.52, .54, .56), .4, .4), .006)
    lamp = A.mat("ShopLamp", (.95, .95, .95), .30, 0, emissive=(8.0, 8.2, 8.6))
    for x in (-0.3, 1.0):
        A.box(P + ("/LampA" if x < 0 else "/LampB"), (x, 0.0, 3.2), (1.3, 0.22, 0.05), lamp, .002)
    for name, asset, xy, yaw in [("Toolbox", "toolbox_a01", (1.28, 0.92), 15.0), ("Stool", "stool_a01", (1.22, -1.02), 25.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def add_bench(A, spec):
    """The rigging bench (x -0.34..0.78, y -0.52..0.76), the robot on a 12 mm riser plate."""
    top = A.mat("BenchSteelTop", (.46, .47, .49), .45, .35)
    frame = A.mat("BenchFrameGrey", (.34, .35, .37), .55, .2)
    x0, x1, y0, y1 = -0.34, 0.78, -0.52, 0.76
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.022), (x1 - x0, y1 - y0, 0.044), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.022), (x1 - x0, y1 - y0, 0.044),
                   A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Legs", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.044) / 2 + 0.05),
          (x1 - x0 - 0.06, y1 - y0 - 0.06, BT - 0.14), frame, .006)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.06, .06, .07), .40, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopFloor", (.40, .42, .43), .70), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.30, .31, .32), stripe=(.95, .70, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _ring_z(A, path, center, r_in, r_out, z0, z1, pm, n=24, offset=CONTACT_OFF, mat=None, slots=()):
    """A ring of n convex sectors about a vertical axis, inner faces tangent to r_in, with a contact offset we choose.
    The platform's own ring helper hard-codes a 0.5 mm offset, which is wider than the clearances here: a 0.5 mm socket
    on the rod was born interpenetrating and threw the assembly across the bench on the first frame.

    `slots` is a list of (angle_deg, half_deg): every sector whose centre falls inside one is left out, which cuts a
    keyway straight through the ring's wall. Sectors are already convex pieces, so a keyway costs no new geometry."""
    half = math.pi / n
    cx, cy = center[0], center[1]
    for k in range(n):
        a = 2 * math.pi * k / n
        if any(abs((math.degrees(a) - c + 180.0) % 360.0 - 180.0) < hw for c, hw in slots):
            continue
        pts = []
        for da in (-half, half):
            c, sn = math.cos(a + da), math.sin(a + da)
            for rr in (r_in / math.cos(half), r_out):
                for z in (z0, z1):
                    pts.append([cx + rr * c, cy + rr * sn, z])
        h = A.hull(f"{path}/Seg{k:02d}", pts, mat)
        A.make_collider(h, pm, offset)
        if mat is None:
            UsdGeom.Imageable(h).MakeInvisible()


def add_task(A, spec):
    r = spec["rod"]; rx, ry = r["xy"]; sl = spec["sleeve"]; rg = spec["ring"]; hd = spec["holder"]
    steel = A.mat("RodSteel", (.62, .64, .66), .28, .9)
    alu = A.mat("SleeveAlu", (.80, .80, .78), .35, .75)
    dark = A.mat("HolderDark", (.22, .23, .25), .55, .3)
    pm_rod = A.pmat("rod_steel", .35, .30)
    pm_alu = A.pmat("sleeve_alu", sl["mu"], sl["mu"] - .05)
    pm_ring = A.pmat("ring_steel", .45, .40)

    # ---- the holder (static): a block with a socket the rod's foot stands in
    H = ROOT + "/Holder"
    A.box(H + "/Block", (rx, ry, (BT + hd["top_z"]) / 2), (0.090, 0.090, hd["top_z"] - BT), dark, .004)
    # The block is hollow where the rod stands: a 10 mm plinth the rod's foot rests on, then four walls around a
    # 40 x 40 mm square hole. A SOLID collider box here buried the rod's whole 60 mm foot in it and PhysX pushed
    # back with 1087 N -- the rod did not move, so the only sign was that force in the contact log.
    A.collider_box(H + "/Plinth", (rx, ry, (BT + r["bottom_z"]) / 2), (0.090, 0.090, r["bottom_z"] - BT),
                   pm_rod, .0004)
    _wz, _wh = (r["bottom_z"] + hd["top_z"]) / 2, hd["top_z"] - r["bottom_z"]
    for _n, _dx, _dy, _sx, _sy in (("WallYp", 0.0, 0.0325, 0.090, 0.025), ("WallYm", 0.0, -0.0325, 0.090, 0.025),
                                   ("WallXp", 0.0325, 0.0, 0.025, 0.040), ("WallXm", -0.0325, 0.0, 0.025, 0.040)):
        A.collider_box(H + "/" + _n, (rx + _dx, ry + _dy, _wz), (_sx, _sy, _wh), pm_rod, .0004)
    _ring_z(A, H + "/Socket", (rx, ry), hd["socket_r"], hd["socket_r"] + 0.012, r["bottom_z"], hd["top_z"],
            pm_rod, n=20, mat=dark)

    # ---- the rod (a rigid body): four stepped sections, each a prism plus a polygonal collider
    PR = PARTS["rod"]
    b = r["bottom_z"]
    S.rigid(A, PR, (float(rx), float(ry), float(b)), 0.0, r["mass"])
    sections = [("Foot", ROD_MAIN_R, 0.0, r["foot_top_z"] - b),                       # 15 mm, in the clamp
                ("Middle", ROD_R, r["foot_top_z"] - b, r["stop_z"][0] - b),           # 12 mm, the ring rides it
                ("Stop", ROD_MAIN_R, r["stop_z"][0] - b, r["stop_z"][1] - b),         # 15 mm, the sleeve sits on it
                ("Spigot", ROD_R, r["stop_z"][1] - b, r["top_z"] - b)]                # 12 mm, this is what is swaged
    for nm, rr, z0, z1 in sections:
        A.prism(PR + "/" + nm, (0, 0, (z0 + z1) / 2), rr, z1 - z0, steel, 24)
        _prism_hull(A, PR + "/" + nm + "Col", _poly(rr, 16), z0, z1, None, pm_rod, CONTACT_OFF, True)
    # the two anti-rotation lugs, standing on the stop's shoulder inside the keyway of the sleeve's lower bearing
    # land: see KEY_ANG. Each is one convex quadrilateral prism, so it needs no decomposition.
    for ki, kang in enumerate(KEY_ANG):
        ca, sa = math.cos(math.radians(kang)), math.sin(math.radians(kang))
        quad = [[rr_ * ca - w_ * sa, rr_ * sa + w_ * ca] for rr_, w_ in
                ((KEY_RI, KEY_W), (KEY_RO, KEY_W), (KEY_RO, -KEY_W), (KEY_RI, -KEY_W))]
        _prism_hull(A, PR + f"/Lug{ki}", quad, r["stop_z"][1] - b, r["stop_z"][1] - b + KEY_H,
                    steel, pm_rod, CONTACT_OFF)

    # ---- the proof ring (a rigid body), hanging on the collar
    PG = PARTS["ring"]
    S.rigid(A, PG, (float(rx), float(ry), float(rg["bottom_z"])), 0.0, rg["mass"])
    A.prism(PG + "/Body", (0, 0, rg["t"] / 2), rg["ro"], rg["t"], A.mat("RingSteel", (.44, .45, .47), .40, .85), 32)
    _ring_z(A, PG + "/Col", (0.0, 0.0), rg["ri"], rg["ro"], 0.0, rg["t"], pm_ring, n=24)
    A.box(PG + "/Stamp", (rg["ro"] - 0.001, 0, rg["t"] / 2), (0.002, 0.020, 0.008),
          A.mat("StampWhite", (.92, .92, .90), .5), .0004)

    # ---- the sleeve: a free core ring with six wall segments on radial prismatic joints
    PS = PARTS["sleeve"]
    # The core carries the six joints and nothing else: it has mass but NO COLLIDER, because a real swage sleeve is
    # one piece of metal and the core is only an artefact of cutting a deforming part into rigid pieces. An earlier
    # version gave it a collider ring 2 mm PROUD of the segments: every jaw closed on that ring and never reached a
    # segment, so the flat-pad control failed for a reason that would have failed the split die too. With no
    # collider PhysX cannot infer an inertia tensor from shapes, so set one here (a thin ring about its own axis).
    core_ro = core_radius(sl)                               # flush with the segments: visual only, never a collider
    core_ri = core_ro - 0.0010
    S.rigid(A, PS, (float(rx), float(ry), float(sl["center_z"])), 0.0, CORE_MASS)
    _izz = CORE_MASS * (core_ro ** 2 + core_ri ** 2) / 2.0
    _ixx = CORE_MASS * (3.0 * (core_ro ** 2 + core_ri ** 2) + 0.004 ** 2) / 12.0
    UsdPhysics.MassAPI(A.stage.GetPrimAtPath(PS)).CreateDiagonalInertiaAttr(
        Gf.Vec3f(float(_ixx), float(_ixx), float(_izz)))
    # the two bearing lands: the core's only colliders, one at each end of the swaged length, riding the rod's
    # spigot. Both are far inside the die's cavity, so no tool can reach either.
    _slots = tuple((kang, KEY_SLOT_HALF) for kang in KEY_ANG)
    for _nm, _z0, _sl_ in (("BearingLow", -sl["len"] / 2 - COLLAR_H, _slots), ("BearingHigh", sl["len"] / 2, ())):
        _ring_z(A, PS + "/" + _nm, (0.0, 0.0), ROD_R + COLLAR_CLEAR, COLLAR_RO,
                _z0, _z0 + COLLAR_H, pm_alu, n=LAND_N, mat=alu, slots=_sl_)
    segs = []
    for i in range(N_SEG):
        ad = seg_angle(i); a = math.radians(ad)
        ur = np.array([math.cos(a), math.sin(a), 0.0])
        mid_r = sl["bore_r"] + sl["wall"] / 2
        pos = (float(rx) + mid_r * ur[0], float(ry) + mid_r * ur[1], float(sl["center_z"]))
        PL = ROOT + f"/Mech/Seg{i}/Link"
        S.rigid(A, PL, pos, ad, SEG_MASS)                                 # local +x outward, +y tangential, +z axial
        half_w = sl["bore_r"] * math.tan(math.radians(30.0)) - SEG_VERTEX_GAP / 2   # narrower than the flat, so the
        # neighbours never touch: see SEG_VERTEX_GAP
        pts = [[x, y, z] for x in (-sl["wall"] / 2, sl["wall"] / 2) for y in (-half_w, half_w)
               for z in (-sl["len"] / 2, sl["len"] / 2)]
        h = A.hull(PL + "/Wall", pts, alu)
        A.make_collider(h, pm_alu, CONTACT_OFF)
        segs.append(PL)
    for p in PARTS.values():
        PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(p)).GetSolverPositionIterationCountAttr().Set(SOLVER_ITERS)
    return {"holder": H, "rod": PR, "ring": PG, "sleeve": PS, "segments": segs}


def post_build(H, spec):
    """Declared mechanism: each wall segment is joined to the sleeve's core by a **radial prismatic joint** (axis X in a
    frame turned by that segment's angle about z, so +x is outward), limits [-travel, 0] -- 0 is as delivered, -travel is
    pressed fully in -- driven by a **spring drive** whose force cap is that segment's hidden breakaway force.

    As delivered the drive's target is 0, with the stiffness set so the spring reaches that cap after a quarter of
    the travel and is saturated over the rest: the
    segment is held out at its delivered radius, and pressing it in costs up to the breakaway force. Once a segment
    has been pressed down onto the rod, `extra_state` moves that drive's target `interfere` PAST the joint's lower
    limit and raises the stiffness to seg_N / interfere, permanently. The target is out of reach, so from then on the
    drive is SATURATED at its force cap over the whole reachable range: the segment bears on the rod with exactly the
    breakaway force and cannot spring back. That irreversible switch is the declared
    stand-in for the plastic work of swaging -- `audit_extra` lists it -- and it is the ONLY thing declared here:
    the grip the proof load tests is contact friction between the segments and the rod.

    A spring and not a velocity-0 friction drive, because a friction drive has no preferred position: the
    sub-newton contacts of the sleeve resting on the rod's stop creep a segment inward over tens of seconds until
    it reads as swaged with nothing having touched it. A spring turns that creep into a bounded offset (F / k,
    about 0.2 mm at the worst measured 2.8 N), well under the depth that counts as swaged."""
    stage = H["stage"]
    sl = spec["sleeve"]
    made = {}
    for i in range(N_SEG):
        ad = seg_angle(i)
        PL = ROOT + f"/Mech/Seg{i}/Link"
        path = SEG_J[i] + "/Slide"
        j = UsdPhysics.PrismaticJoint.Define(stage, path)
        j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["sleeve"])])
        j.CreateBody1Rel().SetTargets([Sdf.Path(PL)])
        j.CreateAxisAttr("X")
        mid_r = sl["bore_r"] + sl["wall"] / 2
        a = math.radians(ad)
        j.CreateLocalPos0Attr(Gf.Vec3f(float(mid_r * math.cos(a)), float(mid_r * math.sin(a)), 0.0))
        j.CreateLocalRot0Attr(_q_yaw(ad))
        j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        j.CreateLowerLimitAttr(float(-sl["travel"])); j.CreateUpperLimitAttr(0.0)
        j.CreateCollisionEnabledAttr(False)
        j.CreateBreakForceAttr(1.0e9); j.CreateBreakTorqueAttr(1.0e9)
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(float(sl["seg_N"][i] / (sl["travel"] * SEG_SPRING_FRAC)))   # saturates after a quarter
        d.CreateDampingAttr(SEG_DAMP)
        d.CreateTargetPositionAttr(0.0)                               # as delivered: held out at the bore radius
        d.CreateTargetVelocityAttr(0.0)
        d.CreateMaxForceAttr(float(sl["seg_N"][i]))
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
        made[f"seg{i}"] = path
    return made


def add_lights(A, spec):
    kv = spec["lights"]["kelvin"]
    rects = [("ShopA", (-0.3, -0.2, 3.1), (1.3, 0.25), 1700., kv), ("ShopB", (1.0, 0.4, 3.1), (1.3, 0.25), 1500., kv),
             ("KeyFront", (1.9, -1.3, 2.1), (1.0, 0.8), 700., kv + 200.),
             ("BenchLamp", (0.44, -0.14, BT + 0.60), (0.26, 0.26), 240., kv)]
    return S.add_rect_lights(A, rects, (0.46, 0.0, SLEEVE_Z - 0.08), dome=(HDRI, 400., 40.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Mech/Seg" in p: return "sleeve"          # a wall segment reads as the sleeve in the contact log
    if "/Sleeve" in p: return "sleeve"
    if "/Rod" in p: return "rod"
    if "/Ring" in p: return "ring"
    if "/Holder" in p: return "holder"
    if "/Bench/" in p: return "bench"
    if "/Ground" in p: return "floor"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def swage_geom(env):
    """From the recorded poses: how far each wall segment is pressed in (mm, measured as the drop in its radial offset
    from the sleeve's core), how far the ring has risen above where it hangs (mm), how far the rod has slid through the
    sleeve (mm, along the rod's own axis, so a tilt does not read as a slip) and the rod's tilt (deg)."""
    sp = env.spec; sl = sp["sleeve"]
    cs = env.part_state("sleeve")
    c = np.asarray(cs["pos"], float); Rc = _rotm(cs["quat_wxyz"])
    mid_r = sl["bore_r"] + sl["wall"] / 2
    pressed = []
    for i in range(N_SEG):
        q = np.asarray(env.part_state(f"seg{i}")["pos"], float)
        # in the SLEEVE's own frame, so the reading survives the assembly being tilted or carried: a world-horizontal
        # distance shrinks when the sleeve lies over, which reads as a swage that never happened
        d = Rc.T @ (q - c)
        off = float(np.hypot(d[0], d[1]))
        pressed.append(1000.0 * (mid_r - off))
    rs = env.part_state("rod"); rp = np.asarray(rs["pos"], float); R = _rotm(rs["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    gs = np.asarray(env.part_state("ring")["pos"], float)
    lift = 1000.0 * (gs[2] - sp["ring"]["bottom_z"])
    # the rod's foot relative to the sleeve's middle: at the start that distance is fixed, so a change is a slip
    slip0 = sp["sleeve"]["center_z"] - sp["rod"]["bottom_z"]
    slip = 1000.0 * (float((c - rp) @ R[:, 2]) - slip0)
    return pressed, lift, slip, tilt


def _set_swaged(env, i):
    """The one declared, irreversible change: a segment that has been pressed down onto the rod has its drive's
    target moved from 0 (as delivered) to `interfere` PAST the joint's lower limit, with the stiffness raised to
    seg_N / interfere. The target is deliberately out of reach, so the drive saturates at its force cap over the
    whole reachable range and the segment bears on the rod with exactly that segment's hidden breakaway force --
    a saturated drive is how a constant force is modelled here.

    An earlier version set the target AT the lower limit, reasoning that the rod would hold the segment `interfere`
    short of it and leave the spring compressed by the designed interference. A contact is not a hard stop: the
    segment sank to the limit, which was the target, where a spring's force is ZERO. The measured normal force was
    4.2 N instead of the designed 20 N, which is six segments carrying 8.8 N against a 20.7 N proof load -- the
    split die would have failed the lift too.

    This stands in for the plastic work of swaging, which is not simulated. `audit_extra` reports it for a bimanual
    task; this one is single-arm, where the platform builds the audit from the stage alone, so the record carries
    the change as a `segment_formed` event instead."""
    sl = env.spec["sleeve"]
    path = SEG_J[i] + "/Slide"
    prim = env.stage.GetPrimAtPath(path)
    d = UsdPhysics.DriveAPI(prim, "linear")
    target = -(sl["travel"] + sl["interfere"])          # PAST the joint's lower limit: see the note below
    d.GetTargetPositionAttr().Set(float(target))
    d.GetStiffnessAttr().Set(float(sl["seg_N"][i] / sl["interfere"]))
    ch = {
        "joint": path,
        "change": "linear drive target 0 -> %.4f m (past the joint's limit, so the drive saturates) and "
                  "stiffness -> %.0f N/m" % (target, sl["seg_N"][i] / sl["interfere"]),
        "why": "the segment is swaged: it now bears on the rod with about %.1f N and cannot spring back"
               % sl["seg_N"][i],
        "bears_N": round(float(sl["seg_N"][i]), 1),
        "t": round(float(env.world.current_time), 2)}
    env._vs["changes"].append(ch)
    return ch


def extra_state(env):
    """30 Hz: seg0_mm .. seg5_mm (how far each wall segment is pressed in), segs_formed (how many are at or past the
    interference depth), ring_lift_mm (the ring above where it hangs), rod_slip_mm (the rod through the sleeve),
    rod_tilt_deg, lifted (latched: the ring has risen LIFT_MM). Events: segment_formed (per segment), lifted."""
    st = getattr(env, "_vs", None)
    if st is None:
        st = env._vs = {"formed": [False] * N_SEG, "lifted": False, "changes": [], "hold": [0] * N_SEG}
    sp = env.spec
    pressed, lift, slip, tilt = swage_geom(env)
    # A fraction of the way to the rod, not all of it: judging at the rod's own surface made the count depend on how
    # deeply PhysX let the contact sink, and the declared drive seats the last of it anyway.
    need = SWAGE_FRAC * 1000.0 * (sp["sleeve"]["travel"] - sp["sleeve"]["interfere"])
    confined = sum(1 for d in pressed if d >= need)
    for i, d in enumerate(pressed):
        # SWAGE_HOLD samples in a row, not one: the latch is irreversible, and a single frame of the settling
        # transient at spawn once armed a segment that nothing had touched -- it then sat at its travel limit for
        # the whole episode with 0.0 N of tool contact against it.
        st["hold"][i] = st["hold"][i] + 1 if (d >= need and confined >= SWAGE_CONFINE) else 0
        if not st["formed"][i] and st["hold"][i] >= SWAGE_HOLD:
            st["formed"][i] = True
            ch = _set_swaged(env, i)
            env.event("segment_formed", segment=i, pressed_mm=round(d, 3), joint=ch["joint"],
                      declared_change=ch["change"], bears_N=ch["bears_N"],
                      label="declared: a wall segment is swaged down onto the rod and now bears on it")
    if not st["lifted"] and lift >= LIFT_MM and abs(slip) <= SLIP_MM:
        st["lifted"] = True
        env.event("lifted", ring_lift_mm=round(lift, 1), label="the proof weight is up")
    out = {f"seg{i}_mm": round(d, 3) for i, d in enumerate(pressed)}
    out.update({"segs_formed": int(sum(st["formed"])), "ring_lift_mm": round(lift, 2),
                "rod_slip_mm": round(slip, 2), "rod_tilt_deg": round(tilt, 3), "lifted": bool(st["lifted"])})
    return out


def audit_extra(env):
    st = getattr(env, "_vs", None)
    return {"declared_joint_changes": list(st["changes"]) if st else [],
            "note": "the sleeve is a free core ring with six wall segments, each on a radial prismatic joint "
                    "(limits [-travel, 0], a spring drive whose force cap is that segment's hidden breakaway force). "
                    "The ONE declared change is per segment and happens once: when a segment has been pressed down "
                    "onto the rod its drive's target moves to the joint's limit and its stiffness rises to "
                    "seg_N / interfere, so the drive then bears inward on the rod with about the breakaway force and "
                    "the segment cannot spring back. That stands in for the plastic work of swaging, which is not "
                    "simulated. Nothing is welded and nothing is attached: the grip on the rod that the proof load "
                    "tests is contact friction, and the lift is judged from the ring's height."}


def hud(env):
    try:
        pressed, lift, slip, _ = swage_geom(env)
        n = sum(1 for d in pressed if d >= 1000.0 * (env.spec["sleeve"]["travel"] - env.spec["sleeve"]["interfere"]))
        return f"Measured: {n}/6 segments swaged · ring {lift:+.0f} mm · rod slipped {slip:+.1f} mm"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec
    pressed, lift, slip, tilt = swage_geom(env)
    s = env.part_state("sleeve"); r = env.part_state("rod"); g = env.part_state("ring")
    objs = {
        "sleeve": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(),
                   "wall_m": sp["sleeve"]["wall"], "len_m": sp["sleeve"]["len"], "n_segments": N_SEG,
                   "segments_pressed_mm": [round(d, 3) for d in pressed],
                   "note": "pos = the middle of the sleeve's core band; its bore and how hard each segment moves are "
                           "not reported"},
        "rod": {"pos": np.round(r["pos"], 5).tolist(), "quat_wxyz": np.round(r["quat_wxyz"], 5).tolist(),
                "r_m": ROD_R, "main_r_m": ROD_MAIN_R, "top_z": sp["rod"]["top_z"], "mass_kg": sp["rod"]["mass"],
                "foot_top_z": sp["rod"]["foot_top_z"], "stop_z": sp["rod"]["stop_z"],
                "tilt_deg": round(tilt, 3), "slip_mm": round(slip, 2),
                "note": "pos = the bottom of its foot; it stands 60 mm deep in the holder. Stepped: a 15 mm foot, a "
                        "12 mm middle the proof ring rides, a 15 mm stop the sleeve sits on, and the 12 mm spigot "
                        "inside the sleeve"},
        "ring": {"pos": np.round(g["pos"], 5).tolist(), "ri_m": sp["ring"]["ri"], "ro_m": sp["ring"]["ro"],
                 "t_m": sp["ring"]["t"], "mass_kg": sp["ring"]["mass"], "lift_mm": round(lift, 2),
                 "note": "the proof weight; its 14 mm bore passes the rod's 12 mm middle and rests on the step at its "
                         "bottom"},
    }
    fx = {"holder": {"xy": sp["rod"]["xy"], "top_z": sp["holder"]["top_z"], "socket_r_m": sp["holder"]["socket_r"],
                     "note": "static; the rod's foot stands 60 mm deep in its socket"},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15,
                         "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0,
         "grip_force_limit_N": 70, "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either "
                  "direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design "
                                  "designs/<name>/ (once per design, 60 s charged to the episode clock, at most 3 "
                                  "prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The shop's fixed cameras (640 x 480, RGB + depth). They do not follow the seed: both sleeve cameras are aimed at the
    middle of the rod's range (make_spec), wide enough to show the sleeve wherever the rod stands."""
    x, y = 0.46, 0.02
    return {
        "overview": MAIN_CAM,
        "sleeve_side": ((x + 0.20, y - 0.16, SLEEVE_Z + 0.01), (x, y, SLEEVE_Z), 38.0),
        "sleeve_top": ((x + 0.02, y, SLEEVE_Z + 0.22), (x, y, SLEEVE_Z), 28.0),
    }
