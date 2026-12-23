"""A free washer cover held by four independent, spring-return corner clips.

The tank supports the guides. No joint or drive acts on the casting. The two
undercuts remain blind and the placement of the clips is independent of them.
"""
from __future__ import annotations
import json, math
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema, UsdLux

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials

ROOT = S.ROOT                                 # "/World/Cell" in both platforms: prim paths are unchanged

TASK_ID = "keyed-cover-off-the-tank"
TITLE = 'Keyed cover off the tank'
GOAL = "Take the square access cover off the parts-washer tank and lay it flat on the grey bench mat."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = "Tool change and 3D print = assumed black-box service · four spring-return clips · solvent-wetted surfaces mu 0.05 (declared)"
INTRO_LINE = ("Open set: stock fingers + 3D printer (<= 3 prints). Hidden on a held-out instance: which opposed pair "
              "of cast pockets is the lifting keyway pair, and the depth of the undercut inside it.")

BENCH_Z = 0.78
TANK_TOP = 0.900
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.28, -1.02, 1.56), (0.36, -0.05, 0.90), 26.0)
PIP_OFF = (0.19, -0.21, 0.15)
PIP_FOCAL = 40.0
PARTS = {"cover": ROOT + "/Cover"}
SEALABLE = {"cover": False}   # cast anti-slip ribbing (2.5 mm relief, 12 mm pitch -> no flat patch wider than
                              # 9.5 mm, below the printer's 10 mm minimum lip) AND a solvent film: no vacuum seal
DECLARED_JOINTS = [ROOT + "/ClipGuide"]
GEN = str(S.GENERATED)                        # procedural backdrop images, from the platform
HDRI = S.SKIES + "/Indoor/carpentry_shop_01_4k.hdr"

FRICTION_ANCHORS = True       # measure how much of the lift is friction-borne vs normal-borne on the undercut
PHYS_DT = 1.0 / 240.0
IK_SMOOTH = True              # long outboard arms on the key: damp Lula null-space jumps
FAST_CONTACTS = True          # the cover carries 75 box colliders; pair force must be the total over shape pairs

# ---------------------------------------------------------------------------------------------- cover geometry (m)
C_SIDE = 0.240                # cover plate 240 x 240
C_PLATE = 0.009               # plate thickness
C_UNDER = 0.009               # underside rim rail / pocket boss height -> cover total height 18.0 mm
C_RAIL_W = 0.010              # width of the underside peripheral rim rail
C_RIB_W, C_RIB_H, C_RIB_P = 0.0025, 0.0025, 0.012     # cast anti-slip ribs on the top face
P_RAD = 0.080                 # pocket centre distance from the cover centre
P_ALONG, P_ACROSS = 0.044, 0.013                      # pocket mouth 44 (tangential) x 13 (radial)
P_NECK = 0.0065               # neck depth below the top face
P_DEPTH = 0.0125              # total pocket depth below the top face (cavity = P_NECK..P_DEPTH)
B_ALONG, B_ACROSS = 0.060, 0.034                      # underside pocket boss
REBATE = 0.2414               # rebate 0.7 mm clearance per side
TANK_PLATE_T = 0.024          # tank top plate thickness (rebate 18 mm deep leaves a 6 mm floor)
COVER_MU = 0.05               # declared: solvent-flooded surfaces
UNDERCUT_MIN = 0.0075         # declared undercut-depth interval. ONE source of truth: the sampler draws from it,
UNDERCUT_MAX = 0.0085         # privileged_observation publishes the mass range over it, and instruction.md quotes
                              # it. A second copy of these numbers is a number no table regenerates (FINDINGS 24).

# ------------------------------------------------------------------------------- the turn, and the drop zone it sets
# How far the tank turns on the bench, either way (review K3).  Everything the turn reaches is DERIVED from this one
# number.  The first cut of K3 set the turn and the mat independently and the mat then could not receive a turned
# cover at all: gate oracle1 (seed 1, tank at 19.84 deg) put every predicate but `cover_on_mat` at ok, with the worst
# plate corner 4.51 mm OUTSIDE the mat.  The coupling is now written down and asserted instead of assumed.
TANK_YAW_MAX = 20.0
COVER_YAW_JITTER = 0.15       # the cover's own freedom inside the rebate, deg; it adds to the tank's turn
# Nothing re-squares the cover between the rebate and the mat, so the mat has to take a C_SIDE square turned by up to
# TANK_YAW_MAX + COVER_YAW_JITTER.  A square of side s turned by th has an axis-aligned half-extent of
# (s/2)(cos th + sin th): 1.2833x at 20.15 deg, i.e. 28% wider than square-on.  On top of that verify.py wants every
# plate corner inside the mat by its own margin, and the carry has to land somewhere near the centre.
_ON_MAT_MARGIN = 0.005        # MIRRORS verify.py TOL["on_mat_margin_mm"].  The two files run in different containers
                              # and share no module, so checks/check_layout.py asserts that they still agree.
_PLACE_SLACK = 0.010          # the reference lands 0.98 mm from the mat centre (gate oracle1), so this is 10x over
_MAT_HALF_NEEDED = ((C_SIDE / 2) * (math.cos(math.radians(TANK_YAW_MAX + COVER_YAW_JITTER))
                                    + math.sin(math.radians(TANK_YAW_MAX + COVER_YAW_JITTER)))
                    + _ON_MAT_MARGIN + _PLACE_SLACK)
MAT_SIDE = 0.350              # stock 350 mm square bench mat, the next size up from _MAT_HALF_NEEDED (169.0 mm half)
MAT_XY = (0.400, -0.360)      # nominal mat centre; the seed moves it +-20 mm about this. The mat CAMERA is aimed
                              # from here too, so the two cannot drift apart again - see CAMERAS().
PLACE_JITTER = 0.020          # how far a seed moves the tank and the mat from their nominal centres, in x and y

# The bench the whole cell stands on (x0, x1, y0, y1). It reached y = -0.50 while the mat was 300 mm deep and centred
# at -0.300. Review K3 moved the mat out and MAT_SIDE grew it, which put the mat's near edge at -0.555 on the worst
# jitter: 55 mm of rubber mat hanging off the bench, recorded into a video before it was caught. The bench is a prop,
# and its depth is per-task in this repository (tasks here run from -0.48 to -0.78), so the prop is what gives.
# It is NOT derived from the mat -- a bench is its own object - but it has to contain it, and that is asserted rather
# than left to be noticed in a render. checks/check_layout.py tests every seed's tank and mat against these extents;
# scene.workspace() must not be used for that, it is the ROBOT's reach and is far larger than the bench.
BENCH_XY = (-0.30, 0.74, -0.62, 0.40)
assert BENCH_XY[2] <= MAT_XY[1] - PLACE_JITTER - MAT_SIDE / 2 - 0.040, (
    "the bench ends at y=%.3f but the mat reaches y=%.3f"
    % (BENCH_XY[2], MAT_XY[1] - PLACE_JITTER - MAT_SIDE / 2))
assert MAT_SIDE / 2 >= _MAT_HALF_NEEDED, (
    "mat %.0f mm cannot receive a %.0f mm cover turned %.2f deg: needs %.1f mm across"
    % (MAT_SIDE * 1000, C_SIDE * 1000, TANK_YAW_MAX + COVER_YAW_JITTER, 2 * _MAT_HALF_NEEDED * 1000))


def make_spec(seed, variant=None):
    rng = np.random.default_rng(7700 + seed)
    j = lambda s: float(rng.uniform(-s, s))
    tc = [0.420 + j(PLACE_JITTER), 0.120 + j(PLACE_JITTER)]
    tank_yaw = j(TANK_YAW_MAX)     # the whole tank turns on the bench: the rebate, the plate and the ribbing with it,
                                   # so neither the approach direction nor the keyway line can be assumed (review K3)
    lift_axis = "y" if rng.random() < 0.5 else "x"
    d = float(rng.uniform(UNDERCUT_MIN, UNDERCUT_MAX))   # same draw as the literals it replaces: same call, same args
    cover_h = C_PLATE + C_UNDER
    rebate_floor = TANK_TOP - cover_h
    spec = {
        "task": TASK_ID, "seed": int(seed),
        "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012], "clear_top_z": TANK_TOP + 0.22,
        "tank": {"center_xy": tc, "yaw_deg": tank_yaw, "top_z": TANK_TOP, "plate": [0.420, 0.340],
                 "plate_t": TANK_PLATE_T,
                 "rebate": REBATE, "rebate_floor_z": rebate_floor, "body_bottom_z": BENCH_Z,
                 "wetted_mu": COVER_MU},
        "cover": {"splash_curb": {"outer_side": .228, "width": .004, "height": .012},
                  "side": C_SIDE, "plate_t": C_PLATE, "under_h": C_UNDER, "height": cover_h, "rail_w": C_RAIL_W,
                  "rib": [C_RIB_W, C_RIB_H, C_RIB_P], "mu": COVER_MU,
                  "pocket_radius": P_RAD, "pocket_mouth": [P_ALONG, P_ACROSS], "neck_depth": P_NECK,
                  "pocket_depth": P_DEPTH, "boss": [B_ALONG, B_ACROSS],
                  "yaw_deg": j(COVER_YAW_JITTER), "clearance_per_side": (REBATE - C_SIDE) / 2,
                  "lift_axis": lift_axis, "undercut_depth": d},
        # The mat sits 60 mm further from the tank than it did before review K3: at 20 deg of tank yaw the plate's
        # corner swings 62 mm further in -y (0.210 sin20 + 0.170 cos20 = 231.6 mm of half-extent against 170 mm
        # square-on), and with both placements free to 20 mm the old centre left the two overlapping.  Its SIZE is
        # derived, not chosen: see MAT_SIDE.  It was 320 x 300 while the tank stood square, which a turned cover
        # overruns in y by 4.5 mm.
        "mat": {"center_xy": [MAT_XY[0] + j(PLACE_JITTER), MAT_XY[1] + j(PLACE_JITTER)],
                "size": [MAT_SIDE, MAT_SIDE], "t": 0.002,
                "top_z": BENCH_Z + 0.002, "mu": 0.75},
        "station": {"center_xy": [-0.02, 0.61], "top_z": BENCH_Z + 0.30, "opening": [0.30, 0.25], "depth": 0.27},
        "clips": {"reach": 0.004, "inner_end": 0.078, "outer_end": 0.134,
                  "bottom": 0.004, "step": 0.010, "top": 0.026, "tab": .124,
                  "hood_inner": .127, "hood_bottom": .036, "hood_top": .041, "stroke": 0.016, "spring_N_m": 180.0},
        "limits": {"cover_contact_N": 150.0, "tank_plate_contact_N": 60.0},
        # The LEAK TEST's list, not task.toml's hidden_property list. undercut_depth stays here because the published
        # mass must not be a function of it (the casting gets lighter as the undercut deepens), even though review K3
        # moved it out of hidden_property: nothing a solution does depends on its value.
        "hidden": ["cover.lift_axis (which opposed pocket pair is the keyway pair)", "cover.undercut_depth"],
    }
    spec["cover"]["mass"] = round(cover_mass(spec), 4)
    _assert_hidden_not_published(spec)   # FINDINGS 12c: no gate tests for a task being too easy, so test it here
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [0.775, 1.45]}


# ---------------------------------------------------------------------------------------------- cover decomposition
def pockets(spec):
    """The four cast pockets, in cover-local metres. Each entry: centre, the neck rect and the cavity rect
    (x0,x1,y0,y1). The keyway pair's cavity is the neck rect widened OUTWARD by the hidden undercut depth; the dog
    pair's cavity equals its neck rect. From above the two are identical."""
    cv = spec["cover"]; R = cv["pocket_radius"]; al, ac = cv["pocket_mouth"]; d = cv["undercut_depth"]
    out = []
    for name, (cx, cy) in (("y+", (0.0, R)), ("y-", (0.0, -R)), ("x+", (R, 0.0)), ("x-", (-R, 0.0))):
        keyed = name[0] == cv["lift_axis"]
        if name[0] == "y":                       # long axis x, radial axis y
            neck = (cx - al / 2, cx + al / 2, cy - ac / 2, cy + ac / 2)
            sg = 1.0 if cy > 0 else -1.0
            cav = neck if not keyed else (neck[0], neck[1], neck[2] - (d if sg < 0 else 0.0), neck[3] + (d if sg > 0 else 0.0))
            boss = (cx - B_ALONG / 2, cx + B_ALONG / 2, cy - B_ACROSS / 2, cy + B_ACROSS / 2)
        else:                                    # long axis y, radial axis x
            neck = (cx - ac / 2, cx + ac / 2, cy - al / 2, cy + al / 2)
            sg = 1.0 if cx > 0 else -1.0
            cav = neck if not keyed else (neck[0] - (d if sg < 0 else 0.0), neck[1] + (d if sg > 0 else 0.0), neck[2], neck[3])
            boss = (cx - B_ACROSS / 2, cx + B_ACROSS / 2, cy - B_ALONG / 2, cy + B_ALONG / 2)
        out.append({"name": name, "center": (cx, cy), "keyed": keyed, "neck": neck, "cavity": cav, "boss": boss,
                    "radial": ("y" if name[0] == "y" else "x"), "sign": sg})
    return out


def _rect_minus(outer, holes):
    """Decompose `outer` (x0,x1,y0,y1) minus axis-aligned `holes` into a minimal set of y-band strips.
    Returns a list of (x0,x1,y0,y1). Holes must lie inside `outer` and not overlap each other."""
    X0, X1, Y0, Y1 = outer
    ys = sorted({Y0, Y1} | {v for h in holes for v in (h[2], h[3]) if Y0 < v < Y1})
    out = []
    for ya, yb in zip(ys[:-1], ys[1:]):
        if yb - ya < 1e-9:
            continue
        ym = (ya + yb) / 2
        cuts = sorted((h[0], h[1]) for h in holes if h[2] - 1e-12 <= ym <= h[3] + 1e-12)
        x = X0
        for hx0, hx1 in cuts:
            if hx0 - x > 1e-9:
                out.append((x, hx0, ya, yb))
            x = max(x, hx1)
        if X1 - x > 1e-9:
            out.append((x, X1, ya, yb))
    return out


def cover_boxes(spec):
    """Every box of the cover, in cover-local metres: (x0,x1,y0,y1,z0,z1, kind). The body origin is the cover's
    centre in xy and its mid-height in z, so the top face is at +height/2."""
    cv = spec["cover"]; h2 = cv["height"] / 2; half = cv["side"] / 2
    z_top = +h2                                   # plate top face
    z_mid = z_top - cv["plate_t"]                 # plate / underside boundary
    z_bot = -h2
    z_neck = z_top - cv["neck_depth"]             # cavity roof (the undercut lip)
    z_cav = z_top - cv["pocket_depth"]            # cavity floor
    pk = pockets(spec)
    out = []
    # Keep the contact face continuous over the full height of the casting.
    # A split at the plate underside creates a spurious step for a sliding toe.
    inset = half - cv["rail_w"]
    core = (-inset, inset, -inset, inset)
    for rect in _rect_minus((-half, half, -half, half), [core]):
        out.append((*rect, z_bot, z_top, "rail"))
    for opening, low, high in (("neck", z_neck, z_top), ("cavity", z_mid, z_neck)):
        for rect in _rect_minus(core, [p[opening] for p in pk]):
            out.append((*rect, low, high, "plate"))
    # Underside pocket bosses: a frame around the cavity for the cavity band, solid below it
    for p in pk:
        for r in _rect_minus(p["boss"], [p["cavity"]]):
            out.append((*r, z_cav, z_mid, "boss"))
        out.append((*p["boss"], z_bot, z_cav, "boss"))
    curb = cv["splash_curb"]
    outer = curb["outer_side"] / 2
    inner = outer - curb["width"]
    # Cast anti-slip ribs on the top face, running along x, pitch C_RIB_P, split around the pocket mouths
    rw, rh, rp = cv["rib"]
    n = int(math.floor((cv["side"] - rw) / (2 * rp)))
    for k in range(-n, n + 1):
        yc = k * rp
        y0, y1 = yc - rw / 2, yc + rw / 2
        gaps = sorted((p["neck"][0] - 0.0005, p["neck"][1] + 0.0005) for p in pk
                      if p["neck"][2] - 0.0005 < y1 and p["neck"][3] + 0.0005 > y0)
        if abs(yc) + rw / 2 > inner:
            continue
        x = -inner
        for gx0, gx1 in gaps:
            if gx0 - x > 1e-9:
                out.append((x, gx0, y0, y1, z_top, z_top + rh, "rib"))
            x = max(x, gx1)
        if inner - x > 1e-9:
            out.append((x, inner, y0, y1, z_top, z_top + rh, "rib"))
    # A raised splash rim leaves a flat bearing band under the corner toes.
    for x0, x1, y0, y1 in _rect_minus((-outer, outer, -outer, outer), [(-inner, inner, -inner, inner)]):
        out.append((x0, x1, y0, y1, z_top, z_top + curb["height"], "curb"))
    return out


def cover_mass(spec):
    """Mass from the exact box decomposition at 2700 kg/m^3 (cast aluminium)."""
    v = sum((b[1] - b[0]) * (b[3] - b[2]) * (b[5] - b[4]) for b in cover_boxes(spec))
    return 2700.0 * v


def cover_mass_range(spec):
    """Round outwards so the reported interval encloses both possible extrema."""
    import copy
    bounds = []
    for d, rounding in ((UNDERCUT_MAX, math.floor), (UNDERCUT_MIN, math.ceil)):
        alt = copy.deepcopy(spec)
        alt["cover"]["undercut_depth"] = d
        bounds.append(rounding(1000 * cover_mass(alt)) / 1000)
    return bounds


def _published_surface(spec):
    """privileged_observation()'s payload for `spec`, with the live pose held fixed so only spec-derived fields vary.

    Calls the REAL function rather than a list of field names: a list goes stale the moment a field is added, which
    is how `mass_kg` survived several rounds of gate work (FINDINGS 12c names the same defect in yl_plate_capture).
    """
    class _FrozenPose:
        def __init__(self, s):
            self.spec = s

        def part_state(self, _name):
            return {"pos": np.zeros(3), "quat_wxyz": np.array([1.0, 0.0, 0.0, 0.0])}

    return json.dumps(privileged_observation(_FrozenPose(spec)), sort_keys=True, default=repr)


def _assert_hidden_not_published(spec):
    """FINDINGS 12c: a leak makes a task EASIER and no verifier tests for being too easy, so assert it where the
    scene is built, not in the verifier. The Oracle still passes, the controls still score 0 and the self-check
    still exits 0 while a hidden scalar is published outright.

    This DIFFERENTIATES the published surface with respect to each declared hidden field instead of enumerating
    fields: re-publish anything that is a function of the undercut depth or of the keyway axis and this raises
    here, in make_spec, where it was written.

    WHAT IT CANNOT SEE, stated because a check that cannot run must say so (FINDINGS 26). `pos` and `quat_wxyz`
    come from env.part_state() at run time, and make_spec has no env, so _published_surface() holds the pose
    fixed and this assertion covers only the SPEC-DERIVED published fields. The live pose is safe here for a
    separate, structural reason rather than because this checked it: the cover's overall height is C_PLATE +
    C_UNDER, both module constants, and the undercut is interior, so no placement in make_spec is a function of
    the depth. yl_plate_capture leaked exactly this way (`pos[2] = shelf_top + t/2`, FINDINGS 12c), so a future
    edit that makes any seating height depend on a hidden quantity will NOT be caught here.
    """
    import copy
    base = _published_surface(spec)
    cv = spec["cover"]
    probes = [("cover.undercut_depth", "undercut_depth", UNDERCUT_MIN),
              ("cover.undercut_depth", "undercut_depth", UNDERCUT_MAX),
              ("cover.lift_axis", "lift_axis", "y" if cv["lift_axis"] == "x" else "x")]
    for label, key, value in probes:
        if cv[key] == value:
            continue
        alt = copy.deepcopy(spec)
        alt["cover"][key] = value
        alt["cover"]["mass"] = round(cover_mass(alt), 4)
        if _published_surface(alt) != base:
            raise AssertionError(
                "HIDDEN FIELD PUBLISHED: privileged_observation() changes when %s is moved to %r, so a solver can "
                "invert it. Publish a range over the declared interval instead of the instance's value, as "
                "cover_mass_range() does, or move the quantity off the published surface. seed=%r"
                % (label, value, spec.get("seed")))


# ---------------------------------------------------------------------------------------------- authoring
def add_backdrop(A, spec):
    """Visual-only workshop: painted block wall, epoxy floor with walkway lines, a solvent drum and a parts cart."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("EpoxyGrey", (.32, .34, .36), .4, .05), .001, 2.0)
    A.box(P + "/BackWall", (-1.31, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("BlockWall", (.74, .72, .68), .9), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.45, 1.6), (6.0, 0.12, 3.2), A.mat("WallGrey", (.70, .72, .74), .8), .002, 3.0)
    yl = A.mat("WalkLine", (.9, .75, .1), .5)
    A.box(P + "/LineA", (0.4, -0.78, 0.0006), (5.0, 0.06, 0.0012), yl, .0003)
    for name, asset, xy, yaw in [("Rack", "industrialsteelshelving_a08", (-0.90, 0.35), 90.0),
                                 ("Drum", "steeldrum_a03", (1.45, -0.95), 0.0),
                                 ("ToteA", "tote_b02", (1.05, 0.95), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    lamp = A.mat("HighBay", (.95, .95, .95), .3, 0, emissive=(9., 8.6, 8.0))
    for i, x in enumerate((-0.2, 1.0)):
        A.prism(P + f"/Lamp{i}", (x, 0.1, 3.0), 0.25, 0.04, lamp, 32)
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("EpoxyGrey", (.32, .34, .36), .4), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    top = S.textured(A, "BenchSteel", S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_Color.jpg",
                     S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_Roughness.jpg",
                     S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_NormalGL.jpg", uv=(2, 2), tint=(.75, .77, .80))
    frame = A.mat("BenchOrange", (.80, .35, .06), .45, .2)
    x0, x1, y0, y1 = BENCH_XY
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04),
                   A.pmat("bench", .5, .45))
    for x in (x0 + 0.05, x1 - 0.05):
        for y in (y0 + 0.05, y1 - 0.05):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"),
                  (x, y, (BENCH_Z - 0.04) / 2), (0.06, 0.06, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012),
          A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.25, .27, .30), stripe=(.95, .55, .05), cabinet=True)
    info["tank"] = add_tank(A, spec)
    add_clips(A, spec)
    info["mat"] = add_mat(A, spec)
    info["cover"] = add_cover(A, spec)
    return info


def add_tank(A, spec):
    """Benchtop parts-washer tank (static): a raised box standing ON the bench with a machined top plate and a square
    rebate whose flat floor carries the cover. Built from exact boxes, so the rebate keeps its shape exactly."""
    t = spec["tank"]; cx, cy = t["center_xy"]; px, py = t["plate"]
    zt = t["top_z"]; zf = t["rebate_floor_z"]; zp = zt - t["plate_t"]; zb = t["body_bottom_z"]
    r2 = t["rebate"] / 2
    cast = A.mat("TankGrey", (.40, .43, .46), .5, .3)
    machined = A.mat("TankMachined", (.68, .70, .72), .22, 1.)
    wet = A.mat("SolventWet", (.52, .56, .58), .12, .6)
    pm = A.pmat("tank_steel", .45, .40, "min")
    pw = A.pmat("tank_wet", t["wetted_mu"], t["wetted_mu"] - .005, "min")
    # every child below is in TANK-LOCAL coordinates, so the whole assembly turns with this one xform
    P = ROOT + "/Tank"; A.xform(P, (cx, cy, 0.0), t["yaw_deg"])
    # tank body: four walls (visual + collider) standing on the bench, closed by the rebate floor above
    wall = 0.016
    for nm, c, s in (("Wx-", (-px / 2 + wall / 2, 0, (zb + zp) / 2), (wall, py, zp - zb)),
                     ("Wx+", (px / 2 - wall / 2, 0, (zb + zp) / 2), (wall, py, zp - zb)),
                     ("Wy-", (0, -py / 2 + wall / 2, (zb + zp) / 2), (px - 2 * wall, wall, zp - zb)),
                     ("Wy+", (0, py / 2 - wall / 2, (zb + zp) / 2), (px - 2 * wall, wall, zp - zb))):
        A.box(P + "/Body/" + nm, c, s, cast, .003)
        A.collider_box(P + "/Body/" + nm + "Col", c, s, pm)
    A.box(P + "/Body/Basin", (0, 0, zb + 0.004), (px - 2 * wall, py - 2 * wall, 0.008), wet, .002)
    # top plate: a frame around the rebate (full plate thickness) + the 6 mm rebate floor
    for r in _rect_minus((-px / 2, px / 2, -py / 2, py / 2), [(-r2, r2, -r2, r2)]):
        c = ((r[0] + r[1]) / 2, (r[2] + r[3]) / 2, (zp + zt) / 2)
        s = (r[1] - r[0], r[3] - r[2], zt - zp)
        nm = f"Plate_{int(1e4*r[0])}_{int(1e4*r[2])}".replace("-", "m")
        A.box(P + "/" + nm, c, s, machined, .0008)
        A.collider_box(P + "/" + nm + "Col", c, s, pw)
    A.box(P + "/RebateFloor", (0, 0, (zp + zf) / 2), (t["rebate"], t["rebate"], zf - zp), wet, .0008)
    A.collider_box(P + "/RebateFloorCol", (0, 0, (zp + zf) / 2), (t["rebate"], t["rebate"], zf - zp), pw)
    # the same cast anti-slip ribbing on the tank top plate (the cover's pattern continues across the joint)
    rw, rh, rp = spec["cover"]["rib"]
    n = int(math.floor((py - rw) / (2 * rp)))
    for k in range(-n, n + 1):
        yc = k * rp
        if abs(yc) < r2 + rw:                       # the rebate interrupts the ribs; skip those that cross it
            for sx in (-1, 1):
                c = (sx * (px / 4 + r2 / 2), yc, zt + rh / 2); s = (px / 2 - r2, rw, rh)
                A.box(P + f"/Rib_{k}_{sx}", c, s, machined, .0004)
        else:
            A.box(P + f"/Rib_{k}", (0, yc, zt + rh / 2), (px, rw, rh), machined, .0004)
    A.box(P + "/Nameplate", (px / 2 + 0.0005, 0, zp - 0.030), (0.001, 0.05, 0.018),
          A.mat("PlateAlu", (.78, .78, .76), .35, .8), .0003)
    return {"tank": P, "rebate_floor_z": zf}


def clip_frames(spec):
    """Rest centre and unit travel direction in the world frame, in a fixed order."""
    tank = spec["tank"]
    radius = spec["cover"]["side"] / 2
    for i in range(4):
        angle = math.radians(tank["yaw_deg"] + 90 * i)
        diag = angle + math.pi / 4
        direction = np.array([math.cos(diag), math.sin(diag), 0.0])
        origin = np.array([*tank["center_xy"], tank["top_z"]]) + math.sqrt(2) * radius * direction
        yield i, origin, direction, angle


def z_rotation(angle):
    return Gf.Quatf(math.cos(angle / 2), 0, 0, math.sin(angle / 2))


def add_angle(A, path, start, inner, outer, low, high, material, pm):
    """Extrude an L section in the local corner frame, without double-counting its elbow."""
    for label, (x0, x1, y0, y1) in (("A", (start, outer, inner, outer)),
                                    ("B", (inner, outer, start, inner))):
        xyz = ((x0+x1)/2, (y0+y1)/2, (high+low)/2)
        size = (x1-x0, y1-y0, high-low)
        A.box(path + label, xyz, size, material, .00045)
        A.collider_box(path + label + "Col", xyz, size, pm, .0005)


def add_clips(A, spec):
    c = spec["clips"]
    radius = spec["cover"]["side"] / 2
    lo, hi = c["inner_end"] - radius, c["outer_end"] - radius
    edge = -c["reach"]
    material = A.mat("Retainer", (.87, .30, .04), .32, .6)
    guide = A.mat("SlideHousing", (.15, .17, .19), .45, .5)
    wet = A.pmat("clip_wet", COVER_MU, COVER_MU - .005, "min")
    for i, origin, direction, angle in clip_frames(spec):
        path = ROOT + f"/Clip{i}"
        S._rigid(A, path, origin.tolist(), math.degrees(angle), .14)
        # The low flange retains the cover. Its raised tab moves under a
        # fixed splash hood protecting the carriage and the return spring.
        add_angle(A, path + "/Toe", lo, edge, hi, c["bottom"], c["step"], material, wet)
        add_angle(A, path + "/Tab", lo, c["tab"] - radius, hi, c["step"], c["top"], material, wet)
        guard = ROOT + f"/Hood{i}"
        A.xform(guard, origin.tolist(), math.degrees(angle))
        add_angle(A, guard + "/Roof", -.048, c["hood_inner"] - radius, .041,
                  c["hood_bottom"], c["hood_top"], guide, wet)
        add_angle(A, guard + "/Skirt", -.048, .036, .041, 0, c["hood_bottom"], guide, wet)
        # The spring housing is fixed to the tank behind the full stroke.
        housing = ROOT + f"/Housing{i}"
        A.xform(housing, (origin + .050 * direction).tolist(), math.degrees(angle) + 45)
        # Visual plunger telescopes inside the guide. The joint models its bore.
        A.xform(path + "/Plunger", (0, 0, 0), 45)
        A.box(path + "/Plunger/Shaft", (.026, 0, .007), (.032, .005, .005), guide, .0004)
        A.box(housing + "/Cap", (0, 0, .012), (.020, .012, .024), guide, .001)
        A.collider_box(housing + "/Col", (0, 0, .012), (.020, .012, .024), wet)
        joint = UsdPhysics.PrismaticJoint.Define(A.stage, ROOT + f"/ClipGuide{i}")
        joint.CreateBody1Rel().SetTargets([path])
        joint.CreateAxisAttr("X")
        joint.CreateLocalPos0Attr(Gf.Vec3f(*origin.tolist()))
        joint.CreateLocalRot0Attr(z_rotation(angle + math.pi / 4))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        joint.CreateLocalRot1Attr(z_rotation(math.pi / 4))
        joint.CreateLowerLimitAttr(0.0)
        joint.CreateUpperLimitAttr(c["stroke"])
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(c["spring_N_m"])
        drive.CreateDampingAttr(10.0)
        drive.CreateTargetPositionAttr(-.003)
        drive.CreateMaxForceAttr(20.0)


def clip_travel(env):
    if not hasattr(env, "_clip_handles"):
        from isaacsim.core.prims import SingleRigidPrim
        env._clip_handles = [
            (SingleRigidPrim(prim_path=ROOT + f"/Clip{i}", name=f"clip{i}"), origin, direction)
            for i, origin, direction, _ in clip_frames(env.spec)
        ]
    return [round(float(np.dot(np.asarray(handle.get_world_pose()[0]) - origin, direction)) * 1000, 3)
            for handle, origin, direction in env._clip_handles]


def add_mat(A, spec):
    """Grey rubber bench mat: the drop target (static)."""
    m = spec["mat"]; mx, my = m["center_xy"]; sx, sy = m["size"]
    rub = A.mat("MatGrey", (.26, .27, .28), .85, .0)
    A.box(ROOT + "/Mat", (mx, my, BENCH_Z + m["t"] / 2), (sx, sy, m["t"]), rub, .0006, 2.0)
    A.collider_box(ROOT + "/MatCol", (mx, my, BENCH_Z + m["t"] / 2), (sx, sy, m["t"]), A.pmat("mat_rubber", m["mu"], m["mu"] - .05))
    return {"mat": ROOT + "/Mat", "top_z": m["top_z"]}


def add_cover(A, spec):
    """The cast access cover: ONE free rigid body whose collision is a set of EXACT PhysX boxes (no convex
    decomposition anywhere), so the 13 mm pocket necks and the internal undercut lips keep their nominal shape."""
    cv = spec["cover"]; t = spec["tank"]; cx, cy = t["center_xy"]
    zc = t["rebate_floor_z"] + cv["height"] / 2 + 0.0002          # 0.2 mm settle gap
    PB = PARTS["cover"]
    # cv["yaw_deg"] is the cover's rotation WITHIN its rebate (the 0.7 mm perimeter clearance permits no more);
    # its world yaw is that plus the tank's, because the rebate turned with the tank.
    S._rigid(A, PB, (cx, cy, zc), t["yaw_deg"] + cv["yaw_deg"], cv["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PB)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("cover_wet", cv["mu"], cv["mu"] - .005, "min")
    castv = A.mat("CoverCast", (.60, .62, .63), .45, .35)
    ribv = A.mat("CoverRib", (.56, .58, .59), .40, .35)
    for i, (x0, x1, y0, y1, z0, z1, kind) in enumerate(cover_boxes(spec)):
        c = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2); s = (x1 - x0, y1 - y0, z1 - z0)
        A.box(PB + f"/Vis/{kind}{i:03d}", c, s, ribv if kind == "rib" else castv, .0004)
        A.collider_box(PB + f"/Col/{kind}{i:03d}", c, s, pm, .0005)
    return {"cover": PB, "boxes": len(cover_boxes(spec))}


def add_lights(A, spec):
    rects = [("HighBayA", (-0.1, 0.1, 2.9), (1.0, 1.0), 1500., 4700.),
             ("HighBayB", (1.0, 0.1, 2.9), (1.0, 1.0), 1500., 4700.),
             ("KeyFront", (1.7, -1.5, 1.9), (1.2, 0.9), 700., 5000.),
             ("RimBack", (-0.9, 0.8, 1.9), (0.8, 0.6), 350., 4200.)]
    return S.add_rect_lights(A, rects, (0.40, -0.05, 0.90), dome=(HDRI, 500., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Hood" in p: return "tank_plate"
    if "/Clip" in p or "/Housing" in p: return "tank"
    if "/Tank/Plate" in p or "/Tank/RebateFloor" in p: return "tank_plate"
    if "/Tank/" in p: return "tank"
    if "/MatCol" in p or "/Mat" in p: return "mat"
    if "/Bench/" in p: return "bench"
    return None


def _flush(env):
    st = getattr(env, "_yl", None)
    if st is not None and st["k"] is not None:
        env._yl_up = max(getattr(env, "_yl_up", 0.0), st["fn"] / PHYS_DT)
        env._yl_fr = max(getattr(env, "_yl_fr", 0.0), st["ff"] / PHYS_DT)
        st.update(k=None, fn=0.0, ff=0.0)


def on_contact_wants(n0, n1):
    return "cover" in (n0, n1) and (n0.startswith("tool:") or n1.startswith("tool:")
                                    or n0.startswith("robot:") or n1.startswith("robot:"))


def on_contact(env, n0, n1, points, friction=()):
    """Split the VERTICAL load between the tool and the cover into its normal part (the undercut lip bearing on the
    boss's horizontal top face) and its friction part (anything carried by a friction anchor). Diagnostic only - no
    predicate reads it - but it is the evidence that the lift runs through a positive undercut and not through
    friction, which is the whole claim of this task.

    Both quantities are sums of |impulse_z|, NOT of the signed +z component, and that is deliberate. The runtime
    sorts the two body names before calling this hook (`nb_env.py`: `if n0 > n1: n0, n1 = n1, n0`) but passes
    PhysX's impulses unchanged, and PhysX's sign is relative to ITS collider0/collider1 ordering, not to the sorted
    pair. A signed `max(0.0, imp[2])` therefore reads the lift on some seeds and zero on others purely from the
    collider ordering - measured: the x-axis seeds reported 0.00 N of normal load through a lift that visibly
    carried 17.8 N. Taking magnitudes makes the quantity ordering-independent; what the diagnostic then answers is
    the question the task actually asks, which is whether the vertical load between tool and cover is carried by
    NORMAL contact or by FRICTION ANCHORS, and that is decided by which list an impulse arrives in, not by its
    sign. The cost is that two prongs loading a pocket symmetrically add instead of cancelling, so the absolute
    newtons are an upper bound and only the ratio is meaningful - the same summation property already documented
    for `tool_on_cover_*`."""
    if not on_contact_wants(n0, n1):
        return
    k = env.world.current_time_step_index
    st = getattr(env, "_yl", None)
    if st is None:
        st = env._yl = {"k": None, "fn": 0.0, "ff": 0.0}
    if st["k"] != k:
        _flush(env); st["k"] = k
    st["fn"] += sum(abs(float(imp[2])) for _, imp in points)
    st["ff"] += sum(abs(float(imp[2])) for _, imp in friction)


def extra_state(env):
    _flush(env)
    up, fr = getattr(env, "_yl_up", 0.0), getattr(env, "_yl_fr", 0.0)
    env._yl_up = 0.0; env._yl_fr = 0.0
    try:
        sp = env.spec
        zt = float(env.part_state("cover")["pos"][2]) + sp["cover"]["height"] / 2
        lift = 1000.0 * (zt - sp["tank"]["top_z"])
    except Exception:
        lift = 0.0
    return {"clip_travel_mm": clip_travel(env), "lift_normal_N": round(up, 2), "lift_friction_N": round(fr, 2), "cover_above_tank_mm": round(lift, 3)}


def hud(env):
    try:
        sp = env.spec; c = env.part_state("cover")
        zt = c["pos"][2] + sp["cover"]["height"] / 2
        return f"Measured: cover top {1000 * (zt - sp['tank']['top_z']):+.1f} mm relative to the tank top (flush = 0)"
    except Exception:
        return ""


def privileged_observation(env):
    """Publish nominal pocket geometry and a seed-independent mass interval."""
    sp = env.spec; cv = sp["cover"]; t = sp["tank"]; st = env.part_state("cover")
    al, ac = cv["pocket_mouth"]; R = cv["pocket_radius"]
    return {"objects": {"cover": {
                "pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                "size_m": {"splash_curb": cv["splash_curb"], "plate": [cv["side"], cv["side"], cv["plate_t"]],
                           "overall_height": cv["height"]},
                "mass_kg_range": cover_mass_range(sp), "friction_mu": cv["mu"],
                "pockets_m": {"count": 4, "radius_from_centre": R,
                              "centres_local": [[0.0, R], [0.0, -R], [R, 0.0], [-R, 0.0]],
                              "mouth_tangential": al, "mouth_radial": ac, "depth": cv["pocket_depth"]},
                "note": ("pos and overall_height exclude the ribs and curb. Local z is the plate normal, x/y follow the "
                         "edges. Cast aluminium plate with an underside rim rail and four underside pocket bosses; "
                         "the top face carries cast anti-slip ribs 2.5 mm high at 12 mm pitch. Four cast pockets with "
                         "identical 44 x 13 mm mouths, 12.5 mm deep. The internal shape of a pocket below its neck is "
                         "not reported, and neither is THIS cover's mass: the cast mass falls as the hidden undercut "
                         "deepens, so an exact figure would give the depth away. The range spans the whole declared "
                         "undercut interval. Every wetted surface is solvent-flooded, mu 0.05.")}},
            "fixtures": {"tank": {
                    "center_xy": [round(v, 5) for v in t["center_xy"]], "yaw_deg": round(t["yaw_deg"], 3),
                    "top_plate_z": round(t["top_z"], 5),
                    "top_plate_size": t["plate"], "rebate_size": t["rebate"],
                    "corner_clip_geometry_m": {k: v for k, v in sp["clips"].items() if k != "spring_N_m"},
                    "rebate_floor_z": round(t["rebate_floor_z"], 5),
                    "cover_perimeter_clearance_per_side": round(cv["clearance_per_side"], 5),
                    "note": ("the cover sits in a square rebate machined into the tank top plate; its plate top face "
                             "is flush with the tank top plate within 0.2 mm and the perimeter gap is 0.7 mm per "
                             "side. The rebate floor is flat and the cover rests on its own underside rim rail and "
                             "pocket bosses.")},
                "bench_mat": {"center_xy": [round(v, 5) for v in sp["mat"]["center_xy"]], "size": sp["mat"]["size"],
                              "top_z": round(sp["mat"]["top_z"], 5)},
                "bench_top_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
                "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    """inventory.json: the tools at the station and their public metadata (open set: stock fingers T00 only)."""
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0,
         "grip_force_limit_N": 70, "payload_kg": 3.0,
         # Two properties of the ROBOT, not hints about a solution. The second one matters here because every
         # wetted surface in this cell is mu 0.05: combined as the minimum, no grip can raise its friction above
         # the wetted value, whatever the tool's own pads are made of.
         "notes": ("default end effector at episode start; the jaw drive pushes with up to its force limit in "
                   "either direction (closing or opening). Friction against a part is combined as the minimum "
                   "of the two coefficients.")},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a real cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "tank": ((0.59, -0.07, 1.07), (0.420, 0.120, TANK_TOP), 36.0),
        # DERIVED from the mat, not written out. The literal that used to stand here -- eye (0.55, -0.47, 0.95),
        # target (0.400, -0.300) -- was placed 20 mm outside the old 300 mm mat's near edge and aimed at its centre.
        # Review K3 moved the mat 60 mm in -y and MAT_SIDE grew it to 350 mm, which left that eye INSIDE the new
        # mat's own footprint (-0.535..-0.185), looking across it rather than at it. The expressions below reproduce
        # the old camera exactly for the old mat (+150 mm in x, half-extent + 20 mm standoff in -y, +170 mm in z,
        # target 10 mm above the bench) and now track it. Same lesson as MAT_SIDE: a number that has to follow
        # another number is computed from it, not copied next to it.
        "mat": ((MAT_XY[0] + 0.150, MAT_XY[1] - (MAT_SIDE / 2 + 0.020), BENCH_Z + 0.170),
                (MAT_XY[0], MAT_XY[1], BENCH_Z + 0.010), 38.0),
    }
