"""Contact inspection of a free plate followed by two-pin registration."""
import math

import numpy as np

TASK_ID = "inspect-grooves-and-seat-plate-standard"
TITLE = "Inspect grooves and seat plate"
GOAL = "Inspect both grooves and seat the plate on the pair of pins assigned to the deepest site."
LEVEL = "hard"
ROOT = "/World/Cell"
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((1.41, -1.28, 1.58), (.36, .035, .91), 30.)
PIP_OFF, PIP_FOCAL = (.07, -.11, .185), 42.
PARTS = {"plate": ROOT + "/Plate"}
# Air passes through the open-cell metal even on its flat lands.
SEALABLE = {"plate": False}
DECLARED_JOINTS = []
FAST_CONTACTS = True
IK_SMOOTH = True


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    def place(x, y):
        return [float(x + rng.uniform(-.008, .008)), float(y + rng.uniform(-.010, .010)), .840]

    # Each step spans one pitch, including both ends. Centre the marks on the steps.
    pitch = .010
    marks = [-.025, -.015, -.005, .005, .015, .025]
    spec = {
        "seed": int(seed), "robot_base": [0., 0., .76], "clear_top_z": 1.08,
        "station": {"center_xy": [.06, .60], "top_z": 1.06, "opening": [.28, .22], "depth": .27},
        "nest": place(.44, -.17),
        "size": [.08, .05, .025], "mass_kg": .070,
        "row_y": [-.010, .010], "site_x": marks,
        "width": .006, "length": len(marks) * pitch, "film_z": .012,
        "bore_xy": [[-.024, -.019], [.020, .019]], "bore_radius": .0038,
        "pin_radius": .0025, "pin_height": .018,
        "floor_z": rng.uniform(.0065, .009, size=(2, 6)).tolist(),
        "hidden": ["floor_z"],
        "inspection": {"radius_m": .0045, "floor_tol_m": .001, "normal_fraction": .90,
                       "min_N": .25, "max_N": 12., "sample_hz": 240,
                       "nest_xy_m": .003, "nest_z_m": .0015},
    }

    # One thin section per part. The other steps stand at least 1.5 mm higher.
    row, col = divmod(int(rng.integers(12)), 6)
    spec["floor_z"][row][col] = float(rng.uniform(.004, .005))
    # Row-major fixture order follows increasing world y, then x within a row.
    # No fixture depends on which region needs rework.
    spec["pallets"] = []
    for y in (.070, .204):
        for x in (.350, .475, .600):
            a = math.radians(float(rng.choice([-1., 1.])) * float(rng.uniform(18., 30.)))
            c, s = math.cos(a), math.sin(a)
            position = [float(x + rng.uniform(-.004, .004)), float(y + rng.uniform(-.006, .006)), .840]
            pins = [[c*u-s*v, s*u+c*v] for u, v in spec["bore_xy"]]
            spec["pallets"].append({"seat": position, "pin_xy": pins})
    return spec


def workspace(spec):
    return {"x": [-.35, .95], "y": [-.75, .85], "z": [.70, 1.48]}


def CAMERAS(spec):
    return {
        "overview": MAIN_CAM,
        "nest": ((.455, -.200, 1.19), (.44, -.17, .85), 52.),
        # Not exactly plumb: a camera that looks along world z has no "up" and renders black.
        "pins": ((.475, .135, 1.37), (.475, .137, .84), 26.),
        "side": ((.95, -.03, 1.00), (.45, -.01, .85), 25.),
    }


def _block(A, path, center, size, mat, pm, skin=0.):
    """A box. With a skin the collider is that much smaller all round and its rest offset makes up for it: same faces."""
    A.box(path, center, size, mat, bevel=.00004)
    col = A.collider_box(path + "_col", center, [s - 2*skin for s in size], pm, offset=skin + .00025)
    if skin:
        col.GetAttribute("physxCollision:restOffset").Set(skin)


def _bore_sectors(x, y, radius, height):
    """A square insert split into 24 convex sectors around an open bore."""
    n, half = 24, .0045
    inner = radius / math.cos(math.pi / n)
    rays = []
    for k in range(n):
        angle = 2 * math.pi * k / n
        a, b = math.cos(angle), math.sin(angle)
        rays.append([(x + a*r, y + b*r) for r in (inner, half / max(abs(a), abs(b)))])
    for i, (p, q) in enumerate(rays):
        r, s = rays[(i+1) % n]
        yield [(a, b, z) for z in (0., height) for a, b in (p, q, s, r)]


def _plate(A, spec):
    from robodiy_sim import author as S

    base = PARTS["plate"]
    S.rigid(A, base, spec["nest"], 0., spec["mass_kg"])
    metal = A.mat("PorousAlloy", (.43, .49, .54), .81, .44)
    pm = A.pmat("PlateContact", .65, .5)
    ink = A.mat("RegistrationInk", (.97, .20, .024), .58)
    paste = A.mat("Couplant", (.026, .11, .15), .24)
    h = spec["size"][2]

    # Without a skin, a thin flat probe that presses on a floor with a few newtons overlaps it by some
    # micrometres, and the contact normal can flip to the floor's side: the probe is thrown against the
    # wall and wedged there. With it the shapes themselves never overlap.
    def bar(key, x0, x1, y0, y1, top=h):
        _block(A, base + "/" + key, ((x0+x1)/2, (y0+y1)/2, top/2),
               (x1-x0, y1-y0, top), metal, pm, skin=.0002)

    # The ribs and end caps extend to the underside. Only the inside of
    # each blind channel changes depth. There is no hull across either bore.
    bar("Web", -.04, .04, -.007, .007)
    for i, (x, y) in enumerate(spec["bore_xy"]):
        lo, hi = (-.025, -.013) if i == 0 else (.013, .025)
        u = .0045
        bar(f"Left{i}", -.04, x-u, lo, hi)
        bar(f"Right{i}", x+u, .04, lo, hi)
        bar(f"Low{i}", x-u, x+u, lo, y-u)
        bar(f"High{i}", x-u, x+u, y+u, hi)
        for j, pts in enumerate(_bore_sectors(x, y, spec["bore_radius"], h)):
            mesh = A.hull(f"{base}/Bore{i}_{j}", pts, metal)
            A.make_collider(mesh, pm, .00025)

    for i, y in enumerate(spec["row_y"]):
        w, l = spec["width"]/2, spec["length"]/2
        bar(f"EndA{i}", -.04, -l, y-w, y+w)
        bar(f"EndB{i}", l, .04, y-w, y+w)
        # Each marked pad is one solid column. The risers sit halfway
        # between marks, outside the accepted contact discs.
        marks = spec["site_x"]
        edges = [-l] + [(a+b)/2 for a, b in zip(marks, marks[1:])] + [l]
        for j, height in enumerate(spec["floor_z"][i]):
            bar(f"Floor{i}_{j}", edges[j], edges[j+1], y-w, y+w, height)
        # The opaque film is an optical model only. It yields without load.
        A.box(f"{base}/Couplant{i}", (0., y, spec["film_z"]-.0001),
              (2*l, 2*w, .0002), paste, 0.)
        for j, sx in enumerate(spec["site_x"]):
            A.box(f"{base}/Mark{i}_{j}", (sx, y*.51, h+.00004),
                  (.0018, .0036, .00008), ink, 0.)


def build_scene(A, spec, backdrop=True):
    from robodiy_sim import author as S

    pm = A.pmat("FixtureContact", .65, .50)
    dark = A.mat("Graphite", (.09, .135, .155), .53, .2)
    top = A.mat("Benchtop", (.29, .34, .355), .68, .25)
    blue = A.mat("NestBlue", (.045, .20, .36), .57, .32)
    green = A.mat("SeatGreen", (.037, .31, .23), .58, .27)
    pins = A.mat("DowelSteel", (.73, .74, .75), .22, .83)
    amber = A.mat("Amber", (.98, .56, .09), .55)
    _block(A, ROOT+"/Ground", (.3, 0, -.022), (5., 5., .044), top, pm)
    _block(A, ROOT+"/Bench/Top", (.54, 0, .68), (.80, 1.10, .04), top, pm)
    for i, (x, y) in enumerate([(.18, -.49), (.90, -.49), (.18, .49), (.90, .49)]):
        A.box(ROOT+f"/Bench/Leg{i}", (x, y, .33), (.055, .055, .66), dark)
    _block(A, ROOT+"/Pedestal", (0, 0, .38), (.28, .28, .76), amber, pm)
    if backdrop:
        wall = A.mat("Paint", (.68, .72, .72), .84)
        A.box(ROOT+"/Room/Wall", (-.85, 0, 1.4), (.12, 5., 2.8), wall)
        A.box(ROOT+"/Room/Trim", (-.785, 0, 1.), (.008, 5., .09), blue)
    S.add_station(A, spec, cabinet=True, base_color=(.18, .22, .23), stripe=(.9, .65, .09))
    x, y, z = spec["nest"]
    path = ROOT + "/Nest"
    _block(A, path+"/Support", (x, y, (.70+z)/2), (.12, .10, z-.70), blue, pm)
    for i, (ox, oy, dx, dy) in enumerate([(-.045, 0, .008, .068), (.045, 0, .008, .068),
                                         (0, -.030, .080, .008), (0, .030, .080, .008)]):
        _block(A, path+f"/Guide{i}", (x+ox, y+oy, z+.004), (dx, dy, .008), blue, pm)
    for index, pallet in enumerate(spec["pallets"]):
        path = ROOT + f"/Seat/Pallet{index}"
        x, y, z = pallet["seat"]
        _block(A, path+"/Support", (x, y, (.70+z)/2), (.112, .10, z-.70), green, pm)
        for i, (dx, dy) in enumerate(pallet["pin_xy"]):
            h = spec["pin_height"]
            prim = A.prism(path+f"/Pin{i}", (x+dx, y+dy, z+h/2), spec["pin_radius"], h, pins, 32)
            A.make_collider(prim, pm, .00025)
    _plate(A, spec)
    return {"couplant": "opaque optical surface, negligible resistance", "mechanisms": []}


def add_lights(A, spec):
    from robodiy_sim import author as S

    return S.add_rect_lights(A, [
        ("Key", (1., -1.2, 2.4), (1.4, 1.2), 2300, 5200),
        ("Fill", (-.3, .9, 2.), (1.2, 1.), 1500, 5800),
        ("Top", (.5, 0., 2.5), (1.2, .9), 1700, 5000),
    ], (.45, 0., .9))


def post_build(H, spec):
    from pxr import PhysxSchema, UsdPhysics

    for i in range(8):
        link = H["stage"].GetPrimAtPath("/World/Franka/panda_link" + str(i))
        if link.IsValid() and link.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(link).CreateThresholdAttr(0.)
    return {"arm_contact_reporting": True}


def name_of(path):
    for prefix, name in (("/Nest/", "nest"), ("/Seat/", "seat"), ("/Bench/", "bench"),
                         ("/Pedestal", "pedestal")):
        if prefix in path:
            return name
    return None


def privileged_observation(env):
    s = env.spec
    return {"objects": {"plate": {**env.part_state("plate"), **{k: s[k] for k in
            ("size", "bore_xy", "bore_radius", "row_y", "site_x", "width", "length", "film_z")}}},
            "fixtures": {"nest": s["nest"], "pallets": s["pallets"],
                         "pin_height": s["pin_height"], "pin_radius": s["pin_radius"],
                         "nest_size": [.120, .100, .140], "pallet_size": [.112, .100, .140],
                         "guide_height": .008,
                         "guide_opening": [.082, .052]}}


def on_contact_wants(a, b):
    return (a == "plate" and b.startswith("tool:")) or (b == "plate" and a.startswith("tool:"))


def on_contact(env, a, b, points):
    """Measure dwell once per physical tick and site, even across collider pairs."""
    if not on_contact_wants(a, b) or env.phase != "program":
        return
    spec = env.spec
    c = spec["inspection"]
    state = env.part_state("plate")
    ox, oy, oz = state["pos"]
    x0, y0, z0 = spec["nest"]
    if math.hypot(ox-x0, oy-y0) > c["nest_xy_m"] or abs(oz-z0) > c["nest_z_m"]:
        return
    if not hasattr(env, "_dwell"):
        env._dwell = [0]*12
        env._last_sample = [-1]*12
    tick = env.world.current_time_step_index
    w, x, y, z = state["quat_wxyz"]
    # Columns of the plate rotation. Project world coordinates into the plate.
    u = (1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y))
    v = (2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x))
    n = (2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y))
    for (px, py, pz), (ix, iy, iz) in points:
        normal = abs(n[0]*ix+n[1]*iy+n[2]*iz)
        if normal < c["normal_fraction"] * math.hypot(ix, iy, iz):
            continue
        if not c["min_N"] <= c["sample_hz"] * normal <= c["max_N"]:
            continue
        dx, dy, dz = px-ox, py-oy, pz-oz
        lx = u[0]*dx + u[1]*dy + u[2]*dz
        ly = v[0]*dx + v[1]*dy + v[2]*dz
        lz = n[0]*dx + n[1]*dy + n[2]*dz
        for i, sy in enumerate(spec["row_y"]):
            if abs(ly-sy) > spec["width"]/2:
                continue
            for j, sx in enumerate(spec["site_x"]):
                if abs(lz-spec["floor_z"][i][j]) > c["floor_tol_m"]:
                    continue
                k = 6*i + j
                if env._last_sample[k] != tick and math.hypot(lx-sx, ly-sy) <= c["radius_m"]:
                    env._dwell[k] += 1
                    env._last_sample[k] = tick


def extra_state(env):
    return {"site_ticks": list(getattr(env, "_dwell", [0]*12))}


def public_inventory(open_set=True):
    return [{"id": "T00", "name": "stock fingers", "kind": "parallel_jaw", "notes": "0-80 mm opening"},
            {"id": "printer", "name": "3D printer", "kind": "flange_tool or finger_pair"}]
