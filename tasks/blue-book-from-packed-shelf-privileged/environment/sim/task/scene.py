"""Scene module of the RoboDIY Exam task blue-book-from-packed-shelf (OmniGibson: a BEHAVIOR-1K house): take the blue
book from the middle of a tightly packed desktop shelf and put it on the desk, lying flat.

Coordinates: metres, Z up, the house's frame (house_double_floor_upper; only its attic study bedroom_2 is loaded, without
its swivel chair). The arm stands on a pedestal east of the study desk (top z 0.717), facing west (-x). On the desk: a
small bookcase (BEHAVIOR-1K bookcase parts: bottom board, top board, two sides, back panel) holding a row of twelve
hardcover books packed side by side with almost no play (0.4 mm in all), spines facing the robot; the blue book is the
tallest of the row, at the 5th-8th place. Hidden: the headroom between the blue book's top and the shelf's top board
(15-21 mm). Dynamic parts: the twelve books. No declared mechanism.
"""
import math

import numpy as np

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials

TASK_ID = "blue-book-from-packed-shelf"
TITLE = "Blue book from the packed shelf"
GOAL = "Take the blue book from the middle of the tightly packed shelf and put it on the desk, lying flat."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K study (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · headroom hidden"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The headroom above the books is not reported."
DESK_Z = 0.717                                # the study desk's top (desk_uqcmzf_0: x 2.472..3.272, y -4.698..-3.098)
BOARD_T, TOP_T, SIDE_T, BACK_T = 0.023, 0.040, 0.030, 0.020    # BEHAVIOR-1K bookcase_shelf / _top / _side / _back
BASE = [3.54, -3.60, 0.86]                    # the arm's base, on its pedestal
N_BOOKS = 12
COLORS = [(0.55, 0.08, 0.08), (0.10, 0.35, 0.18), (0.45, 0.30, 0.15), (0.20, 0.20, 0.22), (0.62, 0.48, 0.12), (0.40, 0.10, 0.25),
          (0.75, 0.70, 0.60), (0.12, 0.40, 0.40), (0.60, 0.25, 0.10), (0.30, 0.32, 0.12), (0.85, 0.82, 0.75), (0.35, 0.18, 0.12)]
BLUE = (0.05, 0.22, 0.78)
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((3.95, -3.05, 1.55), (2.95, -3.90, 0.95), 24.0)
PIP_OFF = (0.20, 0.20, 0.12)
PIP_FOCAL = 34.0
BOOK_ROOT = ROOT + "/Books"
PARTS = {"blue_book": BOOK_ROOT + "/Blue", **{f"book_{i:02d}": BOOK_ROOT + f"/B{i:02d}" for i in range(N_BOOKS - 1)}}   # the other books, in row order
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = []
IK_SMOOTH = True


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: which book of the row is the blue one (5th-8th), every book's thickness, height,
    depth and density (the blue one is the tallest), the gap behind the row, where the shelf stands on the desk; hidden:
    the headroom between the blue book and the top board (15-21 mm)."""
    rng = np.random.default_rng(9100 + int(seed))
    target = int(rng.choice([4, 5, 6, 7]))
    books = []
    for i in range(N_BOOKS):
        if i == target:
            T, H = float(rng.uniform(0.028, 0.040)), float(rng.uniform(0.232, 0.240))
        else:
            T, H = float(rng.uniform(0.020, 0.040)), float(rng.uniform(0.212, 0.230))
        D = float(rng.uniform(0.160, 0.180)); dens = float(rng.uniform(550.0, 750.0))
        books.append({"i": i, "name": "blue_book" if i == target else f"book_{i - (i > target):02d}", "T": round(T, 4), "H": round(H, 4),
                      "D": round(D, 4), "mass": round(dens * T * H * D, 3), "color": list(BLUE if i == target else COLORS[i])})
    clear = float(rng.uniform(0.015, 0.021))
    gap_back = float(rng.uniform(0.025, 0.040)); slack = 0.0004
    inner_w = sum(b["T"] for b in books) + slack
    inner_d = max(b["D"] for b in books) + gap_back
    inner_h = max(b["H"] for b in books) + clear
    x_front = float(rng.uniform(3.03, 3.06)); y_c = float(rng.uniform(-3.99, -3.93))
    gap = slack / (N_BOOKS + 1); y = y_c - inner_w / 2 + gap; z_in = DESK_Z + BOARD_T
    for b in books:
        b["pos"] = [x_front - b["D"] / 2, y + b["T"] / 2, z_in + b["H"] / 2 + 0.0004]
        y += b["T"] + gap
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": DESK_Z,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [0.0, 0.0, 0.0, 1.0],          # facing -x (west)
        "books": books, "target": target,
        "shelf": {"x_front": x_front, "y_c": y_c, "inner_w": inner_w, "inner_d": inner_d, "inner_h": inner_h, "clear": clear,
                  "floor_z": z_in, "top_underside_z": z_in + inner_h},
        "desk_free_area": {"x": [2.50, 3.25], "y": [-4.65, -3.12]},
        "station": {"center_xy": [3.60, -2.98], "top_z": BASE[2] + 0.22, "opening": [0.50, 0.50], "depth": 0.34},   # the hook is 230 mm long
        "clear_top_z": z_in + inner_h + TOP_T + 0.02,
        "hidden": ["shelf.clear", "shelf.inner_h", "shelf.top_underside_z"],
    }
    return spec


def workspace(spec):
    return {"x": [2.60, 3.95], "y": [-4.40, -2.70], "z": [0.73, 1.50]}


# ------------------------------------------------------------------------------------------------ OmniGibson
def OG_SCENE(spec):
    return {"scene_model": "house_double_floor_upper", "load_room_instances": ["bedroom_2"], "remove_objects": ["swivel_chair_iiihwn_0"]}


def _q(rz=0.0, rx=0.0):
    """x, y, z, w of a turn rz about z after a turn rx about x (as scipy's from_euler('z') * from_euler('x'))."""
    cz, sz, cx, sx = math.cos(rz / 2), math.sin(rz / 2), math.cos(rx / 2), math.sin(rx / 2)
    w = cz * cx; x = cz * sx; y = sz * sx; z = sz * cx
    return [x, y, z, w]


def OG_OBJECTS(spec):
    sh = spec["shelf"]; xf, yc, W, Dp, Hin = sh["x_front"], sh["y_c"], sh["inner_w"], sh["inner_d"], sh["inner_h"]
    xm = xf - Dp / 2; z_in = sh["floor_z"]; Htot = BOARD_T + Hin + TOP_T
    f = {"fixed_base": True, "part": False}
    return [
        {"name": "shelf_bottom", "category": "bookcase_shelf", "model": "ymtnqa", "scale": [Dp / 0.26, W / 0.74, 1.0],
         "position": [xm, yc, DESK_Z + BOARD_T / 2], **f},
        {"name": "shelf_top", "category": "bookcase_top", "model": "pfiole", "scale": [Dp / 0.26, W / 0.74, 1.0],
         "position": [xm, yc, z_in + Hin + TOP_T / 2], **f},
        {"name": "shelf_side_a", "category": "bookcase_side", "model": "bxfkjj", "scale": [Dp / 0.26, Htot / 2.02, 1.0],
         "position": [xm, yc - W / 2 - SIDE_T / 2, DESK_Z + Htot / 2], "orientation": _q(rx=math.pi / 2), **f},
        {"name": "shelf_side_b", "category": "bookcase_side", "model": "bxfkjj", "scale": [Dp / 0.26, Htot / 2.02, 1.0],
         "position": [xm, yc + W / 2 + SIDE_T / 2, DESK_Z + Htot / 2], "orientation": _q(rx=math.pi / 2), **f},
        {"name": "shelf_back", "category": "bookcase_back", "model": "gjsnrt", "scale": [(W + 2 * SIDE_T) / 0.8, Htot / 2.02, 1.0],
         "position": [xf - Dp - BACK_T / 2, yc, DESK_Z + Htot / 2], "orientation": _q(rz=math.pi / 2, rx=math.pi / 2), **f},
    ]


# ------------------------------------------------------------------------------------------------ build
def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    ped = A.mat("PedestalGrey", (.40, .42, .44), .45, .4)
    A.box(ROOT + "/Pedestal/Body", (bx, by, bz / 2), (0.40, 0.40, bz), ped, .004)
    A.collider_box(ROOT + "/Pedestal/Col", (bx, by, bz / 2), (0.40, 0.40, bz), A.pmat("pedestal", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    info["books"] = add_books(A, spec)
    return info


def add_books(A, spec):
    cream = A.mat("Pages", (.93, .90, .80), .85); gold = A.mat("Band", (.85, .70, .30), .35, .6)
    pm = A.pmat("book", 0.5, 0.5)
    for b in spec["books"]:
        P = PARTS[b["name"]]; D, T, H = b["D"], b["T"], b["H"]
        S.rigid(A, P, tuple(b["pos"]), 0.0, b["mass"])
        A.collider_box(P + "/Col", (0, 0, 0), (D, T, H), pm, .0005)
        cov = A.mat(f"Cover{b['i']:02d}", tuple(b["color"]), .55)
        c = 0.0018
        A.box(P + "/CoverA", (0, -T / 2 + c / 2, 0), (D, c, H), cov, .0003)
        A.box(P + "/CoverB", (0, T / 2 - c / 2, 0), (D, c, H), cov, .0003)
        A.box(P + "/Spine", (D / 2 - 0.0015, 0, 0), (0.003, T, H), cov, .0003)
        A.box(P + "/Pages", (-0.0013, 0, 0), (D - 0.0035, T - 2 * c, H - 0.006), cream, .0003)
        for z0 in (H / 2 - 0.041, -H / 2 + 0.034):
            A.box(P + f"/Band{int(z0 * 1000)}", (D / 2 + 0.0001, 0, z0), (0.0006, T - 0.006, 0.008), gold, .0001)
    return {"books": len(spec["books"])}


def add_lights(A, spec):
    return None                                       # the house is lit


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/World/scene_" in p:                          # the house and its BEHAVIOR shelf parts: "shelf_top", "house:desk_..."
        parts = p.split("/")
        n = parts[3] if len(parts) > 3 else "?"
        return n if n.startswith("shelf_") else "house:" + n
    return None


def extra_state(env):
    return {}


def _quat_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def book_aabb(pos, quat, b):
    R = _quat_mat(quat); h = np.abs(R) @ (np.array([b["D"], b["T"], b["H"]]) / 2)
    p = np.asarray(pos, float)
    return [np.round(p - h, 4).tolist(), np.round(p + h, 4).tolist()]


def privileged_observation(env):
    sp = env.spec; sh = sp["shelf"]; objs = {}
    for b in sp["books"]:
        st = env.part_state(b["name"])
        objs[b["name"]] = {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                           "aabb": book_aabb(st["pos"], st["quat_wxyz"], b), "size_m": {"depth": b["D"], "thickness": b["T"], "height": b["H"]},
                           "note": "box: local x = depth (spine at +x), y = thickness, z = height"}
    return {"objects": objs,
            "fixtures": {"desk_top_z": DESK_Z, "desk_free_area": {**sp["desk_free_area"], "note": "the desk's top; the shelf stands on it"},
                         "shelf": {"front_x": round(sh["x_front"], 4), "centre_y": round(sh["y_c"], 4), "inner_width_m": round(sh["inner_w"], 4),
                                   "inner_depth_m": round(sh["inner_d"], 4), "floor_z": round(sh["floor_z"], 4),
                                   "back_panel_front_x": round(sh["x_front"] - sh["inner_d"], 4),
                                   "top_board": "not reported: the gap between the tallest book (the blue one) and the top board is narrow and differs between scenes"},
                         "books_in_row_from_minus_y": [b["name"] for b in sp["books"]],
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "-x (west)",
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The study's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "shelf": ((3.55, -3.95, 1.05), (2.95, -3.95, 0.86), 30.0),
        "desk": ((3.75, -3.30, 1.45), (2.90, -3.70, 0.72), 28.0),
    }
