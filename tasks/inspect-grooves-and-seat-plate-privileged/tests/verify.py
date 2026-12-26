"""Judge load-qualified inspection, lift and seating from the robot service record."""
import json
import math
import sys
from pathlib import Path


TOL = {
    "radius_m": .0045, "floor_tol_m": .001, "normal_fraction": .90, "min_N": .25, "max_N": 12.,
    "sample_hz": 240, "nest_xy_m": .003, "nest_z_m": .0015, "dwell_s": .12,
    "min_sites": 12, "min_row": 6, "lift_m": .025, "pin_m": .0014, "height_m": .003,
    "tilt_deg": 3., "sustained_N": 60., "window_samples": 3, "touch_N": .5,
    "still_s": 1., "linear_m_s": .01, "angular_rad_s": .1,
}
STAGES = ["one groove inspected", "both grooves inspected", "plate lifted", "correct pallet seated", "done"]


def _destination(spec):
    floors = spec["floor_z"]
    i, j = min(((r, c) for r in range(2) for c in range(6)), key=lambda rc: floors[rc[0]][rc[1]])
    return 3*i + j//2


def _fit(p, spec):
    index = _destination(spec)
    pallet = spec["pallets"][index]
    w, x, y, z = p["quat_wxyz"]
    dx, dy, dz = (a-b for a, b in zip(p["pos"], pallet["seat"]))
    errors = []
    for (ax, ay), (px, py) in zip(spec["bore_xy"], pallet["pin_xy"], strict=True):
        ex = dx + ax - px - 2*(y*y+z*z)*ax + 2*(x*y-w*z)*ay
        ey = dy + ay - py + 2*(x*y+w*z)*ax - 2*(x*x+z*z)*ay
        errors.append(math.hypot(ex, ey))
    tilt = math.degrees(math.acos(max(-1., min(1., 1-2*(x*x+y*y)))))
    ok = max(errors) <= TOL["pin_m"] and abs(dz) <= TOL["height_m"] and tilt <= TOL["tilt_deg"]
    return {"ok": ok, "required_pallet": index, "pin_errors_m": errors, "height_error_m": abs(dz), "tilt_deg": tilt}


def _load(row):
    """Push on the plate, nest and fixtures (N). Two jaws cancel in N, so with a jaw tool the plate's share is F."""
    force, touching = 0., False
    jaws = row["jaw"] is not None
    for pair, info in row["contacts"].items():
        names = set(pair.split("|"))
        if not any(k.startswith(("tool:", "robot:")) for k in names):
            continue
        if "plate" in names and info["F"] >= TOL["touch_N"]:
            touching = True
        if {"plate", "seat", "nest"} & names:
            force += float(info["F"] if jaws and "plate" in names else info["N"])
    return force, touching


def _physics(audit):
    p = audit.get("parts", {})
    j = audit.get("joints_referencing_parts")
    return (set(p) == {"plate"} and p["plate"].get("rigid_body_enabled") is True
            and p["plate"].get("kinematic") is False and p["plate"].get("gravity_disabled") is False
            and audit.get("pose_writes_to_parts_after_reset") == 0 and isinstance(j, list)
            and all(item.get("declared") and item.get("kind") == "suction" for item in j))


def verify(record_dir):
    d = Path(record_dir)
    spec = json.loads((d / "scene_spec.json").read_text())
    audit = json.loads((d / "audit.json").read_text())
    rows = [json.loads(line) for line in (d / "trace.jsonl").read_text().splitlines() if line.strip()]
    preds = {"physics_integrity": {"ok": _physics(audit)}}
    when = [None] * len(STAGES)
    n = TOL["window_samples"]
    forces, rest_start, peak, previous_t = [], None, 0., None
    required = math.ceil(TOL["dwell_s"] * TOL["sample_hz"])
    prev = [0]*12
    valid = bool(rows) and all(spec.get("inspection", {}).get(k) == TOL[k] for k in
                               ("sample_hz", "min_N", "max_N", "radius_m", "floor_tol_m",
                                "normal_fraction", "nest_xy_m", "nest_z_m"))
    counts = [0, 0]
    fit = {"ok": False}
    first_lift = None
    for row in rows:
        t = row["t"]
        part = row["parts"]["plate"]
        ticks = row["site_ticks"]
        # One trace frame covers eight physics ticks. At most one hit per site per tick.
        if (len(ticks) != 12 or any(type(a) is not int or not 0 <= a-b <= 8 for a, b in zip(ticks, prev))
                or (previous_t is not None and abs(t-previous_t-1/30) > .0001)):
            valid = False
        prev, previous_t = ticks, t
        counts = [sum(x >= required for x in ticks[i:i+6]) for i in (0, 6)]
        force, touching = _load(row)
        forces.append(force)
        if len(forces) >= n:
            peak = max(peak, sorted(forces[-n:])[1])
        if when[0] is None and max(counts) >= TOL["min_row"]:
            when[0] = t
        if when[1] is None and min(counts) >= TOL["min_row"] and sum(counts) >= TOL["min_sites"]:
            when[1] = t
        if first_lift is None and part["pos"][2] - spec["nest"][2] >= TOL["lift_m"]:
            first_lift = t
            if when[1] is not None and when[1] < t:
                when[2] = t
        fit = _fit(part, spec)
        if when[2] is not None and when[3] is None and fit["ok"]:
            when[3] = t
        resting = (fit["ok"] and not touching and row["attached"] is None
                   and math.hypot(*part["linvel"]) < TOL["linear_m_s"]
                   and math.hypot(*part["angvel"]) < TOL["angular_rad_s"])
        if not resting:
            rest_start = None
        elif rest_start is None:
            rest_start = t

    rest = previous_t - rest_start if rest_start is not None else 0.
    preds["record"] = {"ok": valid and len(rows) >= 31 and rows[-1]["phase"] == "post_finish_hold"}
    preds["inspection"] = {"ok": when[1] is not None, "sites_per_row": counts, "ticks_required": required}
    preds["lift_after_inspection"] = {"ok": when[2] is not None, "first_lift_s": first_lift}
    preds["protected"] = {"ok": peak <= TOL["sustained_N"], "peak_median_N": peak}
    preds["registered"] = fit
    preds["released_and_still"] = {"ok": rest + 1e-5 >= TOL["still_s"], "duration_s": round(rest, 5)}
    success = all(p["ok"] for p in preds.values())
    if success:
        when[-1] = previous_t
    return {"success": success, "predicates": preds, "tolerances": TOL,
            "stages": [{"name": name, "ok": t is not None, "t": t} for name, t in zip(STAGES, when)]}


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
