"""Grade the ordered heated-stir setup from the simulator record."""
import json
import math
import sys
from pathlib import Path

STAGES = ["cover off", "stir bar in the beaker", "beaker in the ring", "lid on", "probe in", "heat set"]
PARTS = {"cover", "bar", "beaker", "lid", "probe", "knob"}
TOL = {"release_s": 1.0, "still_mm": 1.0, "touch_N": 0.5, "spill_deg": 10,
       "plate_r_mm": 1.5, "plate_z_mm": 2, "plate_tilt_deg": 3, "notch_deg": 6,
       "tongue_deg": 3, "mark_deg": 6, "lid_N": 15, "probe_lateral_N": 6,
       "probe_axial_N": 12, "selector_N": 35, "extra_ceramic_N": 30}


def verify(record_dir):
    ep = Path(record_dir)
    with (ep / "trace.jsonl").open() as f:
        rows = [json.loads(line) for line in f if line.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    spec = json.loads((ep / "scene_spec.json").read_text())
    last = rows[-1] if rows else {}
    tf = last.get("t", 0.)
    predicates = {}
    stages = []
    for j, name in enumerate(STAGES):
        t = next((r["t"] for r in rows if r.get("stage_count", 0) > j), None)
        stages.append({"name": name, "ok": t is not None, "t": t})
        state = last.get("setup", [False] * 6)
        predicates[name] = {"ok": t is not None and state[j]}
    predicates["never_spilled"] = {"ok": last.get("bk_tilt_max_deg", 180) <= 10,
                                   "max_deg": last.get("bk_tilt_max_deg")}
    peaks = last.get("max_median_N", {})
    for key, limit in {"ceramic": 9.81 * spec["beaker"]["mass_kg"] + 30, "lid": 15.,
                       "probe_side": 6., "probe_down": 12., "knob": 35.}.items():
        predicates[key + "_intact"] = {"ok": key in peaks and peaks[key] <= limit and key not in last.get("damage", []),
                                      "max_median_N": peaks.get(key), "limit_N": limit}

    window = [r for r in rows if r["t"] >= tf - 1.00001]
    # Include the sample bracketing the beginning of the full one-second interval.
    if window and window[0]["t"] > tf - 1. + .00001 and len(rows) > len(window):
        window.insert(0, rows[len(rows)-len(window)-1])
    still = bool(window and tf - window[0]["t"] >= .99998)
    moved = 0.
    for row in window:
        if row.get("attached") or not all(row.get("setup", [False])):
            still = False
        if any(v >= .5 for v in row.get("robot_touch_N", {}).values()):
            still = False
        for k, pair in row["contacts"].items():
            names = k.split("|")
            if PARTS.intersection(names) and any(n.startswith(("tool:", "robot:")) for n in names) and pair["N"] >= .5:
                still = False
        for name in PARTS:
            moved = max(moved, 1000 * math.dist(window[0]["parts"][name]["pos"], row["parts"][name]["pos"]))
    predicates["released_and_still_1s"] = {"ok": still and moved <= 1., "moved_mm": round(moved, 4)}
    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    integrity = (set(parts) == PARTS and all(not p["kinematic"] and not p["gravity_disabled"]
                 and p.get("rigid_body_enabled", True) for p in parts.values())
                 and audit.get("pose_writes_to_parts_after_reset") == 0
                 and all(j["declared"] and (j["kind"] != "suction" or not j["enabled"]) for j in joints))
    predicates["physics_integrity"] = {"ok": integrity}
    success = all(v["ok"] for v in predicates.values())
    stages.append({"name": "done", "ok": success, "t": tf if success else None})
    return {"success": success, "predicates": predicates, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
