"""Measure the unlock, one-hole extension, and sustained lock after hand withdrawal."""

import json
import math
from pathlib import Path
import sys

TOL = dict(
    press_mm=4.0,
    unlock_travel_mm=2.0,
    extension_mm=[23.6, 26.4],
    button_mm=0.45,
    follower_mm=0.45,
    hold_s=1.0,
    speed_mps=0.01,
    spin_rps=0.1,
    contact_N=0.05,  # the weight of one 5 g button
)
STAGES = ["both buttons depressed", "shaft extended", "both buttons engaged", "done"]
BODIES = {"shaft", "plate", "buttonA", "buttonB", "pinA", "pinB"}


def extended(r):
    lo, hi = TOL["extension_mm"]
    return lo <= r["extension_mm"] <= hi


def engaged(r):
    return (
        extended(r)
        and all(abs(r[f"button{k}_mm"]) <= TOL["button_mm"] for k in "AB")
        and abs(r["plate_mm"] - r["extension_mm"]) <= TOL["follower_mm"]
    )


def clear(r):
    return not r.get("attached") and not any(
        ("tool:" in pair or "robot:" in pair)
        and BODIES.intersection(pair.split("|"))
        and data["F"] > TOL["contact_N"]
        for pair, data in r["contacts"].items()
    )


def still(r):
    return all(
        math.hypot(*r["parts"][k]["linvel"]) < TOL["speed_mps"]
        and math.hypot(*r["parts"][k]["angvel"]) < TOL["spin_rps"]
        for k in BODIES
    )


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [
        json.loads(line)
        for line in (ep / "trace.jsonl").read_text().splitlines()
        if line.strip()
    ]
    audit = (
        json.loads((ep / "audit.json").read_text())
        if (ep / "audit.json").exists()
        else {}
    )
    bodies = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    integrity = (
        BODIES == set(bodies)
        and all(
            not p["kinematic"] and not p["gravity_disabled"] and p["rigid_body_enabled"]
            for p in bodies.values()
        )
        and all(
            j["declared"] and (j["kind"] != "suction" or not j["enabled"])
            for j in joints
        )
        and sum(j["kind"] == "task_mechanism" and j["enabled"] for j in joints) == 6
        and audit.get("pose_writes_to_parts_after_reset") == 0
    )

    def unlocked(r):
        return abs(r["extension_mm"]) <= TOL["unlock_travel_mm"] and all(
            r[f"button{k}_mm"] >= TOL["press_mm"] for k in "AB"
        )

    stages = []
    it = iter(trace)
    for name, test in zip(STAGES, (unlocked, extended, engaged)):
        t = next((r["t"] for r in it if test(r)), None)
        stages.append({"name": name, "ok": t is not None, "t": t})
    end = trace[-1]["t"] if trace else 0.0
    window = [r for r in trace if end - r["t"] <= TOL["hold_s"] + 0.0001]
    span = end - window[0]["t"] if window else 0.0
    final = trace[-1] if trace else {}
    predicates = {
        "physics_integrity": {"ok": bool(integrity)},
        "sequence": {
            "ok": all(s["ok"] for s in stages),
            "peak_mm": max((r["extension_mm"] for r in trace), default=None),
        },
        "under_load": {
            "ok": bool(window) and all(map(engaged, window)),
            "extension_mm": final.get("extension_mm"),
            "buttons_mm": [final.get(f"button{k}_mm") for k in "AB"],
        },
        "released": {"ok": bool(window) and all(map(clear, window))},
        "still": {
            "ok": span >= TOL["hold_s"] - 0.0001 and all(map(still, window)),
            "span_s": span,
        },
    }
    success = all(p["ok"] for p in predicates.values())
    stages.append({"name": "done", "ok": success, "t": end if success else None})
    return dict(success=success, stages=stages, predicates=predicates, tolerances=TOL)


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
