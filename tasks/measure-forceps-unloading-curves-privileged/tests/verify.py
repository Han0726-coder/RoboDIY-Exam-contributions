"""Score force against opening from the recorded load-cell and motion samples."""

import json
import sys
from pathlib import Path
import numpy as np


TOL = dict(
    hz=240,
    cycles=3,
    hold_s=0.8,
    free_s=0.12,
    still_s=1.0,
    notch_mm=2.5,
    notch_error_mm=0.4,
    tip_N=1.0,
    quiet_N=0.06,
    open_rack_mm=-6.1,
    open_gap_mm=2.1,
    band_samples=3,
    ripple=0.03,
    span_growth_mm=5.0,
    lever=0.95,
    fractions=[0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8],
    speed_m_s=0.005,
    spin_rad_s=0.1,
)
PARTS = {"jawA", "jawB", "armA", "armB"}
STAGES = ("third_notch", "first_curve", "second_curve", "third_curve", "done")


def measurements(trace):
    """Keep missing contact samples as explicit breaks, including between rows."""
    ticks = np.array([r["forceps_tick"] for r in trace])
    if (
        not len(ticks)
        or (np.diff(ticks) != 8).any()
        or any(len(row["forceps_samples"]) != 8 for row in trace)
    ):
        raise ValueError("Discontinuous trace")
    data = np.array(
        [
            s if s is not None else [np.nan] * 8
            for r in trace
            for s in r["forceps_samples"]
        ],
        float,
    )
    if data.shape != (len(trace) * 8, 8) or (data[:, 3:] < 0).any():
        raise ValueError("Invalid shape or impulse")
    return data


def pin_distance(trace, spec):
    """Horizontal distance from the hinge to the test pin, for every sample."""
    yaw = np.radians(spec["yaw_deg"])
    pin = np.array(spec["origin"][:2]) - 0.038 * np.array([np.cos(yaw), np.sin(yaw)])
    hinge = np.array([r["parts"]["jawA"]["pos"][:2] for r in trace])
    return np.repeat(np.linalg.norm(hinge - pin, axis=1), 8)


def bands_from(level, bands, start):
    """Six consecutive bands from the sample `start`, as their bounds. A band ends when
    the load falls below its lower edge: ripple back above that edge, up to
    TOL["ripple"], does not reopen the band before it."""
    bounds = [start]
    for now in range(6, 0, -1):
        i = bounds[-1]
        top = TOL["fractions"][now] + TOL["ripple"]
        while i < len(bands) and bands[i] >= now and level[i] <= top:
            i += 1
        if i - bounds[-1] < TOL["band_samples"]:
            return None
        if now > 1 and (i == len(bands) or bands[i] != now - 1):
            return None
        bounds.append(i)
    return bounds


def sweep(data, baseline, slid):
    level = data[:, 3:5].min(axis=1) / baseline
    bands = np.searchsorted(TOL["fractions"], level, side="right")
    free = (data[:, 5] < TOL["quiet_N"]) & (data[:, 7] < TOL["quiet_N"])
    bands[~free | slid | ~np.isfinite(data).all(axis=1)] = 0
    for start in np.flatnonzero((bands == 6) & (np.r_[0, bands[:-1]] != 6)):
        bounds = bands_from(level, bands, start)
        if bounds is None:
            continue
        spans = [float(np.median(data[i:j, 2])) for i, j in zip(bounds, bounds[1:])]
        if (
            np.all(np.diff(spans) > 0)
            and spans[-1] - spans[0] >= TOL["span_growth_mm"]
        ):
            return dict(
                baseline_N=float(baseline),
                span_mm=spans,
                counts=np.diff(bounds).tolist(),
            )
    return None


def analyze(data, distance):
    quiet = TOL["quiet_N"]
    valid = np.isfinite(data).all(axis=1)
    loaded = (
        valid
        & (abs(data[:, 0] - TOL["notch_mm"]) < TOL["notch_error_mm"])
        & (data[:, 3:5] > TOL["tip_N"]).all(axis=1)
        & (data[:, 5] >= quiet)
        & (data[:, 6:] < quiet).all(axis=1)
    )
    clear = (
        valid
        & (data[:, 0] < TOL["open_rack_mm"])
        & (data[:, 1] > TOL["open_gap_mm"])
        & (data[:, 3:] < quiet).all(axis=1)
    )
    need = round(TOL["hold_s"] * TOL["hz"])
    free = round(TOL["free_s"] * TOL["hz"])
    held = opened = 0
    first = start = None
    curves = []
    for i in range(len(data)):
        held = held + 1 if loaded[i] else 0
        opened = opened + 1 if clear[i] else 0
        if held == need:
            start = i + 1
            if first is None:
                first = i
        if start is not None and opened == free:
            baseline = np.median(data[start - need : start, 3:5].min(axis=1))
            hold = np.median(distance[start - need : start])
            slid = distance[start : i + 1] < TOL["lever"] * hold
            result = sweep(data[start : i + 1], baseline, slid)
            if result is not None:
                curves.append(dict(result, end_tick=i))
            start = None
    return first, curves, clear


def integrity(audit):
    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    return (
        audit.get("pose_writes_to_parts_after_reset") == 0
        and PARTS == set(parts)
        and all(
            p["rigid_body_enabled"] and not p["kinematic"] and not p["gravity_disabled"]
            for p in parts.values()
        )
        and all(j["declared"] for j in joints)
        and sum(j["kind"] == "task_mechanism" and j["enabled"] for j in joints) == 3
    )


def settled(trace, n):
    """Use successive recorded poses. Contact impulses make solver velocities noisy at rest."""
    count = n // 8 + 1
    if len(trace) < count:
        return False
    rows = trace[-count:]
    dt = 8 / TOL["hz"]
    for k in PARTS:
        positions = np.array([r["parts"][k]["pos"] for r in rows])
        q = np.array([r["parts"][k]["quat_wxyz"] for r in rows], float)
        norm = np.linalg.norm(q, axis=1)
        if not np.isfinite(norm).all() or (norm < 1e-8).any():
            return False
        q /= norm[:, None]
        dot = np.abs((q[1:] * q[:-1]).sum(axis=1))
        spin = 2 * np.arccos(np.clip(dot, 0, 1)) / dt
        speed = np.linalg.norm(np.diff(positions, axis=0), axis=1) / dt
        if not ((speed < TOL["speed_m_s"]) & (spin < TOL["spin_rad_s"])).all():
            return False
    return True


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [
        json.loads(line)
        for line in (ep / "trace.jsonl").read_text().splitlines()
        if line.strip()
    ]
    audit = json.loads((ep / "audit.json").read_text())
    data = measurements(trace)
    spec = json.loads((ep / "scene_spec.json").read_text())
    first, curves, clear = analyze(data, pin_distance(trace, spec))
    n = round(TOL["still_s"] * TOL["hz"])
    still = clear[-n:].all() and settled(trace, n)
    preds = dict(
        physics_integrity=dict(ok=bool(integrity(audit))),
        third_notch=dict(ok=first is not None),
        unloading=dict(ok=len(curves) >= TOL["cycles"], curves=curves),
        released_and_still=dict(ok=bool(still)),
    )
    success = all(p["ok"] for p in preds.values())
    ends = [c["end_tick"] for c in curves[:3]]
    indices = (
        [first] + ends + [None] * (3 - len(ends)) + [len(data) - 1 if success else None]
    )

    def timestamp(i):
        return round(trace[i // 8]["t"] - (7 - i % 8) / TOL["hz"], 5)

    stages = [
        dict(name=name, ok=i is not None, t=timestamp(i) if i is not None else None)
        for name, i in zip(STAGES, indices)
    ]
    return dict(success=success, predicates=preds, stages=stages, tolerances=TOL)


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
