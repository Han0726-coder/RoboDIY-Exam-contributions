"""Runs made before platform 0.5.0: did a fault of the simulator touch them (docs/platform-0.5.0.md)? It needs only a run's record.

- PhysX made a piece of a printed tool that is thinner than 0.7 mm up to 0.7 mm thicker: a socket got too narrow, a blade too thick. (Compared with
  PhysX itself on 390 prints of 146 runs: `stood_out` finds 41 of the 44 runs with a tool that stood out by more than 0.3 mm, and 10 more.)
- The arm got its commands in steps, 30 a second, and trembled with them: a loose part crept on the tool that carried it.
- A narrow tool that pressed on a narrow or sprung part was thrown off its line sideways.
- A long finger pair kept its full grip force if it declared its working point far above its tip.

`robodiy report` names the runs with one of these. The rules do not look at the result of a run."""
import bisect
import json
import math
from pathlib import Path


def stood_out(usda):
    """How many pieces of the collision shape of a printed tool (tool.usda) stood out of the tool."""
    H, name = [[]], None                                            # one list of pieces for each finger of a pair, or one for a flange tool
    for l in open(usda):
        l = l.strip()
        if l.startswith("def "):
            name = l.split('"')[1] if 'Mesh "Hull' in l else None
        elif name and l.startswith("int[] faceVertexCounts"):
            N = [int(x) for x in l[l.index("[", 6) + 1:l.rindex("]")].split(",")]
        elif name and l.startswith("int[] faceVertexIndices"):
            I = [int(x) for x in l[l.index("[", 6) + 1:l.rindex("]")].split(",")]
        elif name and l.startswith("point3f[] points"):
            if name == "Hull00" and H[-1]:
                H.append([])
            H[-1].append(([tuple(map(float, q.split(","))) for q in l[l.index("(") + 1:l.rindex(")")].split("), (")], N, I))
    dot = lambda a, b: a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

    def faces(P, N, I):                                             # (outward normal, its height, the extent of the piece along it)
        i, out = 0, {}
        for n in N:
            a, b, c = (P[I[i + j]] for j in range(3)); i += n
            u, v = [b[j] - a[j] for j in range(3)], [c[j] - a[j] for j in range(3)]
            w = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]); l = math.sqrt(dot(w, w))
            if l < 1e-14:
                continue
            w = tuple(x / l for x in w); d = [dot(q, w) for q in P]; lo, hi = min(d), max(d)
            if hi - dot(w, a) > dot(w, a) - lo:
                w = tuple(-x for x in w); lo, hi = -hi, -lo
            out[tuple(round(x, 4) for x in w) + (round(hi, 6),)] = (w, hi, hi - lo)
        return list(out.values())
    n = 0
    for S in H:
        F = [faces(*h) for h in S]; box = [[(min(p[j] for p in P) - 1e-3, max(p[j] for p in P) + 1e-3) for j in range(3)] for P, _, _ in S]
        inside = lambda x, k: any(all(b[j][0] <= x[j] <= b[j][1] for j in range(3)) and all(dot(w, x) <= h + 5e-5 for w, h, _ in F[i]) for i, b in enumerate(box) if i != k)
        for k, (P, _, _) in enumerate(S):
            if not F[k]:
                continue
            w, hi, wide = min(F[k], key=lambda f: f[2])
            if wide >= 7e-4:
                continue
            c = [sum(p[j] for p in P) / len(P) for j in range(3)]; Q = [c] + [[c[j] + .6 * (p[j] - c[j]) for j in range(3)] for p in P[:24]]
            up = lambda q, sg: (hi - dot(q, w) if sg > 0 else dot(q, w) - hi + wide) + 4.5e-4                  # points 0.45 mm over either side
            n += max(sum(not inside([q[j] + sg * up(q, sg) * w[j] for j in range(3)], k) for q in Q) for sg in (1, -1)) >= len(Q) / 4
    return n


def crept(rows):
    """Parts that went along with the hand and slid on the tool meanwhile. Until 25 December (all of platform 0.4) the arm got its commands in steps,
    30 a second, and trembled with them: a loose part crept on the tool that carried it, a smooth one in the jaws. For each part: the longest
    way in one carry (mm; not along the way of the jaws, where the two fingers give). A run in which that is more than 1 mm is made again."""
    out = {}
    if len(rows) < 30:
        return out
    T = [r["t"] for r in rows]; H = [r["hand_pos"] for r in rows]; dt = [max(b - a, 1e-3) for a, b in zip(T, T[1:])]
    vh = [math.dist(a, b) / d for a, b, d in zip(H, H[1:], dt)]; M = []
    for r in rows:
        w, x, y, z = r["hand_quat"]
        M.append(((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)), (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)), (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y))))
    for part in {k for r in rows[::30] for k in r.get("parts", {})}:
        X = [r["parts"][part]["pos"] if part in r.get("parts", {}) else None for r in rows]
        L = [None if x is None else [sum(m[i][k] * (x[i] - h[i]) for i in range(3)) for k in range(3)] for x, h, m in zip(X, H, M)]      # in the hand's frame
        L = [x if x is None or r.get("jaw") is None else [x[0], 0.0, x[2]] for x, r in zip(L, rows)]                                  # the jaws close along y of the hand
        go = [v > 0.03 and L[i] is not None and L[i + 1] is not None and math.dist(X[i], X[i + 1]) / dt[i] > 0.03 and math.dist(L[i], L[i + 1]) / dt[i] < 0.35 * v for i, v in enumerate(vh)]
        i = 0
        while i < len(go):
            if not go[i]:
                i += 1; continue
            j = i
            while j < len(go) and go[j]:
                j += 1
            if T[j] - T[i] > 0.5 and j - 3 > i + 5:                 # one carry of at least half a second, without its start and end
                a, b = i + 5, j - 3; s = 1000 * math.dist(L[a], L[b])
                if s > 1.0 and s > out.get(part, {}).get("mm", 0):
                    out[part] = {"mm": round(s, 2), "from": round(T[a], 2), "to": round(T[b], 2), "way_mm": round(1000 * sum(v * d for v, d in zip(vh[a:b], dt[a:b])))}
            i = j + 1
    return out


def thrown(rows, calls):
    """A printed tool that pressed straight down, or waited, and jumped sideways by more than 1 mm within 1/30 s, away from the line it was sent along.
    Until 25 December the simulator often took the wrong side to push to when a narrow tool pressed on a narrow or sprung part, and threw the tool off.
    A run with such a jump is made again. (A jump back to the line is a tool that snaps into its place: that is as it should be.)"""
    ends = [c["t"] for c in calls]; last, at, start, line, out = None, -1, None, None, []
    for r in rows:
        k = bisect.bisect_left(ends, r["t"] - 1e-3); q = r["tcp"]
        if k != at:
            at, start = k, last["tcp"] if last else q
            if k < len(calls) and calls[k].get("call") == "move_hand":
                a = calls[k].get("args") or {}; line = (a.get("x"), a.get("y")) if a.get("x") is not None else line
        if last and r["t"] - last["t"] < 0.05 and k < len(calls) and calls[k].get("call") in ("move_hand", "wait"):
            a = calls[k].get("args") or {}; h = 1000 * math.dist(q[:2], last["tcp"][:2]); down = True
            if calls[k]["call"] == "move_hand":
                v = max(0.01, min(0.25, float(a.get("speed") or 0.1)))
                down = math.hypot(a["x"] - start[0], a["y"] - start[1]) <= 0.0012 and a["z"] - start[2] <= 0.0005 and h >= 100 * v
            F = {p: v.get("F", 0) for p, v in (r.get("contacts") or {}).items() if "D_" in p and "station" not in p}
            off = 1000 * (math.dist(q[:2], line) - math.dist(last["tcp"][:2], line)) if line else h
            if down and 1.0 < h < 50 and off > 0.3 and F and max(F.values()) > 8:
                out.append({"at": round(r["t"], 2), "pair": max(F, key=F.get), "sideways_mm": round(h, 1), "N": round(max(F.values()))})
        last = r
    return {"rows": len(out), "first": out[:5]}


def strong_long_fingers(rec):
    """Finger pairs that kept too much grip force: until 25 December the force fell with the declared working point alone, now with the finger's length."""
    out = {}
    for f in sorted((rec / "printed").glob("*/report.json")):
        r = json.loads(f.read_text()); p = r.get("properties") or {}; d = r.get("design") or {}
        if d.get("mount") == "finger_pair" and p.get("reach_below_carriage_mm") and p.get("grip_force_limit_N_per_jaw"):
            z = max((d.get("tcp_mm") or [0, 0, 0])[2], p["reach_below_carriage_mm"] - 20, 1); now = round(70 * min(1, 60 / z), 1)
            if now < p["grip_force_limit_N_per_jaw"] - 0.5:
                out[f.parent.name] = {"then_N": p["grip_force_limit_N_per_jaw"], "now_N": now}
    return out


def _lines(p):
    with open(p) as f:
        return [json.loads(l) for l in f if l.strip()]


def touched(trial):
    """What touched one trial, in words, a list; empty for a run on platform 0.5.0 or later, or without its record"""
    rec = Path(trial) / "artifacts/data/record"
    try:
        rows, calls = _lines(rec / "trace.jsonl"), _lines(rec / "api_calls.jsonl")
    except (OSError, ValueError):
        return []
    if any("N" in v for r in rows for v in (r.get("contacts") or {}).values()):      # since 0.5.0 a contact pair also has "N"
        return []
    out = []
    for u in sorted((rec / "printed").glob("*/tool.usda")):
        try:
            n = stood_out(u)
        except (OSError, ValueError, IndexError):
            continue
        if n:
            out.append(f"{u.parent.name} was thicker than drawn ({n} piece{'s' * (n > 1)})")
    out += [f"{k} crept {v['mm']} mm while it was carried (at {v['from']} s)" for k, v in crept(rows).items()]
    t = thrown(rows, calls)
    if t["rows"]:
        out.append(f"{t['first'][0]['pair']} was thrown {t['first'][0]['sideways_mm']} mm sideways (at {t['first'][0]['at']} s)")
    try:
        out += [f"{k} gripped with {v['then_N']} N, now {v['now_N']} N" for k, v in strong_long_fingers(rec).items()]
    except (OSError, ValueError):
        pass
    return out
