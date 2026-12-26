#!/usr/bin/env python3
"""Verifier of an interactive task: judges the live episode the `sim` sidecar recorded (collected by Harbor from the
sidecar, never from the agent's container) with the task's tests/verify.py, and writes /logs/verifier/reward.json.

  grade_live.py --tests /tests --logs /logs/verifier [--record DIR]

reward = 1 if verify.py says success, else 0. The record must be of this task's scene (the seed in tests/episode.json);
a missing or foreign record is an infrastructure error, not the agent's 0.
"""
import argparse, importlib.util, json, shutil, sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--tests", default="/tests")
ap.add_argument("--logs", default="/logs/verifier")
ap.add_argument("--record", default=None)
a = ap.parse_args()
TESTS, L = Path(a.tests), Path(a.logs); L.mkdir(parents=True, exist_ok=True)
CANDIDATES = [Path(a.record)] if a.record else [Path("/data/record"), Path("/logs/artifacts/data/record"), Path("/app/artifacts/data/record")]


def write(reward, info=None, **kw):
    """reward.json holds numbers only (Harbor averages them over trials); the words go to episode.json."""
    out = {"reward": float(reward), **{k: v for k, v in kw.items() if isinstance(v, (int, float)) and not isinstance(v, bool)}}
    (L / "reward.json").write_text(json.dumps(out, indent=1))
    (L / "reward.txt").write_text(f"{float(reward)}\n")
    (L / "episode.json").write_text(json.dumps({**out, **(info or {})}, indent=1))
    print("reward:", json.dumps({**out, **(info or {})}))


rec = next((p for p in CANDIDATES if (p / "final.json").is_file()), None)
if rec is None:
    write(0, {"reason": "no episode record from the sim service", "looked_in": [str(p) for p in CANDIDATES]}, infra_error=1)
    sys.exit(0)
final = json.loads((rec / "final.json").read_text())
if final.get("infra_error"):
    write(0, {"reason": final.get("infra_reason") or final.get("ended_by")}, infra_error=1)
    sys.exit(0)
if (TESTS / "episode.json").is_file():
    want = str(json.loads((TESTS / "episode.json").read_text())["seed"])
else:                                                  # a task folder from before tests/episode.json
    want = next(iter(json.loads((TESTS / "seeds.json").read_text())["seeds"]))
seed = str(final.get("seed"))
spec_seed = json.loads((rec / "scene_spec.json").read_text()).get("seed")
if seed != want or (spec_seed is not None and int(spec_seed) != int(want)):
    write(0, {"reason": "the episode is not of this task's scene (tests/episode.json)"}, infra_error=1)
    sys.exit(0)
spec = importlib.util.spec_from_file_location("verify", TESTS / "verify.py")
V = importlib.util.module_from_spec(spec); spec.loader.exec_module(V)
res = V.verify(str(rec))
(L / "result.json").write_text(json.dumps(res, indent=1, default=str))
stages = res.get("stages") or []
ok = bool(res.get("success"))
for f in ("replay.mp4", "video.json", "api_calls.jsonl", "events.json", "designs_printed.json"):
    if (rec / f).is_file():
        shutil.copy(rec / f, L / f)
(L / "final.json").write_text(json.dumps({k: v for k, v in final.items() if k != "seed"}, indent=1, default=str))   # never the seed
public = seed == str(json.loads((TESTS / "robodiy.json").read_text()).get("public_seed"))
write(1 if ok else 0,
      {"stages_ok": [s["name"] for s in stages if s.get("ok")], "mode": final.get("mode"), "seed": "public" if public else "other",
       "ended_by": final.get("ended_by")},
      success=int(ok), stage_progress=round(sum(1 for s in stages if s.get("ok")) / max(len(stages), 1), 3),
      privileged=int(final.get("mode") == "privileged"), public_seed=int(public), ended_by_agent=int(final.get("ended_by") == "agent"),
      sim_time_s=final.get("clock_s"), n_actions=final.get("n_actions"), n_looks=final.get("n_looks"),
      prints=final.get("prints"), tool_swaps=final.get("tool_swaps"), wall_s=final.get("wall_s"))
