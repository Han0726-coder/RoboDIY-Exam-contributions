#!/usr/bin/env python3
"""Collect hook of the `sim` sidecar (interactive mode), run by Harbor after the agent's processes were stopped:
ends the live episode if the agent did not (the robot then holds still for 2 s), so the record is final, and renders
the episode's video by replaying its API calls (unless ROBODIY_VIDEO=0).

  finalize.py [--data /data] [--port 8765]

The verdict never depends on the video: tests/verify.py judges the live record. The replay is labelled as such, with
whether it ended in the same state as the live episode.
"""
import argparse, json, os, shutil, subprocess, sys, time, urllib.request
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--data", default="/data")
ap.add_argument("--port", type=int, default=int(os.environ.get("ROBODIY_PORT", "8765")))
ap.add_argument("--video", default=os.environ.get("ROBODIY_VIDEO", "1"))
a = ap.parse_args()
DATA = Path(a.data); REC = DATA / "record"
RUN = "/opt/robodiy/runtime/run_isaac.sh"


def post(path, timeout=1700):                                   # a print may take 1500 s, and the service does one thing at a time
    req = urllib.request.Request(f"http://127.0.0.1:{a.port}{path}", data=b"{}", method="POST", headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read() or b"{}")


# 1. the record (the service may still be starting if the agent never used it: wait for it)
t0 = time.time(); fin = None
while time.time() - t0 < 1700:
    try:
        fin = post("/finalize"); break
    except Exception as e:
        st = json.loads((DATA / "status.json").read_text()) if (DATA / "status.json").exists() else {}
        if st.get("state") == "finished":
            break
        time.sleep(5)
waited = time.time() - t0
print("FINALIZE", json.dumps(fin), flush=True)
if not (REC / "final.json").exists():
    (REC / "final.json").write_text(json.dumps({"ended_by": "service_never_ready", "infra_error": 1}))
    sys.exit(0)

# 2. the video: replay the API calls with the renderer on
if a.video in ("0", "", "false"):
    sys.exit(0)
calls = [json.loads(l) for l in (REC / "api_calls.jsonl").read_text().splitlines() if l.strip()]
acts = [c for c in calls if c["call"] in ("move_hand", "move_joints", "set_jaws", "set_vacuum", "wait", "request_tool", "caption", "use_arm")
        and "failed the printer checks" not in str((c.get("result") or {}).get("reason", ""))]    # refused, nothing moved; the design may have been corrected since
prog = DATA / "replay_program.py"
prog.write_text("import json\n\nCALLS = json.loads(" + repr(json.dumps([{"call": c["call"], "args": c["args"]} for c in acts])) + ")\n\n"
                "def run(api):\n    for c in CALLS:\n        getattr(api, c['call'])(**c['args'])\n    api.finish()\n")
final = json.loads((REC / "final.json").read_text())
meta = json.loads((REC / "task_meta.json").read_text())
ep = DATA / "replay"; shutil.rmtree(ep, ignore_errors=True)
(DATA / "replay_seed.txt").write_text(str(final["seed"]))        # never on a command line: a hidden seed would reach logs
cmd = [RUN, "-m", "robodiy_sim.episode", "--task-dir", "/opt/robodiy/task", "--program", str(prog), "--out", str(ep),
       "--seed-file", str(DATA / "replay_seed.txt"), "--render", "video", "--backdrop", "--open-set", "--hot-mount"]
ref = os.environ.get("ROBODIY_VIDEO_KIND") == "reference"
# a run's video is rendered more coarsely (1 subframe: about 6x faster than the reference's 6, a little noisier) so
# that a 900 s episode renders within the collect hook's time
sub = "1"
if ref:   # 6 subframes; fewer for a long episode (6 for 300 s, 4 for 450 s, 3 for 600 s), which would not render in time
    sub = str(max(2, min(6, int(round(6 * 300.0 / max(float(final.get("sim_time_s") or 0.0), 300.0))))))
cmd += ["--subframes", os.environ.get("ROBODIY_VIDEO_SUBFRAMES", sub)]
if (DATA / "designs").is_dir() and any((DATA / "designs").iterdir()):
    cmd += ["--designs", str(DATA / "designs"), "--printed", str(DATA / "printed")]
try:
    with open(DATA / "video.log", "w") as lf:
        r = subprocess.run(cmd, stdout=lf, stderr=subprocess.STDOUT, timeout=max(60.0, float(os.environ.get("ROBODIY_VIDEO_TIMEOUT_S", "2700")) - waited))
except subprocess.TimeoutExpired:
    print("REPLAY_TIMEOUT: no video (the collect hook's time is 3000 s)", flush=True)
    (REC / "video.json").write_text(json.dumps({"video_source": None, "reason": "replay timed out"}))
    sys.exit(0)
if r.returncode or not (ep / "EPISODE_DONE").exists():
    print("REPLAY_FAILED (see video.log)", flush=True); sys.exit(0)
same = None
try:
    live = final["parts_final"]
    import math
    rp = {}
    tr = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    rp = tr[-1]["parts"] if tr else {}
    same = all(math.dist(live[k]["pos"], rp[k]["pos"]) < 0.001 for k in live)
except Exception:
    pass
kind = "oracle" if ref else "pilot"
raw = DATA / "replay_raw.mp4"
subprocess.run([RUN, "-m", "robodiy_sim.compose_video", str(ep), str(raw), "--kind", kind], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
if raw.exists():           # the renderer's own 1080p H.264, not re-encoded (only remuxed so that it streams)
    mux = ("import imageio_ffmpeg, subprocess, sys; subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-y', '-loglevel', 'error', "
           "'-i', sys.argv[1], '-c', 'copy', '-movflags', '+faststart', sys.argv[2]], check=True)")
    subprocess.run([RUN, "-c", mux, str(raw), str(REC / "replay.mp4")])
(REC / "video.json").write_text(json.dumps({"video_source": "replay", "replay_matches_live": same, "seconds_to_render": round(time.time() - t0)}))
print("VIDEO", (REC / "replay.mp4").exists(), "matches_live", same, flush=True)
