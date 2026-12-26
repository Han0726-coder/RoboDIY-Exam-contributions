# Task format

A RoboDIY Exam task is a pair of [Harbor](https://github.com/laude-institute/harbor) task folders: `tasks/<name>-standard/`,
which you write, and `tasks/<name>-privileged/`, which `robodiy sync` derives from it (the same task, where
`observe()` also reports exact poses and sizes). `robodiy new` creates the standard folder from
[`templates/task/`](../templates/task/). Files are of three kinds:

- **yours**: you write them;
- **derived**: `robodiy sync` and `robodiy check` write them; never edit them by hand (`robodiy lint` checks that they
  are up to date). The whole privileged folder is derived;
- **platform**: identical in every task (`robodiy sync` writes them; `robodiy lint` refuses a changed copy), so a
  platform fix reaches every task.

```
<name>-standard/
├── task.toml                      yours      Harbor's config + RoboDIY Exam's [metadata]
├── instruction.md                 yours      what the agent reads (three sections are the platform's, word for word)
├── README.md                      yours      one paragraph for the site
├── card.md                        yours      the task card: scenario, why the stock gripper fails, predicates, stages, risks
├── environment/
│   ├── Dockerfile                 platform   the agent's container (FROM robodiy-agent): the kit and workspace/
│   ├── docker-compose.yaml        platform   the agent (`main`) + the robot service (`sim`, one GPU)
│   ├── sim/
│   │   ├── Dockerfile             platform   the robot service (FROM robodiy-isaac51)
│   │   └── task/
│   │       ├── scene.py           yours      the scene module (docs/scene-api.md)
│   │       ├── robodiy.json       derived    runtime config from task.toml
│   │       └── episode.json       derived    the seed of the episode (the public seed)
│   └── workspace/                            the agent's /app/output/ at the start
│       ├── instruction.md         derived    copy of instruction.md
│       ├── api_reference.md       derived    the robot's requests, generated from the code, with this task's bounds and mode
│       └── designs/               derived    empty: the agent's designs go here
├── tests/
│   ├── Dockerfile                 platform   the verifier (no GPU, no network; tests are baked in)
│   ├── docker-compose.yaml        platform
│   ├── test.sh                    platform   runs platform/runtime/grade_live.py
│   ├── verify.py                  yours      judges the episode record: predicates and stages
│   ├── episode.json               derived    the seed of the episode the verifier expects (the public seed)
│   └── robodiy.json               derived    runtime config
└── gate/                          derived    `robodiy check`: report.json, the gate's summary;
                                              `robodiy eval` (required): the official models' runs (models/<run>/)
<name>-privileged/                 derived    the same folder with mode = "privileged" (`robodiy sync`; marked by DERIVED)
```

### The private part

The reference solution, the controls and the records of the gate's episodes are never in the repository: a published
solution would let a model learn the exam's answer. They live in the task's private part, `private/<name>/` at the root
of your checkout (git-ignored; `robodiy new` creates it; `ROBODIY_PRIVATE=<dir>` puts it in `<dir>/<name>/`):

```
private/<name>/
├── REFERENCE.md                   yours      the reference's steps and what each control tries (not in card.md)
├── solution/
│   ├── program.py                 yours      the reference solution, run(api)
│   └── designs/<name>/            yours      its printed tools (design.json + design.py)
├── controls/
│   ├── nop.py                     yours      does nothing: must fail
│   ├── stock_only.py              yours      a competent attempt with the stock fingers only: must fail
│   ├── <other>.py                 yours      other plausible wrong attempts (optional): must fail
│   └── designs/<name>/            yours      designs the controls use
└── gate/trials/<episode>/         derived    `robodiy check`: what each episode of the gate showed
```

`robodiy check`, `record` and `hidden` read the reference from there (Harbor's oracle agent gets it in a temporary copy
of the task, with the platform's `solve.sh`). `robodiy pack <task> --pr <number>` writes `private/<name>-reference.zip`;
you email it to yunbeizhang.ml@gmail.com (subject `<name> PR #<number>`) after opening the pull request. The
maintainers keep it in their private store, check it with `robodiy review` and run it on the hidden scene. `robodiy lint`
refuses a task folder that holds `solution/`, `controls/`, `gate/trials/` or `REFERENCE.md`.

## How an episode runs

Harbor starts two containers. `main` is the agent's: the kit (`./robot`, `robot_client.py`, `run_program.py`,
`./print_check.sh`, `printer.md`) and the workspace, no simulator and no scene code. `sim` is the robot service
(`platform/sim/robodiy_sim/live.py`): it builds the scene of the seed in `episode.json`, settles it, and answers the
agent's requests on port 8765. The simulation advances only while a request runs. A design the agent requests
(`request_tool D:<name>`) is uploaded from `designs/<name>/`, printed by the station's printer (the first time; 60 s
of the episode's clock) and mounted on the robot.

The episode ends when the agent sends `finish`, or when its time is up. Then Harbor's collect hooks stop what the agent
left running and ask the robot service to end the episode: the robot holds still for 2 s, the service writes the
record to `/data/record/`, and (unless `ROBODIY_VIDEO=0`) renders the video by replaying the recorded requests. Harbor
copies the record to the verifier, which never sees the agent's container: `grade_live.py` checks that the record is
of this task's scene (the seed in `tests/episode.json`) and runs `verify.py` on it.

The maintainers' hidden scene is the same task with another seed: an overlay copy whose `episode.json` and
`tests/episode.json` carry it (`robodiy hidden`).

## task.toml

Harbor reads `[task]`, `[agent]`, `[environment]`, `[verifier]`; leave the template's values unless a field below says
otherwise. RoboDIY Exam reads `[metadata]`:

| Field | What |
|---|---|
| `title` | the short title on the site |
| `setting` | where the task happens: kitchen, home, industrial (a factory or workshop), lab, hospital, electronics, or `other` with `setting_other` naming it (name a new setting in the pull request; the maintainers may add it to the list) |
| `mode` | `standard` (`robodiy sync` writes `privileged` in the twin) |
| `simulator`, `robot` | `isaac-sim-5.1`, or `omnigibson` for a task in a BEHAVIOR-1K house (OmniGibson 3.9.2, the version in the platform image) ([scene-api.md](scene-api.md#omnigibson-tasks)); the robot as the agent sees it |
| `diy`, `tool_changes` | tools the reference solution prints; tool changes it makes |
| `stages` | the stage names of `verify.py`, in order |
| `hidden_property` | what changes from scene to scene and can only be found by touch |
| `public_seed` | the seed of the public scene (the maintainers keep one hidden seed) |
| `sim_budget_s` | simulated seconds per episode (900; up to 2400 for a long task) |
| `max_prints` | optional: prints per episode (3); a task whose reference prints more tools raises it to that number (the longest task: 8) |
| `arms` | optional: 2 for a two-arm task (its scene sets `BIMANUAL`); the agent then also gets `use_arm` |
| `workspace_bounds` | as `scene.workspace(spec)` |
| `authors`, `license` | names as they should be credited; the task's licence (CC-BY-4.0) |
| `expert_time_estimate_hours` | how long a person who knows the tools would need |
| `protocol` | `robodiy/0.2` |

`[agent] timeout_sec` is the agent's time budget; `robodiy sync` writes it into the instruction's time-limit section.
`[task] name` is `robodiy-exam/<folder name>`. A task's `<name>` is four or five lowercase words joined by dashes that
say what is done (`repair-the-failed-server-node`, `book-from-packed-shelf`): it is how everyone refers to the task.

## instruction.md

Three sections are the platform's text, word for word with this task's numbers and mode: `## How you control the
robot`, `## Rules`, `## Time limit` (`robodiy sync` writes them; `robodiy lint` compares them). You write the title and
`## The task`, for the standard mode: the goal sentence; the scene as a person would see it, the objects by their
appearance and where they are, without coordinates or measured sizes; what differs from scene to scene (without
numbers), and what is hidden; the success conditions with the same numbers as `verify.py`; units, frames and conventions. Do not say which
tool to make. The privileged twin's instruction is the same text with the platform's line on what `observe()` reports.

## verify.py

`verify(record_dir)` reads the record (`scene_spec.json`, `trace.jsonl`, `events.json`, `audit.json`, ...) and returns:

```python
{"success": bool,                       # True only if every predicate holds
 "predicates": {name: {"ok": bool, ...measured values}},
 "stages": [{"name": str, "ok": bool, "t": float | None}, ...],   # in order
 "tolerances": {...}}                   # every threshold, the same numbers as instruction.md
```

- Use only the standard library and numpy. No learned judge.
- A condition on the final state also requires that the robot has let go and the parts are still (for at least 1 s).
- A stage counts when its condition first holds at or after the time the previous stage did. Stages are states of the
  world ("bearing lifted", "bearing seated"), usually one per printed tool, ending with `done` = success.
- Include `physics_integrity`: every part dynamic with gravity, no undeclared joint on a part (`audit.json`).

The verifier writes `reward` = 1 if `success`, else 0, and the fraction of stages done (`stage_progress`).

### The episode record

The robot service writes these files into `/data/record/`; `verify.py` needs only the first four.

| File | What |
|---|---|
| `scene_spec.json` | `make_spec(seed)` as the scene was built, hidden values included |
| `trace.jsonl` | one JSON row every 1/30 s of simulated time (every 8 physics steps at 240 Hz), from the start to the end of the 2 s hold after the episode ends |
| `events.json` | `[{"t", "frame", "kind", "phase", ...}]`: tool-station trips (`service_start`, `print_job`, `service_swap_assumed`, `service_done`), guarded stops, suction seals |
| `audit.json` | `parts.<name>`: `kinematic`, `gravity_disabled`, `rigid_body_enabled`; `joints_referencing_parts`: `[{"path", "enabled", "declared", "kind"}]` for every joint whose body0 or body1 is under a part (`declared`: its path starts with an entry of `DECLARED_JOINTS`, or it is the suction joint) |
| `api_calls.jsonl` | every request but `look` and the upload of a design: `t`, `call`, `args`, `result` |
| `final.json` | how the episode ended (`ended_by`: `agent`, `collect_hook` or `budget: ...` when the simulated time was used up), the seed, the mode, the clock, counts of requests, looks, prints and tool changes, the final part poses |
| `designs/`, `printed/`, `designs_printed.json` | the designs the agent sent, what the printer made of them, the printer's public report |
| `run_status.json` | an error of the robot service, if any |
| `replay.mp4`, `video.json` | the video of the episode (when rendered) |

A trace row:

| Key | What |
|---|---|
| `t` | simulated time (s) |
| `phase` | `settle`, `program`, `tool_service`, `post_finish_hold` |
| `tool` | the mounted tool: `T00` (stock fingers) or `D_<name>` (the design `designs/<name>/`) |
| `q`, `q_cmd` | measured and commanded joint positions (7 arm joints, 2 finger joints) |
| `hand_pos`, `hand_quat`, `tcp` | wrist flange pose (quaternion w, x, y, z) and the tool's working point (m) |
| `jaw`, `vacuum`, `attached` | jaw opening (m, finger tools), vacuum on, the part a suction cup holds |
| `parts.<name>` | `pos`, `quat_wxyz`, `linvel` (m/s), `angvel` (rad/s) of every part in `PARTS`. Since platform 0.5.0 both speeds come from the change of the pose since the row before. Before that they were the solver's own, which can read up to 20 mm/s for a part that a joint or two contacts hold still: do not judge a rest by them |
| your `extra_state(env)` keys | numbers your scene measures (for example a force on part of a workpiece) |
| `contacts` | `{"a\|b": {"F": N, "N": N, "z": m}}`: every pair in contact during the last 1/30 s. `N`: how hard one body pushes the other, the size of the vector sum of the contact forces, averaged over the 1/30 s (8 physics steps). `F`: the sizes of all contact forces added up, in the worst of the 8 steps; it is high for a squeeze or a jam even when nothing pushes, and a pair that is only near each other is listed with 0. `z`: the lowest contact point. The two names are sorted. Both forces are those that press the surfaces together, without friction: a pull on a gripped part does not show in them. Pairs are reported for the parts, the hand, the fingers and the tool; an arm link that touches a fixture is not listed |
| `arm`, `other_arm` | two-arm tasks: the arm whose data the row has, and the other arm's tool, joints, hand pose, `vacuum` and `attached` |

For a limit on a force, take the one that the instruction means and say so in it: `N` for a push ("presses on the housing
with more than 150 N"), `F` for a squeeze between the jaws; judge the median over at least 0.1 s, and let a touch count
only above a small force (0.5 N, say).

Contact names: a part's name from `PARTS`; `tool:T00` (the stock fingers' pads) or `tool:D_<name>` (a printed tool);
`robot:<link>` (any other robot link, for example `robot:panda_hand`); the name `scene.name_of(path)` returns for a
static collider; `station`; `floor`; otherwise the collider's prim path.

## Programs (the reference and the controls, in the private part)

A program defines `run(api)`; `api` has the robot's requests as methods (`api.observe()`, `api.look(...)`,
`api.move_hand(...)`, `api.request_tool("D:<name>")`, ...: `environment/workspace/api_reference.md`).
`run_program.py` runs it in the agent's container, against the robot of the episode, and (with `--finish`) ends the episode when it
returns. The reference and the controls run in the privileged twin, so they may read `observe()["objects"]` and
`["fixtures"]`; they find the hidden properties by touch, like an agent.

`api.caption(text, focus_xyz=None, closeup=True)` labels the current step of the reference video in a few words, for
example "Press head: press the outer ring until the bearing seats" (cut at 90 characters). `focus_xyz` aims the
close-up camera; `closeup=False` hides it (on a trip to the tool station, say). It does not affect the robot. Only the
reference solution's captions appear in videos; a video of any other episode names the tool in use instead.

A control gets the folders of `private/<name>/controls/designs/` (it requests the ones it uses as `"D:<name>"`).

## Seeds

`[metadata] public_seed` is the scene of the public episode; `robodiy sync` writes it for the robot service and the
verifier. To check the reference on more scenes, run it on more seeds: `robodiy grade <task>
private/<name>/solution/program.py --designs private/<name>/solution/designs --seeds 21,23,25`. The maintainers draw the hidden seed after review (`robodiy hidden`)
and keep it in their private repository, never in this one.

## The gate's evidence

`robodiy check` writes two parts. `gate/report.json`, in the task folder: every check and its result, each episode's
reward and stage progress, the platform version, the machine, and `private_digest`, the digest of the private part it
used. `private/<name>/gate/trials/<episode>/` for each episode it ran (`oracle1`, `oracle2`, `nop`, one per control):
the verifier's `reward.json` and `result.json` (every predicate and stage), the episode's `final.json` and
`events.json`, its requests (`api_calls.jsonl.gz`), the agent's log and the timing. `robodiy eval` (required) adds
`gate/models/<config>-<mode>/` for each official model and mode (the same files of the verifier, plus `run.json`: the
agent, its version, the model and its settings as Harbor recorded them, the tokens and the cost). Commit `gate/` with
the task and send the private part (`robodiy pack`): the maintainers check both with `robodiy review` instead of
rerunning anything on the public scene; it also checks that no file of the task changed after the gate (git) and that
the package is the one the gate used (`private_digest`).

## Media

`robodiy record <task>` runs the reference solution on the public scene with the video on and writes
`media/oracle.mp4` (the renderer's 1080p H.264, not re-encoded) and a still, `media/poster.jpg`;
`robodiy eval` adds each run's video and the agent's logs (`media/models/<config>-<mode>/`). They stay out of
git: `robodiy media upload <task>` puts them on RoboDIY Exam's public media dataset on Hugging Face
([RoboDIY-Exam/RoboDIY-Exam-media](https://huggingface.co/datasets/RoboDIY-Exam/RoboDIY-Exam-media), `tasks/<name>/`)
as a pull request on the dataset, merged with the task. The maintainers' official runs on the hidden scene go to a
private dataset until they are published.

## When the platform changes

`platform/VERSION` names the image tags (`robodiy-isaac51:<version>`, `robodiy-agent:<version>`). After `git pull`:
`robodiy platform build`, `robodiy sync <task>`, and rerun the gate. `robodiy review` accepts evidence of this version, and of the
earlier ones that `platform/COMPATIBLE` lists for a task that is still synced for one of them.
