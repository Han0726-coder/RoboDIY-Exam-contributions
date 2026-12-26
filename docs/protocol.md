# Protocol (robodiy/0.2)

This page fixes what an official RoboDIY Exam result means. A task states the protocol it follows in
`[metadata] protocol`.

## The task, from the agent's side

- The agent's container holds `/app/output/`: the instruction, the robot API (`api_reference.md`), the printer guide
  (`printer.md`), the robot client (`./robot` in the shell, `robot_client.py` in Python), `run_program.py` (runs a
  program `run(api)` against the robot), `./print_check.sh` and an empty `designs/`. Python 3 with numpy, scipy,
  OpenCV and Pillow is installed.
- It has no simulator, no scene code and no tests. It reaches the robot only through the robot service of its episode
  (the task's `sim` container), one request at a time: `observe`, `look`, `inspect_tools`, `request_tool`,
  `move_hand`, `move_joints`, `set_jaws`, `set_vacuum`, `wait`, `finish`. The simulation advances only while a request
  runs.
- Sensing. `observe()` returns the joint angles, the tool's working point (TCP), the jaw opening, the mounted tool, the
  episode clock and the wrist force/torque (with sensor noise). `look()` returns, for each camera (the cell's fixed
  cameras and a wrist camera), a 640 × 480 colour image, a depth image (with noise and dropouts like a real depth
  camera), the intrinsics and the camera pose. A guarded `move_hand` stops when the tool pushes harder than a given force,
  from the first contact to the last correction of its aim, and reports where and how hard.
- Modes. **standard**: nothing else; the poses and sizes of objects are not reported. **privileged**: `observe()` also
  reports the exact poses and sizes of the objects and fixtures (`objects`, `fixtures`) and what the robot and its tool
  touch, with the force (`recent_contacts`). In both modes, what the instruction says is hidden is never reported.
- Tools. `request_tool T00` mounts the stock fingers; `request_tool D:<name>` uploads `designs/<name>/`, has the
  station's printer print it (the first time) and mounts it. At most 3 prints per episode unless the task sets more
  (`[metadata] max_prints`, up to 8 so far), each 60 s of the episode's clock. A tool must fit through the opening of the tool station: the
  printer refuses a wider one, at no cost. `./print_check.sh designs/<name>` runs the same checks in the agent's own container, free.
- Network: only the hosts of the model providers (`[agent] allowed_hosts`). The agent must not fetch a solution.
- Time: `[agent] timeout_sec` of wall-clock time (90 minutes in the first tasks: the station's prints count), and `[metadata] sim_budget_s` of the
  episode's simulated time (900 s unless the task sets another).

## The episode and the grade

- There is one episode, and it is the one graded: no resets, no practice episode.
- It ends when the agent sends `finish`, or when its wall-clock time is up (Harbor then stops whatever the agent left running), or at
  the first request after its simulated time is used up.
  The robot holds still for 2 s; the robot service writes the record (the scene spec, a 30 Hz trace of the robot, the
  parts and every contact, the requests, the tool-station events, an integrity audit, the designs and what was
  printed of them).
- Harbor copies the record from the robot service to the verifier (a separate container, no network, no GPU), which
  never sees the agent's container. The verifier checks that the record is of the task's scene (the seed in
  `tests/episode.json`) and judges it with the task's `tests/verify.py`.

`reward.json`:

| key | meaning |
|---|---|
| `reward` | 1 if every predicate held, else 0 (the score) |
| `stage_progress` | the fraction of the task's stages done in order (secondary column) |
| `privileged`, `public_seed` | 1 in the privileged mode; 1 on the public scene |
| `ended_by_agent` | 1 if the agent sent `finish`, 0 if a time was up |
| `sim_time_s`, `n_actions`, `n_looks`, `prints`, `tool_swaps`, `wall_s` | cost and behaviour, for analysis |

The verifier also writes `episode.json` (the same numbers, the names of the stages done, the mode, how the episode
ended) and `result.json` (every predicate and stage of `verify.py`).

An infrastructure failure (no record from the robot service, a scene that does not match the frozen one) writes
`reward` 0 with `infra_error` 1. Such a trial is rerun, not scored.

## Scenes

- A seed fixes the scene within the ranges of the task's `make_spec` (the instruction names what changes, never by
  how much); the scene is rebuilt from the seed wherever the task runs.
- `[metadata] public_seed` is the task's scene in this repository: anyone can run on it. The maintainers also run each
  task on scenes of their own, drawn from the same ranges, for the leaderboard.

## Official runs (robodiy/0.2)

| | |
|---|---|
| Harnesses | Codex CLI 0.174.0 (Harbor's `codex` agent) for GPT models; Claude Code 2.1.337 (Harbor's `claude-code` agent) for Claude models |
| Models | GPT-6.2 Astra, GPT-6 Astra, GPT-6 Luna; Claude Opus 5.5, Claude Sonnet 5.5; all at reasoning effort `high` |
| Runs | 1 episode per task and mode: on the hidden scene, run by the maintainers, for the maintainers' tasks; on the public scene, run by the contributor (`robodiy eval`, `gate/models/`, required), for a contributed task |
| Time | `[agent] timeout_sec` per task |
| Tokens | at most 50M input and 1M output tokens per run; a run over either is scored 0 (`robodiy report`) |
| Harbor | 0.28.0, Docker environment, one trial at a time per GPU |
| Images | `robodiy-isaac51` and `robodiy-agent` built from `platform/` at the version in `platform/VERSION` |

Other models run under the same rules: Gemini models in Antigravity CLI 1.6.2 at effort `high` (`configs/gemini/`), and
Kimi K3.1 (effort `high`), Mistral Large 3 and Qwen3-VL-235B in Kimi Code 2.10.2 on Amazon Bedrock (`configs/open/`). They
are not among the five models a contributor runs.

The configurations are in [`configs/official/`](../configs/official/). The headline numbers are the success rate
(mean `reward` over tasks) in each mode; stage progress is reported next to them.

## What may not change

A result is official only if the task folders, the platform version and the configuration are the released ones. An
agent may not read the tests, the scene code or the simulator (it cannot: they are not in its container), and the
verifier reads only the robot service's record.

## Versions

The protocol version changes when what the agent sees or does, the episode or the grading changes. Results under
different protocol versions are not compared. New official models can be added within a version.
robodiy/0.1 was the retired rehearsed format.

[Platform 0.5.0](platform-0.5.0.md) (December 2026) corrects faults within robodiy/0.2. For every finished run we checked against its
record whether a corrected fault or a corrected task touches it. The runs that are touched are repeated on 0.5.0, the others
stand.
