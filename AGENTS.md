# AGENTS.md: a map for coding agents working in this repository

Read first: `README.md`, `docs/protocol.md`, `docs/task-format.md`, `CONTRIBUTING.md`. To help someone build a task,
follow `skills/robodiy-contribute/SKILL.md`.

## Where things are

| What | Where |
|---|---|
| Tasks | `tasks/<name>-standard/` (written) and `tasks/<name>-privileged/` (derived by `robodiy sync`): Harbor task folders |
| A new task's starting point | `templates/task/` (`robodiy new`) |
| The simulator library (robot, API, station, printer mounts, recording) | `platform/sim/robodiy_sim/` |
| The robot service of an episode | `platform/sim/robodiy_sim/live.py` (requests: `api.py`; the world: `env.py`) |
| The end of an episode, the verifier, the print cache | `platform/runtime/` (`finalize.py`, `grade_live.py`, `printing.py`) |
| The printer | `platform/printer/printer.py` (pinned venv: `requirements.txt`) |
| The agent's kit (`robot`, `robot_client.py`, `run_program.py`, `print_check.sh`, `printer.md`) | `platform/kit/` |
| Images | `platform/images/isaac51/` (simulator, FROM the pinned Isaac Sim 5.1 image), `platform/images/agent/` |
| The `robodiy` command | `robodiy/` (`cli.py`; `lint.py` holds every static rule; `evidence.py` the review; `models.py` running models, `robodiy run` and `robodiy eval`) |
| Official configurations (Codex + GPT, Claude Code + Claude; effort high) | `configs/official/` |
| Gemini configurations (Antigravity CLI, no web search; effort high) | `configs/gemini/`, `agents/antigravity_agent.py` |
| Open models on Amazon Bedrock (Kimi Code, no web tools; effort high) | `configs/open/`, `agents/kimi_code_agent.py` |

## Invariants

- The agent's container never holds the simulator, the scene code, the tests or a solution. It reaches the robot only
  through the robot service of its episode (the task's `sim` container), which never reports success.
- In the standard mode the robot service reports only the robot's state and its sensors (cameras, depth, wrist
  force/torque, contacts of guarded moves); the privileged mode adds the scene's `privileged_observation`. Neither
  reports a hidden property.
- The verifier reads only the record the robot service wrote (collected by Harbor from `sim`), never the agent's
  container. Designs' build code runs as the unprivileged `robodiy-print` user.
- A scene is a pure function of its seed; the robot service and the verifier read the episode's seed from the task
  folder (`environment/sim/task/episode.json`, `tests/episode.json`), and the verifier refuses a record of another seed.
- The hidden seed never enters this repository, a job name or a printed line: `robodiy hidden` keeps it in the
  maintainers' private repository (RoboDIY-hidden) and writes the hidden overlay outside this one.
- Platform files in a task are byte-identical to the template, and the privileged folder is exactly what
  `robodiy sync` derives (`robodiy lint` checks both). A platform change goes in its own pull request and bumps
  `platform/VERSION` when the images change.
- Success is decided by `tests/verify.py` from the recorded episode, with no learned judge.

## Checks

```bash
robodiy lint                       # every task, no simulator
robodiy check tasks/<name>-standard      # the gate, needs a GPU and the platform images; writes gate/report.json
                                         # and the episodes' records in private/<name>/gate/trials/
robodiy pack tasks/<name>-standard       # the private part (reference, controls, records) in a zip for the maintainers
robodiy eval tasks/<name>-standard       # optional: the official models on the task, both modes; writes gate/models/
robodiy review tasks/<name>-standard     # maintainers: check the evidence with the private part (no simulator)
robodiy hidden tasks/<name>-standard --overlay ~/robodiy-hidden --seeds ~/RoboDIY-hidden/seeds.json   # maintainers: the reference on the hidden scene
```

## Style

Plain, specific English in every document an agent or a person reads: what a thing is and does, with its numbers.
The instruction of a task describes the scene as a person would see it and never names the tool to make.
