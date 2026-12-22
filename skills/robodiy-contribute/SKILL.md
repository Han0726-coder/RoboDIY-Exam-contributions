---
name: robodiy-contribute
description: Guide a contributor from a task idea (a robot job the stock gripper cannot do) to a RoboDIY Exam task folder that passes `robodiy check`, ready for a pull request. Use when someone wants to add or port a task to RoboDIY Exam.
---

# Contributing a RoboDIY Exam task

You help a contributor build one task, `tasks/<name>-standard/` (and its derived twin `tasks/<name>-privileged/`),
until `robodiy check` passes. Read `CONTRIBUTING.md`, `docs/task-format.md` and `docs/scene-api.md` first; the template
in `templates/task/` has a comment on every file. Work as a guide: ask what you cannot infer, show back what you
inferred, then build.

## 0. Gather

Ask for, or infer and confirm:

1. **The job**, in one sentence (it becomes the goal sentence), and the setting (kitchen, home, industrial, lab,
   hospital, electronics; or other, naming it in `setting_other`).
2. **Why the stock fingers fail**: the physical reason. This becomes `controls/stock_only.py` and section 4 of the
   card. No reason, no task.
3. **The tools a person would print** (one or more), and the tool changes. This becomes the reference solution.
4. **What changes between scenes**: positions, and at least one property found only by touch (a force, a depth, a
   stiffness), with ranges.
5. **How success is checked** from the recorded state: predicates with thresholds; the stages in order.
6. **Existing code** (a scene, a controller, designs) to port, if any.
7. Is it new? No existing task should do the same job.

## 1. Create

```bash
robodiy new tasks/<name>-standard --setting <setting> --title "<Title>"
```

`<name>`: four or five lowercase words joined by dashes that say what is done (`repair-the-failed-server-node`,
`book-from-packed-shelf`); `robodiy new` and `robodiy lint` check it.

## 2. Write, in this order

1. `environment/sim/task/scene.py`: `make_spec` first (every varying value from the seed, hidden values listed under
   `"hidden"`), then `build_scene`, `add_lights`, `CAMERAS` (fixed cameras of the cell that show the work area; they
   do not follow the seed), `privileged_observation` (exact poses and sizes; never a hidden value), `name_of`,
   `extra_state` (anything `verify.py` needs that is not a pose), `public_inventory`. Only assets in the image
   (`docs/scene-api.md`).
2. `tests/verify.py`: predicates with the thresholds in `TOL`, final-state conditions with release and stillness,
   `physics_integrity`, ordered stages ending with `done`. Put the stage names in `[metadata] stages`.
3. `instruction.md` `## The task` (the other sections are the platform's; `robodiy sync` writes them), for the
   standard mode: goal, the scene as a person would see it (no coordinates or measured sizes of the objects), success
   with the verifier's numbers, conventions, what differs between scenes and what is hidden. Never name the tool.
4. In the private part, `private/<name>/` (git-ignored; never commit, push or paste it anywhere public):
   `solution/program.py` (`run(api)`, run in the privileged twin) and `solution/designs/<name>/` (design.json +
   design.py; `platform/kit/printer.md`). It finds the hidden properties by touch (guarded moves), never by assuming
   the public scene. `REFERENCE.md` describes its steps (card.md does not).
5. In the private part too: `controls/nop.py`, `controls/stock_only.py` (a real attempt), and if you can a plausible
   wrong-tool control with its designs in `controls/designs/`.
6. `task.toml` `[metadata]`, `README.md`, `card.md`. Then `robodiy sync` and `robodiy lint`.

## 3. Iterate

```bash
T=tasks/<name>-standard; P=private/<name>
robodiy grade $T $P/solution/program.py --designs $P/solution/designs --video
```

Read `result.json` and watch `replay.mp4` in the trial folder it prints (`verifier/`): the predicates and stages of
the episode. Fix the reference solution (or the task) until it succeeds. Run each control the same way: it must fail.
A control that succeeds means the task is not what the card says.

Then check robustness on 10 more seeds: `robodiy grade ... --seeds 21,22,...,30`. The reference must succeed on at
least 6 of the 10; report the count in the pull request. Run the wrong-tool control on a few of them as well: it must
fail on every scene.
Fix the cause of any failure (a press that stops short, a part placed slightly tilted), not the seed.

## 4. Finish

```bash
robodiy record $T     # media/oracle.mp4, media/poster.jpg; watch the video
robodiy check $T      # the gate; writes gate/report.json and the episodes' records in $P/gate/trials/
for i in 1 2 3 4 5; do robodiy run $T -m openai/gpt-6-astra --jobs-dir jobs/quick; done   # the difficulty check
robodiy report jobs/quick/*   # at most two of the five may succeed, or the task is too easy
robodiy eval $T       # required: the five official models, each in both modes; writes gate/models/
robodiy review $T     # what the maintainers will see: every line must hold
```

`robodiy eval` runs GPT-6.2 Astra, GPT-6 Astra and GPT-6 Luna in Codex, and Claude Opus 5.5 and Claude Sonnet 5.5
in Claude Code, at high effort, each in both modes: ten episodes, with the contributor's own accounts (a `codex login`
or `OPENAI_API_KEY`; a `claude setup-token` token in `CLAUDE_CODE_OAUTH_TOKEN` or `ANTHROPIC_API_KEY`). It is long
(hours): run it detached; it resumes where it stopped. It is required: these ten runs are the task's results, and a
task is merged once `gate/models/` holds all ten. Run the difficulty check first (GPT-6 Astra, five standard runs on
the public scene, about 45 minutes): three or more successes mean the task is too easy; make it harder before `eval`.

Then `robodiy media upload $T` (it opens a pull request with the videos and the agents' logs on RoboDIY Exam's
media dataset on Hugging Face; the contributor needs `pip install huggingface_hub` and `hf auth login`), and open the
GitHub pull request (only `tasks/<name>-standard/`, with `gate/report.json`, and `tasks/<name>-privileged/`) with what
`robodiy review` printed and the media link. Then `robodiy pack $T --pr <number>` and tell the contributor to email
`private/<name>-reference.zip` to yunbeizhang.ml@gmail.com with the subject `<name> PR #<number>` (do not send it
yourself unless asked, and never attach it to the pull request). Do not change the task or its private part after
the gate: the maintainers check that the evidence and the package are of the folder they receive.

## Give up, and say so, when

- the stock gripper cannot be shown to fail for a physical reason;
- the reference solution cannot succeed without scene-specific code or values it could not observe;
- success needs a judgement no verifier can compute from the recorded state;
- the scene needs an asset that is not in the image (propose it as a platform change instead).
