# Reviewing a task (maintainers)

The contributor runs the gate and commits its summary (`gate/report.json`) with the task; the task's private part (the
reference, the controls and the gate's episode records) arrives by email as a zip (`robodiy pack`), never on GitHub.
We trust that evidence, check it, and spend our own GPU time only on the hidden scene.

## 0. The private part (the contributor's email)

The subject is `<name> PR #<n>`, the attachment `<name>-reference.zip`. Put it in the private store, a checkout of
`RoboDIY-hidden` (`references/<name>/`), and point robodiy at it:

```bash
git clone https://github.com/RoboDIY-Exam/RoboDIY-hidden ~/RoboDIY-hidden          # private: maintainers only, once
unzip -o <name>-reference.zip -d ~/RoboDIY-hidden/references/                      # references/<name>/...
export ROBODIY_PRIVATE=~/RoboDIY-hidden/references                                 # robodiy reads <dir>/<name>/
```

Commit it to `RoboDIY-hidden` only after the task is merged (step 4). Never forward it, attach it to the pull request
or copy it into this repository.

## 1. The evidence (no simulator, seconds)

```bash
gh pr checkout <n>
robodiy review tasks/<name>-standard        # for each task of the pull request
```

`robodiy review` runs `robodiy lint` (which refuses a task folder with `solution/`, `controls/` or episode records) and
checks the evidence: the gate passed; the private part is the one the gate used (`private_digest` in
`gate/report.json`); no file of the task changed after the commit that holds the evidence (git); it ran on this
platform version; every episode was of the public scene, in the right mode; the reference succeeded twice and ended in
the same state; nothing done and every control failed; the stage names match `[metadata] stages`. If the contributor
ran the official models (`gate/models/`, required: all ten), each ran once per mode on the public scene, with the configured
agent, model, version and effort, the default time limits, and a model that answered. It prints one line per episode
(reward, stages, simulated time, wall time, the predicates that failed), one line per official run, and the machine
the gate ran on.

## 2. Reading

- **The video** (on the media dataset's pull request): the robot does what the card says, the parts behave physically, and success in the video is success
  on a real robot.
- **instruction.md**: written for the standard mode: the scene described by what a person would see, with no
  coordinates or measured sizes of the objects; the goal and the success conditions match `verify.py` number for
  number; nothing says which tool to make; what differs between scenes is named without numbers, and what is hidden is
  said to be hidden.
- **scene.py**: `make_spec` draws everything from the seed; hidden values are not in `privileged_observation`; the
  cameras (`CAMERAS`) are fixed and do not follow the seed; no network; only image assets; every mechanism beyond
  contact physics is in `DECLARED_JOINTS` and the card.
- **verify.py**: no learned judge; final-state conditions require release and stillness; `physics_integrity` is
  checked; stages are world states in order.
- **controls**: `stock_only.py` is a real attempt (not a straw man), and fails for the reason the card gives. A good
  task also has a plausible wrong-tool control: it is what shows that the task's premise holds.
- **The private part**: `REFERENCE.md` describes the reference and the controls; the controls' predicates
  (`gate/trials/<control>/result.json`) fail for the reasons the card gives, not by accident (a control that only fails
  because it dropped the part shows little). The difficulty check in the pull request: GPT-6 Astra succeeded at most twice
  in its five standard runs on the public scene (three or more: too easy). Skim the official runs (`gate/models/`; a task without all ten is not merged): a task every
  model solves quickly is too easy; a run that failed for a reason outside the task (the agent could not reach the
  robot) is a platform problem.

## 3. The hidden scene (our GPU, about 5 minutes)

```bash
robodiy hidden tasks/<name>-standard --overlay ~/robodiy-hidden --seeds ~/RoboDIY-hidden/seeds.json   # ROBODIY_PRIVATE set as in 0
git -C ~/RoboDIY-hidden commit -am "<name>: hidden seed" && git -C ~/RoboDIY-hidden push   # the first time only
```

The first time, it draws the task's hidden seed from the system's random source and adds it to `seeds.json` of the
private repository `RoboDIY-hidden` (the seed is never printed, and never enters this repository or a job name); later
it reads it from there, so every maintainer and machine uses the same hidden scene. It writes the overlay copies of
the task in both modes (`~/robodiy-hidden/<name>-standard`, `<name>-privileged`) and runs the reference solution
(from the private part) there: it must succeed. That is the only episode we run; the controls and every other check
are the contributor's gate. If a control's evidence looks borderline, run it there too (`robodiy grade
~/robodiy-hidden/<name>-standard $ROBODIY_PRIVATE/<name>/controls/<control>.py --designs
$ROBODIY_PRIVATE/<name>/controls/designs`).

For a contributed task this hidden episode is for information only: a contributor's reference has to succeed on at
least 6 of 10 seeds of their own, not on every scene, and for now its results are the public scene's (§ 4). Run it to
draw and keep the seed, and note the outcome in the review; a failure there does not block the merge. The public
scene below does.

Run the reference on the public scene too (`robodiy grade tasks/<name>-standard
$ROBODIY_PRIVATE/<name>/solution/program.py --designs $ROBODIY_PRIVATE/<name>/solution/designs`): it must succeed here
as well. `robodiy review` printed the machine the gate ran on; if yours has the same CPU, run this one on another
machine. A reference that succeeds on one machine and fails on the other is open loop at the step that failed: ask the
contributor to check the result of that step from the observation and retry it
([evaluation](evaluation.md#1-a-valid-task-the-gate)).

If the reference fails (for a contributed task: on the public scene), do not merge: tell the contributor how the
episode failed (never the seed or its hidden values), ask for a fix shown on 10 more seeds of their own (at least 6
succeed), and run the new version on the same hidden scene
(rerunning `robodiy hidden` reuses the drawn seed). Draw again (`--redraw`) only if the scene itself changed, never to
pick a seed. `RoboDIY-hidden` is the only copy of the seeds that matters; the overlays can be rebuilt from it.

## 4. Merge and official runs

Merge only when the pull request shows the reference succeeded on at least 6 of 10 more seeds, the difficulty check
passed (GPT-6 Astra, five standard runs: at most two successes) and `gate/models/` holds all ten official runs. Merge, and merge the task's pull request on the media dataset (Hugging Face; its link is in the GitHub pull request;
if it is still a draft, press Publish first: a draft cannot be merged). Commit the private part to `RoboDIY-hidden`
(`references/<name>/`) and push. Then run `robodiy index` (it rewrites `tasks/README.md`: the list of tasks and how many
each contributor has authored), and commit it.

For now, a contributed task's results are its contributor's ten official runs on the public scene (`gate/models/`):
we do not run the official models on contributed tasks. The steps below are for the maintainers' own tasks.

Run each official model on the task's hidden scene, in both modes (the leaderboard). On each machine that runs
them, first run the hidden reference there (`robodiy hidden` again: it reuses the seed and only runs the reference);
if it fails on that machine, run no model on the task there and tell us. Note the machine (CPU, GPU, driver) with the
results.

```bash
for cfg in configs/official/*.yaml; do for mode in standard privileged; do
  harbor run -c $cfg -p ~/robodiy-hidden/<name>-$mode --job-name $(basename $cfg .yaml)-<name>-$mode
done; done
robodiy report jobs/*-<name>-*
```

Their videos go to the private runs dataset (`RoboDIY-Exam/RoboDIY-Exam-runs`, with
`robodiy.media.upload_run`) until the results are published: they show the hidden scene. Add the task and its
results to the site, and credit the authors.

## Result submissions

Check the agent, versions and settings of the submitted configuration and its public-scene job folders
(`robodiy report`: no trial over the time or token caps), run the configuration on the hidden scenes as above, then
add the row.
