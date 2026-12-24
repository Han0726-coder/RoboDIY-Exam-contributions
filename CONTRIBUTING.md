# Contributing a task

Thank you for helping build RoboDIY Exam. A task here is one robot job that the stock gripper cannot do, for a physical
reason a person would recognise, and that a 3D-printed tool (or a few) makes possible.

## In short

**What you hand in**

- `tasks/<name>-standard/`, the folder you write: the scene, the instruction, the verifier, a README and a card. Its
  `gate/report.json` is the gate's summary, written by `robodiy check`.
- `tasks/<name>-privileged/`, which `robodiy sync` writes for you.
- The task's **private part**, which never goes on GitHub: the reference solution, the controls that must fail and the
  records of the gate's episodes. You keep it in `private/<name>/` (git-ignored), and `robodiy pack` puts it in one zip
  that you email to the maintainers.
- A pull request on our media dataset on Hugging Face with the reference's video and poster. `robodiy media upload`
  makes it.
- A pull request on GitHub with the two folders, the gate's summary and the media link.

**Why the reference is private.** The tasks are an exam: a published solution would let a model (or its training
data) learn the answer instead of finding it. So the reference program, its designs, the controls (a wrong-tool control
is usually the reference with another tool) and the gate's episode records stay with the maintainers.

**How you know it passes**

`robodiy review tasks/<name>-standard` runs the same checks we run with your package. When it ends with
`evidence: ok`, your task has passed everything we check on your side: the gate, that the private part is the one the
gate used, and that nothing changed after it. We run the same command with your package unpacked; then we read the
task, watch the video and run your reference once ourselves on a scene of our own, and merge.

## What makes a good task

1. **The stock gripper fails, for a stated reason.** A competent program with the stock fingers scores 0, and
   the control `stock_only.py` shows it (a part lies flush in a pocket, a gap is narrower than the fingers, a force would
   damage the part).
2. **It can be solved.** A reference solution that uses only the robot API and printed tools succeeds on your scene,
   and on any other scene drawn from its ranges, every time.
3. **It needs judgement, not a recipe.** Something that matters changes from scene to scene and can only be found by
   touch (a press force, a seat depth, a spring stiffness), and the instruction does not say which tool to make.
4. **It is honest physics.** Gravity on, no welds or teleports; any modelled mechanism (a spring-loaded press fit) is
   declared in the card.

Today's strong agents should rarely solve a good task, but they should get somewhere: stage progress shows how far.

**What we need most now** are jobs that take several printed tools one after the other, in one episode: open a housing, change
the part inside, close it again. Most of our tasks need only one tool, and the agents find the long ones the hardest. A good
task with one tool is still welcome.

## Steps

1. **Pick a job.** Choose a robot job the stock gripper cannot do, for a physical reason
   ([What makes a good task](#what-makes-a-good-task)). Build it as your task with the steps below, and open a pull
   request when it is done.

2. **Set up, once.** You need Linux with an RTX-class NVIDIA GPU, Docker with the NVIDIA Container Toolkit, Python 3.11
   or newer and about 80 GB of disk ([README](README.md#requirements)). Fork the repository, then:

   ```bash
   git clone https://github.com/<you>/RoboDIY-Exam && cd RoboDIY-Exam
   pip install -e ".[media]"                          # the robodiy command, and the Hugging Face client
   uv tool install --python 3.12 harbor==0.28.0       # Harbor runs every episode
   robodiy platform build                             # the simulator and agent images, built on your machine
   ```

   For the model runs in step 6 you also need your own accounts: a ChatGPT login for Codex (`npm i -g @openai/codex`,
   then `codex login`) or an `OPENAI_API_KEY`, and a Claude token (`npm i -g @anthropic-ai/claude-code`, then
   `claude setup-token`, and `export CLAUDE_CODE_OAUTH_TOKEN=...`) or an `ANTHROPIC_API_KEY`. For the videos, a
   Hugging Face account (`hf auth login`).

3. **Build the task.**

   ```bash
   git checkout -b task/<name>
   robodiy new tasks/<name>-standard --setting <setting> --title "<Title>"
   ```

   The name is four or five lowercase words joined by dashes that say what is done (`repair-the-failed-server-node`,
   `book-from-packed-shelf`), and no other task uses it. The setting is where the task happens: kitchen, home,
   industrial (a factory or workshop), lab, hospital or electronics; for anywhere else, use `other` and name it in
   `setting_other` (say so in the pull request, and we may add it to the list).

   You write one folder, `tasks/<name>-standard/`, and its private part, `private/<name>/` (`robodiy new` makes both;
   `private/` is git-ignored). In the task folder, fill in every `<...>` and write `task.toml` ([metadata]),
   `instruction.md` (`## The task`), `README.md` (the paragraph shown on the site), `card.md` (the full description),
   `environment/sim/task/scene.py` and `tests/verify.py`. In the private part write the reference
   (`solution/program.py` and its designs in `solution/designs/`), the controls (`controls/stock_only.py`, any other
   control such as `controls/wrong_tool.py`, their designs in `controls/designs/`) and `REFERENCE.md` (the reference's
   steps; the public card does not describe them). The template's comments,
   [docs/task-format.md](docs/task-format.md) (including the episode record that `verify.py` reads) and
   [docs/scene-api.md](docs/scene-api.md) explain every file. `robodiy sync` writes the rest, including
   `tasks/<name>-privileged/`, and `robodiy lint` tells you what is still missing. A coding agent can help:
   [skills/robodiy-contribute](skills/robodiy-contribute/SKILL.md) walks it through the steps.

4. **Make the reference solution work.**

   ```bash
   T=tasks/<name>-standard; P=private/<name>
   robodiy sync $T && robodiy lint $T
   robodiy grade $T $P/solution/program.py --designs $P/solution/designs --video     # one episode; until reward 1
   robodiy grade $T $P/solution/program.py --designs $P/solution/designs --seeds 21,22,23,24,25,26,27,28,29,30
   ```

   The reference solution is a program `run(api)` that drives the robot through the same requests an agent has. It
   runs in the privileged mode (it may read the poses `observe()` reports); the hidden properties it must find by
   touch, like an agent. `grade` prints the reward and the trial folder: read `verifier/result.json` (every success
   condition and stage) and watch `verifier/replay.mp4`. Then check it on 10 more seeds (`--seeds` takes a list, as
   above): it must succeed on at least 6 of the 10. Put the count in your pull request. Run each control the same way:
   it must fail, on every seed you try.

   We also run it on a machine with another CPU, where the physics ends a little differently. Make the reference a
   closed loop: after every step that can go wrong (a grasp, a placement, a part that has to catch or seat), read the
   result from `observe()` and retry or correct before going on, as an agent would have to. A reference that replays
   fixed motions passes on your machine and may fail on ours
   ([docs/evaluation.md](docs/evaluation.md#1-a-valid-task-the-gate)).
   If the arm swings or jerks in your video (its inverse kinematics jumped to another arm configuration, often near a
   wrist joint's stop), set `IK_SMOOTH = True` in `scene.py` ([docs/scene-api.md](docs/scene-api.md)) and keep the
   reference's wrist turns short of the joint's stops: such a jump is the most common reason a reference passes on one
   machine and fails on another.

5. **Record and pass the gate.**

   ```bash
   robodiy record $T     # media/oracle.mp4 and media/poster.jpg: the reference solution's video, full quality
   robodiy check $T      # the gate; writes gate/report.json and the episodes' records in private/<name>/gate/trials/
   ```

   Watch the video: it is what people see of your task. `robodiy check` is the gate: lint; the reference solution
   succeeds twice on your scene and ends in the same state both times; doing nothing fails; every control fails. It
   writes its summary to `gate/report.json` (public, with the task) and what every episode showed to
   `private/<name>/gate/trials/` (private).

6. **Run the official models (required).**

   First the difficulty check: run GPT-6 Astra five times in the standard mode on your scene (about 45 minutes in
   all). It may succeed at most twice. Three or more successes: the task is too easy;
   make it harder, check it again (step 5), and repeat this check. Put the five results in your pull request.

   ```bash
   for i in 1 2 3 4 5; do robodiy run $T -m openai/gpt-6-astra --jobs-dir jobs/quick; done
   robodiy report jobs/quick/*                    # at most two of the five may succeed
   ```

   Then the ten official runs:

   ```bash
   robodiy eval $T       # the five official models, each in both modes: ten episodes; writes gate/models/
   ```

   The models run in the fixed harnesses of `configs/official/`: GPT-6.2 Astra, GPT-6 Astra and GPT-6 Luna in Codex
   CLI 0.174.0, Claude Opus 5.5 and Claude Sonnet 5.5 in Claude Code 2.1.337, all at high reasoning effort, 90 minutes
   per episode, with your accounts from step 2, on your task's public scene. These ten runs are required: they are your
   task's results, and we merge a task once `gate/models/` holds all ten. They show how hard the task is, whatever
   their scores. Runs already in
   `gate/models/` are skipped, so you can stop and resume (`--only gpt-6-luna` runs one model, `--rerun` runs it
   again). The videos and the agents' logs go to `media/models/`, and `robodiy media upload` puts them on your media
   pull request with the reference video.

7. **Check it yourself.** Commit the task folders, then review them exactly as we will:

   ```bash
   git add tasks/<name>-standard tasks/<name>-privileged
   git commit -m "Add task: <Title>"
   robodiy review $T     # must end with: evidence: ok
   ```

   `media/` and `private/` stay out of git (the videos go to Hugging Face, the private part to the maintainers). If you
   change anything in the task or its private part after the gate, run `robodiy check` again (and `robodiy eval --rerun`
   if you ran the models): the review checks in git that the evidence is of the files you hand in, and that the private
   part is the one the gate used.

8. **Open the pull requests, then send the private part.**

   ```bash
   robodiy media upload $T          # opens the pull request with the videos on Hugging Face and prints its link
   git push origin task/<name>      # then open the pull request on GitHub
   robodiy pack $T --pr <number>    # private/<name>-reference.zip: the reference, the controls, the gate's episodes
   ```

   On GitHub, open a pull request from `task/<name>` with only your two task folders (with `gate/report.json`). The
   template asks for what `robodiy review` printed, the media link and the date you sent the package. Leave
   `tasks/README.md` alone: we update the list of tasks and contributors when we merge.

   Then email `private/<name>-reference.zip` to **yunbeizhang.ml@gmail.com** with the subject
   `<name> PR #<number>` (`robodiy pack` prints the exact line). Do not attach it to the pull request, commit it or
   post it anywhere else: it is the exam's answer.

9. **Review.** We put your package in our private store and check the evidence with it (`robodiy review`: the package
   must be the one your gate used), read the scene, the verifier and the instruction, watch the video
   ([docs/review.md](docs/review.md)), and run your reference on your scene on a machine of ours and once on a scene
   of our own. If both succeed, we merge the task and the media, and the task appears on the website with your name.
   Otherwise we tell you how the episode failed (never the scene's values), and you fix the task, run steps 5 to 8
   again and send the new package.

How long things take on one NVIDIA A10: an episode of the reference about 5 minutes once its tools are printed;
printing a complex design 5 to 15 minutes the first time (prints are then cached on your machine); `record` about 25
minutes; the gate about 20 minutes; `eval` several hours (ten episodes of up to 90 minutes, each with its video). Run
the long ones detached and check the log. Ctrl-C stops a command; it does not go on to the next step.

## Rules

- A pull request holds one task or several (each its own two folders with its own `gate/report.json`, and its own
  package; run `robodiy review` on each). A pull request that changes `platform/`, `robodiy/`, `templates/`, `configs/` or `docs/` is a platform
  change: open an issue first and keep it separate from tasks.
- Do not edit platform files or derived files (the whole privileged folder among them) by hand; `robodiy sync`
  writes them and `robodiy lint` checks them.
- Use only the assets in the platform image. A new asset is a platform change (with its licence).
- Nothing the agent sees may reveal the solution: no designs, no reference code, no hidden values, in the workspace
  or in what the robot reports.
- Nothing public may reveal it either: no `solution/`, `controls/` or episode records in the task folder or anywhere
  in the pull request (`robodiy lint` refuses them), and the card does not describe the reference's steps.
- Your task is licensed under its `[metadata] license` (CC-BY-4.0 unless you choose otherwise); the code you add is
  Apache-2.0 like the repository.

## Credit

The authors in `task.toml` are credited on the website with the task. Contributors with enough accepted tasks are
listed as authors of RoboDIY Exam.
