<h1 align="center">RoboDIY Exam</h1>

<p align="center"><b>Benchmarking AI agents that design, 3D-print and use their own robot tools</b></p>

<p align="center">
  <a href="https://robodiy-exam.github.io"><img alt="Website" src="https://img.shields.io/badge/Website-robodiy--exam.github.io-84c225"></a>
  <img alt="Paper" src="https://img.shields.io/badge/Paper-coming%20soon-lightgrey">
  <a href="https://huggingface.co/datasets/RoboDIY-Exam/RoboDIY-Exam-media"><img alt="Videos" src="https://img.shields.io/badge/%F0%9F%A4%97%20Videos-RoboDIY--Exam--media-yellow"></a>
  <a href="LICENSE"><img alt="License" src="https://img.shields.io/badge/Code-Apache--2.0-blue"></a>
  <a href="https://robodiy-exam.github.io/contribute.html"><img alt="Contribute a task" src="https://img.shields.io/badge/Contribute-a%20task-84c225"></a>
</p>

<h3 align="center">Yunbei Zhang, Zijian Jin, Xilun Zhang, Janet Wang, Daoan Zhang, Xiatao Sun, Yiyou Sun, Marco Pavone</h3>

<p align="center"><i>Stanford&emsp;UC Berkeley&emsp;Yale&emsp;NYU&emsp;Tulane</i></p>

<p align="center"><b><a href="https://robodiy-exam.github.io/contribute.html">Contribute a task</a></b>: the contributor guide walks you from an idea to a merged task.</p>

## About

Robots ship with a two-finger gripper, and many everyday jobs defeat it: a part sits flush in a pocket, a gap is
narrower than the fingers, or the force the job needs would damage the part where the fingers hold it. A person in
that spot designs a fixture and prints it. RoboDIY Exam asks whether an AI agent can do the same.

In every task, the stock gripper fails for a physical reason. The agent has to find out why, design a tool from scratch
(shape, dimensions and material are all its own), have it 3D-printed at the robot's tool station, mount it, and finish
the job. It does all of this by operating a simulated Franka arm (Isaac Sim 5.1) in one live episode: no tool menu, no
resets, and nothing in the instruction says what to build. The properties that matter, such as a press-in force or a
seat depth, change from scene to scene and can only be found by touch. A program checks the recorded episode; there is
no learned judge.

## How an episode works

- The agent works in its own container with the instruction, the robot API, a printer guide and two commands:
  `./robot <request>` talks to the robot of its episode, and `./print_check.sh designs/<name>` checks a design with
  the printer for free. The simulation advances only while a request runs, so the agent can think as long as it likes.
- Every task comes in two modes with the same scene and success conditions. **Standard**: the agent senses the world
  like a robot does (cameras, depth images, wrist force/torque, touch). **Privileged**: it also gets the exact poses and
  sizes of the objects. In both, what the instruction says is hidden is never reported.
- When the agent finishes or its time is up (90 minutes; 120 in the long tasks), the robot service writes the episode's
  record, and the task's verifier judges it in a separate container with no network. The score is 1 if every success
  condition holds; the fraction of the task's stages done is reported next to it.

The full rules are in [docs/protocol.md](docs/protocol.md).

## Tasks

89 tasks in kitchens, homes, workshops, labs, electronics and hospitals: [the list](tasks/README.md),
[the videos](https://robodiy-exam.github.io/#catalog). 46 of them need one printed tool, 18 need two to four, and
25 long ones need five to eight. Servicing a control panel, for example, takes a driver bit, a vacuum cup, a fuse
puller, a cell pick, a stylus, slim fingers and a long pin.

## Results

These numbers were measured on platform 0.4, on the 38 tasks that all five official agents had finished then (high reasoning effort,
one run per task and mode). Platform 0.5.0 corrects faults of the simulator and of some tasks ([what changed](docs/platform-0.5.0.md)); the runs that
this touches are being repeated, and the table will follow:

| Agent | Standard | Privileged |
|---|---|---|
| Codex + GPT-6.2 Astra | 53% | 79% |
| Claude Code + Opus 5.5 | 42% | 53% |
| Codex + GPT-6 Astra | 37% | 71% |
| Claude Code + Sonnet 5.5 | 21% | 37% |
| Codex + GPT-6 Luna | 5% | 21% |

The standard mode is the headline number. The privileged mode, which also gives the agent every object's exact pose and
size, shows how much of the difficulty is perception: over all five agents, success rises from 32% to 52%.

The long tasks, with five to eight printed tools each, are not in the table yet, because not all agents have run them. Of the
first ten, GPT-6.2 Astra solved 5, Opus 5.5 solved 3 and Sonnet 5.5 solved none in the standard mode.

The evaluation continues, so the numbers will change. Our tasks are graded on hidden scenes, contributed tasks on their public
scene. Tasks are chosen to be hard for the two GPT Astra models, which lowers their numbers against the other agents.

## Requirements

- Linux with an NVIDIA RTX-class GPU (with RT cores, 24 GB of memory or more) and the driver's graphics libraries.
  Isaac Sim renders with Vulkan, so a headless or compute-only driver is not enough (on Ubuntu, install
  `libnvidia-gl-<version>`).
- Docker with the NVIDIA Container Toolkit, and about 80 GB of free disk (and 40 GB more for the tasks in BEHAVIOR-1K
  houses: `robodiy platform data behavior <dir>` downloads that dataset once, then `export ROBODIY_BEHAVIOR_DATA=<dir>`).
- Python 3.11 or newer, [uv](https://docs.astral.sh/uv/), and [Harbor](https://github.com/laude-institute/harbor) 0.28.0 (installed below).
- To run models: for GPT models, a ChatGPT login or an OpenAI API key; for Claude models, a Claude subscription token
  (`claude setup-token`) or an Anthropic API key; for Gemini models, a Gemini API key with billing; for the open models,
  an Amazon Bedrock API key.

## Installation

```bash
git clone https://github.com/RoboDIY-Exam/RoboDIY-Exam && cd RoboDIY-Exam
pip install -e .                                  # the robodiy command
uv tool install --python 3.12 harbor==0.28.0      # Harbor runs every episode
robodiy platform build                            # builds the simulator and agent images on your machine
robodiy lint                                      # checks every task, no GPU needed
```

Both images are built on your machine from this repository: the base images are pinned by digest (Isaac Sim 5.1 for
the simulator, Ubuntu 24.04 for the agent), and the simulator, the agent harnesses and the Python packages have fixed
versions, so everyone runs the same environment. Building the simulator image accepts the license of its base image
([platform/images/isaac51](platform/images/isaac51/Dockerfile)). The first build downloads about 45 GB. It also
creates the Docker volume `robodiy_isaac51_sim_cache`, where the simulator keeps its shader caches and printed tools
between episodes.

## Evaluate a model or an agent

The official models run in fixed harnesses: GPT-6.2 Astra, GPT-6 Astra and GPT-6 Luna in Codex CLI 0.174.0, and
Claude Opus 5.5 and Claude Sonnet 5.5 in Claude Code 2.1.337, all at high reasoning effort
([`configs/official/`](configs/official/)). `robodiy run` uses the same harnesses for any model of those providers, so
all you bring is your account:

```bash
codex login                                       # once, with your ChatGPT account (or export OPENAI_API_KEY=...)
robodiy run -m openai/gpt-6.2-astra               # every task, both modes, in Codex CLI 0.174.0 at high effort

claude setup-token                                # once; then export CLAUDE_CODE_OAUTH_TOKEN=... (or ANTHROPIC_API_KEY=...)
robodiy run -m anthropic/claude-opus-5-5          # in Claude Code 2.1.337 at high effort

robodiy run tasks/<name>-standard -m openai/gpt-6-luna             # one task, one mode
```

Gemini models run in Antigravity CLI 1.6.2, also at high effort ([`configs/gemini/`](configs/gemini/)):
`export GEMINI_API_KEY=...`, then `robodiy run -m gemini/gemini-4-carbon`. Kimi K3.1, Mistral Large 3 and Qwen3-VL-235B
run in Kimi Code 2.10.2 on Amazon Bedrock ([`configs/open/`](configs/open/)): `export AWS_BEARER_TOKEN_BEDROCK=...`, then
`robodiy run -m bedrock/global.moonshotai.kimi-k3.1`.

`--version` and `--effort` change the harness's settings, and `--harness` picks another one: any Harbor agent
(`--harness terminus-2 -m <provider>/<model>` works with any model LiteLLM can call), or your own harness or method as a
Harbor agent class ([agents/example_agent.py](agents/example_agent.py) is a small one to start from):

```bash
robodiy run -m openai/gpt-6.2-astra --harness agents.example_agent:ExampleAgent
```

Each trial leaves its results in `jobs/<job>/<trial>/`: the agent's logs, the verdict (`verifier/reward.json`, and
`verifier/result.json` with every success condition and stage) and a video of the episode (`verifier/replay.mp4`).
`robodiy run` ends with a results table per model and mode; `robodiy report jobs/<job>` prints it again. Underneath
is plain Harbor, so `harbor run -c configs/official/<config>.yaml` works too.

A result counts only with the released task folders, platform version and time limits. To get your agent on the
leaderboard, open a [result submission](https://github.com/RoboDIY-Exam/RoboDIY-Exam/issues/new?template=result-submission.yml)
with a configuration we can run, and we run it ourselves. More options are in [docs/running.md](docs/running.md).

## Contribute a task

Have a job a robot could only do with a tool it builds itself? We would like to hear it. A good task fails with the
stock gripper for a reason a person would recognise, and a printed tool makes it possible. The
**[contributor guide](https://robodiy-exam.github.io/contribute.html)** has every step in detail; in brief:

1. **Pick a job** the stock gripper cannot do, for a physical reason. You build it as your task and open a pull
   request when it is done.
2. **Build it.** `robodiy new tasks/<name>-standard --setting <setting>` starts the folder from the template (the
   scene, the instruction, the verifier) and its private part, `private/<name>/` (the reference solution and the
   controls that must fail; it never goes on GitHub). The name is four or
   five words joined by dashes that say what is done (`repair-the-failed-server-node`); the setting is where it happens
   (kitchen, home, industrial, lab, hospital, electronics, or other).
3. **Check it.** `robodiy grade` runs your reference solution in an episode. `robodiy check` is the gate: the
   reference succeeds twice, while doing nothing, the stock gripper alone and your other controls (a wrong tool, say)
   all fail. It saves its summary in `gate/report.json` and the episodes' records in the private part. Run the
   reference on 10 more seeds too (`--seeds`): it must succeed on at least 6 of them.
4. **Check the difficulty and run the official models.** First run GPT-6 Astra five times in the standard mode on
   your scene (`robodiy run`): it may succeed at most twice, or the task is too easy. Then `robodiy eval` runs each of
   the five official models on your task's public scene, once in each mode, with your own accounts (the same login or
   keys as above). These ten runs are required: they are your task's results.
5. **Check it, open a pull request and send the private part.** Commit the task, run `robodiy review`, upload the
   video with `robodiy media upload`, open the pull request with the task folders, then email the zip that
   `robodiy pack` makes to yunbeizhang.ml@gmail.com (subject `<name> PR #<number>`).

```bash
T=tasks/book-from-packed-shelf-standard; P=private/book-from-packed-shelf
robodiy new $T --setting home --title "Book from a packed shelf"
robodiy grade $T $P/solution/program.py --designs $P/solution/designs
robodiy record $T          # the reference solution's video
robodiy check $T           # the gate: gate/report.json, and the episodes' records in $P
robodiy eval $T            # required: the five official models, each once in both modes
git add tasks/ && git commit -m "Add task: Book from a packed shelf"
robodiy review $T          # what the maintainers will see: must end with "evidence: ok"
robodiy media upload $T    # the video, to the media dataset
robodiy pack $T --pr <n>   # after opening the pull request: the private part, to email to the maintainers
```

You hand in the task folder with the gate's summary (`gate/report.json`) and the video; the reference, the controls
and the gate's episode records go to the maintainers by email, never to GitHub (the tasks are an exam: a public
solution would leak the answer). `robodiy review` checks all of it the way we do: when it ends with `evidence: ok` and lists
the ten model runs, your side is done. We then run the same command with your package, read the task, watch the video and run
your reference solution once ourselves on your scene. If it succeeds, the task is merged and joins the leaderboard.
The [contributor guide](https://robodiy-exam.github.io/contribute.html) (the same text as [CONTRIBUTING.md](CONTRIBUTING.md)) walks through every step,
and a coding agent can help with [skills/robodiy-contribute](skills/robodiy-contribute/SKILL.md).
[tasks/README.md](tasks/README.md) lists every task and how many each contributor has authored.

## Documentation

- [docs/protocol.md](docs/protocol.md): what an official result means, what the agent sees, how an episode is graded
- [docs/running.md](docs/running.md): running models and agents, budgets, troubleshooting
- [docs/task-format.md](docs/task-format.md): every file of a task
- [docs/scene-api.md](docs/scene-api.md): writing a scene
- [docs/review.md](docs/review.md): how the maintainers review a task
- [docs/evaluation.md](docs/evaluation.md): what a valid task proves, and how a run is scored
- [docs/platform-0.5.0.md](docs/platform-0.5.0.md): what platform 0.5.0 changes, and what to do with a task in progress

## License

The code is released under the [Apache License 2.0](LICENSE). Each task names its own license in its `task.toml`
(CC-BY-4.0 by default). Isaac Sim and the other third-party assets are downloaded by your own build under their
creators' licenses ([platform/assets](platform/assets/)); this repository does not redistribute them.

## Citation

```bibtex
@misc{robodiy2026,
  title  = {Do It Yourself: Benchmarking AI Agents That Design, Print and Use Their Own Robot Tools},
  author = {Zhang, Yunbei and Jin, Zijian and Zhang, Xilun and Wang, Janet and
            Zhang, Daoan and Sun, Xiatao and Sun, Yiyou and Pavone, Marco},
  year   = {2026}
}
```
