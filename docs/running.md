# Running RoboDIY Exam

Set up once (README): the GPU driver with its graphics libraries, Docker with the NVIDIA Container Toolkit, Harbor
0.28.0, `pip install -e .`, `robodiy platform build`. A trial needs one GPU; run one trial at a time per GPU
(`robodiy run` does; the configurations say `n_concurrent_trials: 1`).

## The official models

The official models run in fixed harnesses (`configs/official/`): GPT-6.2 Astra, GPT-6 Astra and GPT-6 Luna in Codex
CLI 0.174.0, and Claude Opus 5.5 and Claude Sonnet 5.5 in Claude Code 2.1.337, all at high reasoning effort.
`robodiy run` uses these harnesses for any model of the two providers; you only bring your account.

```bash
codex login                                   # once, with a ChatGPT account (or export OPENAI_API_KEY=...)
robodiy run -m openai/gpt-6.2-astra           # every task in tasks/, both modes
claude setup-token                            # once; then export CLAUDE_CODE_OAUTH_TOKEN=... (or ANTHROPIC_API_KEY=...)
robodiy run -m anthropic/claude-opus-5-5
robodiy run tasks/<name>-standard -m anthropic/claude-sonnet-5-5   # one task, one mode
```

`robodiy run` is `harbor run` with the pinned harness, its version and the effort filled in, and your credentials
passed on (a Codex login in `~/.codex/auth.json`, `OPENAI_API_KEY`, `CLAUDE_CODE_OAUTH_TOKEN` or `ANTHROPIC_API_KEY`).
`harbor run -c configs/official/<config>.yaml` runs one official configuration directly.

## Gemini models

```bash
export GEMINI_API_KEY=...                     # a key with billing: https://aistudio.google.com/app/api-keys
robodiy run tasks/<name>-standard -m gemini/gemini-4-carbon        # or gemini-4-neon, gemini-helium, gemini-robotics-er-2-preview
```

They run in Antigravity CLI 1.6.2 at high reasoning effort (`configs/gemini/`), through
[agents/antigravity_agent.py](../agents/antigravity_agent.py). It adds two settings to Harbor's own `antigravity-cli` agent:
the CLI's web search is off, as it is for Codex and Claude Code (it runs on Google's servers, so the tasks' network allowlist
does not stop it), and the CLI knows the context window of Gemini Robotics-ER 2 (131,072 tokens) and summarizes in time.
`robodiy run` also lets the agent's container reach Google's API, which the tasks' allowlist does not name. An Antigravity
login does not work here: it needs a browser. Harbor's `cost_usd` can be wrong for these models; count tokens instead.

## Open models

```bash
export AWS_BEARER_TOKEN_BEDROCK=...           # an Amazon Bedrock API key for us-west-2
robodiy run tasks/<name>-standard -m bedrock/global.moonshotai.kimi-k3.1
robodiy run tasks/<name>-standard -m bedrock/mistral.mistral-large-3-675b-instruct
robodiy run tasks/<name>-standard -m bedrock/qwen.qwen3-vl-235b-a22b
```

Kimi K3.1, Mistral Large 3 and Qwen3-VL-235B run on Amazon Bedrock, all three in Kimi Code 2.10.2 (`configs/open/`), through
[agents/kimi_code_agent.py](../agents/kimi_code_agent.py). Kimi K3.1 runs at high reasoning effort and keeps its reasoning from
step to step; the two others do not reason. The CLI's web search and web fetch are off, as they are for the other models. The
agent's container gets the Bedrock key and nothing else of the AWS account.

## What one trial does

One trial of a task: Harbor builds the agent's container and the task's robot service (`sim`, on the GPU), runs the
agent until it finishes or its time is up, then the robot service ends the episode and writes its record, which the
task's verifier judges. `jobs/<job>/<trial>/` holds the agent's logs (`agent/`), what it left in `/app/output/`
(`artifacts/`) and the grade (`verifier/reward.json`, `verifier/result.json` with every predicate and stage, and the
episode's `replay.mp4`).

`robodiy report <job dir>...` prints the table: success rate (mean `reward`) per mode, stage progress, infrastructure
errors and tokens. A run over the token caps (50M input or 1M output tokens) counts as 0.

The video is rendered after the episode by replaying its requests, which takes a while (on an A10 about 16 minutes
for the reference video of a 4-minute episode; a run's video is rendered more coarsely, in about a sixth of that);
`ROBODIY_VIDEO=0 harbor run ...` skips it. The replay is checked against the live episode
(`video.json`: `replay_matches_live`); the verdict never depends on it.

## Your own model, harness or method

Anything Harbor can run is a valid entrant, as long as it works through the task's container like any agent:

| You bring | Command |
|---|---|
| a GPT, Claude or Gemini model, or one of the three open models | `robodiy run -m openai/<model>`, `-m anthropic/<model>`, `-m gemini/<model>` or `-m bedrock/<model>` (the pinned Codex, Claude Code, Antigravity CLI or Kimi Code; `--version`, `--effort` to change them) |
| another model | `robodiy run -m <provider>/<model> --harness terminus-2` (Terminus-2 calls any model LiteLLM can) |
| a harness or method | a Harbor agent class: `robodiy run -m <model> --harness my_package.my_agent:MyAgent`; [agents/example_agent.py](../agents/example_agent.py) is a small one |
| one task | `robodiy run tasks/<name>-standard -m ...` |

Keep the task folders, the platform version and the time limits as released. Your agent may use the robot, the
printer check and anything in `/app/output/`; it may not reach the tests or the simulator in any other way. Run the
standard folders (`-p tasks/<name>-standard`) and the privileged ones separately: they are scored separately.

## Submitting a result

Open a [result submission](https://github.com/RoboDIY-Exam/RoboDIY-Exam/issues/new?template=result-submission.yml) with the
agent, model, versions and settings, a configuration we can run ourselves, and your job folders (zip `jobs/<job>/`).
We run the configuration ourselves for the leaderboard; results we have not run are listed as such.

## Running a program without an agent

`robodiy grade tasks/<name>-standard path/to/program.py --designs path/to/designs` runs a program `run(api)` in one
episode of the task (privileged mode, public seed; `--standard` for the standard mode, `--seeds 21,22,23` for one episode per
seed, `--video` to render it), through Harbor with the program agent (`agents/program_agent.py`).

## Troubleshooting

- `vkCreateInstance failed` / `ERROR_INCOMPATIBLE_DRIVER`: the host driver lacks its graphics libraries (a headless
  package). Install the matching `libnvidia-gl-<version>` and regenerate the CDI spec
  (`sudo nvidia-ctk cdi generate --output=/var/run/cdi/nvidia.yaml`).
- The first episode on a machine is slow: Isaac Sim compiles its shaders into the `robodiy_isaac51_*_cache` volumes.
- An infrastructure error (`infra_error` 1): see `verifier/test-stdout.txt` and the robot service's log
  (`kit/kit.log` in the record); rerun the trial.
- A trial that ends without a reward was stopped by the machine, not by the agent; run it again. Two causes on a busy machine:
  `The execution phase network policy differs from a broader setup ...` (Docker took more than 30 s to answer Harbor's check at the
  start of the trial), and `all predefined address pools have been fully subnetted` (Docker's default settings allow about 30 networks
  at a time, and every trial uses one or two: run fewer trials at once, or remove the networks that broken-off trials left behind with
  `docker network prune`).
