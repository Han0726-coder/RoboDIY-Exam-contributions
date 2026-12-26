"""`robodiy report`: one results table from Harbor job folders (official runs, submissions), one row per agent, model
and mode.

Per trial it reads verifier/reward.json (the verifier's numbers) and result.json (Harbor's record: the agent, the
model, tokens, cost, timing, errors). A trial without a reward file, or with infra_error, is an infrastructure error
and is listed, not scored. A run over the protocol's token caps scores 0 (docs/protocol.md)."""
import json
from collections import defaultdict
from pathlib import Path

TOKEN_CAPS = {"input_tokens": 50_000_000, "output_tokens": 1_000_000}      # protocol robodiy/0.2, per agent run


def _get(d, *path, default=None):
    for p in path:
        if not isinstance(d, dict):
            return default
        d = d.get(p)
    return d if d is not None else default


def trials(job_dirs):
    for jd in job_dirs:
        for t in sorted(Path(jd).iterdir()):
            if not (t / "config.json").exists() and not (t / "result.json").exists():
                continue                                       # not a trial
            try:
                res = json.loads((t / "result.json").read_text())
            except (OSError, ValueError):                      # broken off by the machine: listed as an infrastructure error
                res = {"config": json.loads((t / "config.json").read_text()), "exception_info": {"exception_type": "NoResult"}} if (t / "config.json").exists() else {}
            rw_p = t / "verifier" / "reward.json"
            rw = json.loads(rw_p.read_text()) if rw_p.exists() else None
            mode = ({1: "privileged", 0: "standard"}.get((rw or {}).get("privileged"))
                    or next((m for m in ("standard", "privileged") if t.name.split("__")[0].endswith(m)), "?"))
            if rw and rw.get("infra_error"):
                rw = None
            agent = _get(res, "agent_info", "name") or _get(res, "config", "agent", "name") or "?"
            model = _get(res, "agent_info", "model_info", "name") or _get(res, "config", "agent", "model_name") or "-"
            ctx = _get(res, "agent_result") or {}
            row = {
                "job": Path(jd).name, "trial": t.name, "folder": str(t), "task": _get(res, "task_name") or t.name.rsplit("__", 1)[0],
                "agent": agent, "model": model, "mode": mode, "reward": rw,
                "input_tokens": ctx.get("n_input_tokens"), "output_tokens": ctx.get("n_output_tokens"),
                "cost_usd": ctx.get("cost_usd"),
                "error": _get(res, "exception_info", "exception_type"),
            }
            over = [k for k, cap in TOKEN_CAPS.items() if (row[k] or 0) > cap]
            if over and rw is not None:
                row["over_budget"] = over
                row["reward"] = dict(rw, reward=0.0, stage_progress=0.0)
            yield row


def table(job_dirs, out_json=None):
    rows = list(trials(job_dirs))
    by = defaultdict(list)
    for r in rows:
        by[(r["agent"], r["model"], r["mode"])].append(r)
    lines = ["| agent | model | mode | tasks | success rate | stage progress | infra errors | over budget | input tokens | output tokens |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    summary = []
    for (agent, model, mode), rs in sorted(by.items()):
        scored = [r for r in rs if r["reward"]]
        n = len(scored) or 1
        mean = lambda k: sum(float(r["reward"].get(k, 0)) for r in scored) / n
        s = {"agent": agent, "model": model, "mode": mode, "tasks": len(scored), "success_rate": round(mean("reward"), 4),
             "stage_progress": round(mean("stage_progress"), 4),
             "infra_errors": len(rs) - len(scored), "over_budget": sum(1 for r in rs if r.get("over_budget")),
             "input_tokens": sum(r["input_tokens"] or 0 for r in rs), "output_tokens": sum(r["output_tokens"] or 0 for r in rs)}
        summary.append(s)
        lines.append(f"| {agent} | {model} | {mode} | {s['tasks']} | {100 * s['success_rate']:.0f}% | "
                     f"{100 * s['stage_progress']:.0f}% | {s['infra_errors']} | {s['over_budget']} | {s['input_tokens']:,} | {s['output_tokens']:,} |")
    from .old_runs import touched
    old = []
    for r in rows:
        r["touched_by_old_faults"] = touched(r["folder"])
        if r["touched_by_old_faults"]:
            old.append(f"  {r['job']}/{r['trial']}: " + "; ".join(r["touched_by_old_faults"]))
    if old:
        lines += ["", "Made before platform 0.5.0, and a fault of the simulator touched them (docs/platform-0.5.0.md): repeat these runs."] + old
    if out_json:
        Path(out_json).write_text(json.dumps({"summary": summary, "trials": rows}, indent=1, default=str))
    return "\n".join(lines)
