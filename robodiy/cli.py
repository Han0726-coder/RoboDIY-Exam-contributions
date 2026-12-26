"""The `robodiy` command: everything a contributor or a maintainer of RoboDIY Exam runs.

  robodiy new tasks/<name>-standard --setting S [--title T]  start a task from the template (and its private part,
                                                             private/<name>/: the reference, the controls)
  robodiy sync <task>                                        regenerate the derived files and the privileged twin
  robodiy lint [<task>...]                                   static checks (no simulator)
  robodiy grade <task> <program.py> [--designs D] [--seeds 21,23,...] [--standard] [--video]
                                                             run a program run(api) in an episode (public seed, or each seed)
  robodiy check <task>                                       the gate: lint, reference solution, nop, controls; writes
                                                             gate/report.json and the private gate/trials/
  robodiy pack <task> [--pr N]                               the private part in one zip, to email to the maintainers
  robodiy eval <task> [--only S] [--modes M] [--rerun]       test the official models on the task (both modes,
                                                             your accounts; required to contribute); writes gate/models/
  robodiy review <task>                                      check the evidence with the unpacked private part
                                                             (maintainers; no simulator)
  robodiy hidden <task> --overlay <dir> [--seeds F]          the reference on the hidden scene (maintainers); with
                 [--no-reference]                            --no-reference only the hidden scene's copies (evaluators)
  robodiy record <task>                                      the reference solution's video + poster (media/)
  robodiy media upload <task>                                put media/ (the reference's video and poster, the models'
                                                             videos and logs) on the media dataset: a pull request on Hugging Face
  robodiy run [<tasks>] -m <provider/model> [--harness H]    run a model (Codex 0.174.0 for openai/*, Claude Code 2.1.337
                                                             for anthropic/*, Antigravity CLI 1.6.2 for gemini/*, Kimi
                                                             Code 2.10.2 for bedrock/*, effort high, unless you choose
                                                             otherwise)
  robodiy index                                              tasks/README.md: the tasks and their contributors (maintainers)
  robodiy report <job dir>... [--json F]                     results table from Harbor job folders
  robodiy platform build [isaac51|agent]                     build the platform images
  robodiy platform data behavior <dir>                       the BEHAVIOR-1K dataset (OmniGibson tasks; once per host)
  robodiy platform compat <task>                             maintainers: re-run a task of an earlier version's reference here
  robodiy platform alias                                     maintainers: tag the images with the compatible versions
"""
import argparse
import sys
from pathlib import Path

from .task import SETTINGS, Task, find_tasks


def main(argv=None):
    ap = argparse.ArgumentParser(prog="robodiy", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("new"); p.add_argument("path"); p.add_argument("--title")
    p.add_argument("--setting", required=True, choices=SETTINGS)
    p = sp.add_parser("sync"); p.add_argument("tasks", nargs="+")
    p = sp.add_parser("lint"); p.add_argument("tasks", nargs="*")
    p = sp.add_parser("grade"); p.add_argument("task"); p.add_argument("program"); p.add_argument("--designs")
    p.add_argument("--seeds", help="comma-separated seeds: one episode each"); p.add_argument("--standard", action="store_true", help="the standard mode (default: privileged)")
    p.add_argument("--video", action="store_true")
    p = sp.add_parser("check"); p.add_argument("task"); p.add_argument("--jobs-dir")
    p = sp.add_parser("pack"); p.add_argument("task"); p.add_argument("--pr", help="the number of the task's pull request")
    p = sp.add_parser("eval"); p.add_argument("task")
    p.add_argument("--only", help="comma-separated parts of configuration names (default: every configs/official/*.yaml)")
    p.add_argument("--modes", default="standard,privileged"); p.add_argument("--rerun", action="store_true")
    p.add_argument("--jobs-dir")
    p = sp.add_parser("review"); p.add_argument("task")
    p = sp.add_parser("hidden"); p.add_argument("task"); p.add_argument("--overlay", required=True)
    p.add_argument("--redraw", action="store_true", help="draw a new hidden seed (only after the scene itself changed)")
    p.add_argument("--seeds", help="the hidden seeds file (seeds.json of the maintainers' private RoboDIY-hidden checkout)")
    p.add_argument("--no-reference", action="store_true",
                   help="only write the hidden scene's copies of the task (to run the models there); do not run the reference")
    p = sp.add_parser("record"); p.add_argument("task")
    p = sp.add_parser("media"); p.add_argument("action", choices=["upload"]); p.add_argument("task")
    p.add_argument("--dataset", default=None, help="the media dataset (default: RoboDIY-Exam/RoboDIY-Exam-media)")
    p = sp.add_parser("run"); p.add_argument("path", nargs="?", default="tasks"); p.add_argument("-m", "--model", required=True)
    p.add_argument("--harness", help="a Harbor agent or module:Class (default: codex for openai/*, claude-code for anthropic/*, antigravity-cli for gemini/*, kimi-code for bedrock/*)")
    p.add_argument("--version", help="the harness version (default: the pinned one)"); p.add_argument("--effort", default="high")
    p.add_argument("--jobs-dir"); p.add_argument("--job-name")
    p.add_argument("--concurrent", type=int, default=1, help="trials at a time: one per GPU (default 1)")
    p = sp.add_parser("index")
    p = sp.add_parser("report"); p.add_argument("jobs", nargs="+"); p.add_argument("--json")
    p = sp.add_parser("platform"); p.add_argument("action", choices=["build", "data", "compat", "alias"]); p.add_argument("which", nargs="*")
    p.add_argument("--no-cache", action="store_true")
    a = ap.parse_args(argv)

    if a.cmd == "new":
        from .sync import new_task
        new_task(a.path, a.setting, a.title)
    elif a.cmd == "sync":
        from .sync import sync_task
        for t in a.tasks:
            sync_task(Task(t))
    elif a.cmd == "lint":
        from .lint import lint
        tasks = [Task(t) for t in a.tasks] if a.tasks else find_tasks(twins=False)
        bad = 0
        for t in tasks:
            probs = lint(t)
            print(f"{'ok  ' if not probs else 'FAIL'} {t.dir.name}")
            for pr in probs:
                print(f"     - {pr}")
            bad += bool(probs)
        sys.exit(1 if bad else 0)
    elif a.cmd == "grade":
        from .run import grade_cmd
        rows = grade_cmd(Task(a.task), a.program, a.designs, a.seeds, "standard" if a.standard else "privileged", a.video)
        sys.exit(0 if rows and all(r["reward"] is not None for r in rows) else 1)
    elif a.cmd == "check":
        from .run import check
        r = check(Task(a.task), a.jobs_dir)
        sys.exit(0 if r.get("ok") else 1)
    elif a.cmd == "pack":
        from .pack import pack
        pack(Task(a.task), a.pr)
    elif a.cmd == "eval":
        from .models import eval_cmd
        ok = eval_cmd(Task(a.task), [x for x in (a.only or "").split(",") if x], tuple(a.modes.split(",")),
                      a.rerun, a.jobs_dir)
        sys.exit(0 if ok else 1)
    elif a.cmd == "run":
        from .models import run_cmd
        run_cmd(a.path, a.model, a.harness, a.version, a.effort, a.jobs_dir, a.job_name, a.concurrent)
    elif a.cmd == "review":
        from .evidence import review
        probs, lines = review(Task(a.task))
        print("\n".join(lines))
        for pr in probs:
            print(f"  - {pr}")
        print("evidence: " + ("ok" if not probs else f"{len(probs)} problem(s)"))
        sys.exit(1 if probs else 0)
    elif a.cmd == "hidden":
        from .run import hidden_cmd
        sys.exit(0 if hidden_cmd(Task(a.task), a.overlay, a.redraw, a.seeds, run_reference=not a.no_reference) else 1)
    elif a.cmd == "record":
        from .run import record_cmd
        record_cmd(Task(a.task))
    elif a.cmd == "media":
        from .media import DATASET, upload_task_media
        upload_task_media(Task(a.task), a.dataset or DATASET)
    elif a.cmd == "index":
        from .index import index_cmd
        index_cmd()
    elif a.cmd == "report":
        from .report import table
        print(table(a.jobs, a.json))
    elif a.cmd == "platform":
        from . import run as _run
        if a.action == "build":
            _run.platform_build(tuple(a.which) or ("isaac51", "agent"), a.no_cache)
        elif a.action == "data":
            if len(a.which) != 2 or a.which[0] != "behavior":
                raise SystemExit("usage: robodiy platform data behavior <dir>")
            _run.platform_data(a.which[1])
        elif a.action == "compat":
            ok = all(_run.compat(Task(t)) for t in a.which)
            raise SystemExit(0 if ok else 1)
        else:
            _run.platform_alias()


if __name__ == "__main__":
    main()
