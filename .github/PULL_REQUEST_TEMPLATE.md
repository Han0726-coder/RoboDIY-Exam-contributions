<!-- A task pull request adds or fixes one or more tasks under tasks/ (each: <name>-standard/ with its
gate/report.json, and <name>-privileged/). It never contains a reference solution, controls or episode records: those
are the task's private part, which you email to the maintainers (`robodiy pack`). Platform changes (platform/, robodiy/,
templates/, configs/, docs/) go in a separate pull request, after an issue. -->

**Tasks:** `tasks/<name>-standard/` (and its derived `tasks/<name>-privileged/`); list each task of this pull request

## The gate

<!-- For each task, paste what `robodiy review tasks/<name>-standard` prints after your commit: the gate's episodes
and "evidence: ok" at the end, with the ten runs of the official models (`robodiy eval`, required). The maintainers run
the same command with your package unpacked. -->

## Difficulty check

<!-- GPT-6 Astra in the standard mode, five runs on the public scene (CONTRIBUTING step 6): paste the five lines of
`robodiy report jobs/quick/*`. At most two of the five may succeed. -->

## Media

<!-- The link `robodiy media upload tasks/<name>-standard` printed: the pull request on the media dataset with
media/oracle.mp4 and media/poster.jpg (they are not in git). -->

## The private part

<!-- The date you emailed private/<name>-reference.zip (`robodiy pack tasks/<name>-standard --pr <this number>`) to
yunbeizhang.ml@gmail.com, subject "<name> PR #<this number>". Do not attach it here. -->

Sent on: <date>

## Checklist

- [ ] The stock gripper fails for the reason in card.md (the control stock_only.py scores 0).
- [ ] The reference solution succeeds on the public scene twice, ending in the same state, and on at least 6 of 10
      more seeds of mine (succeeded on __ of 10).
- [ ] instruction.md states the success conditions with the same numbers as tests/verify.py, and does not name the tool.
- [ ] instruction.md is written for the standard mode (no coordinates or measured sizes of the objects).
- [ ] Nothing the agent sees (workspace, observe(), privileged_observation) reveals the solution or a hidden value.
- [ ] Nothing in this pull request reveals the solution: no solution/, controls/ or episode records, and card.md does
      not describe the reference's steps (`robodiy lint` passes).
- [ ] The scene uses only assets in the platform image; every modelled mechanism is declared.
- [ ] GPT-6 Astra succeeded at most twice in five standard runs on the public scene (the difficulty check above).
- [ ] I ran the five official models in both modes on the public scene (`robodiy eval`) and committed `gate/models/`.
- [ ] I emailed the package of this gate (`robodiy pack`) and kept no copy of it in a public place.
- [ ] I agree to license the task under its [metadata] license.
