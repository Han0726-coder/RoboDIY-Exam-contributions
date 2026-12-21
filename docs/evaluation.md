# Evaluation

What a task has to prove before it is accepted, and how a run of an agent is scored. Items marked **TODO** are defined
here but not implemented in `robodiy` yet.

## 1. A valid task (the gate)

A task is accepted only with evidence that it can be solved with the tools it intends, and only with them:

| Check | Requirement |
|---|---|
| Reference solution | succeeds on the public scene twice, ending in the same state; on 10 more seeds of the contributor's, at least 6 succeed |
| Second machine | the maintainers run the reference on the public scene on a machine with another CPU than the gate's: it succeeds there too |
| Hidden scene | the maintainers draw the hidden seed and the reference succeeds there too (`robodiy hidden`); for a contributed task, for information only for now |
| `nop` | doing nothing fails |
| `stock_only` | the stock fingers fail, for the reason card.md gives |
| `wrong_tool` | a plausible wrong tool fails |

The reference solution is judged end to end, by the same verifier as the agents. If it fails because the execution is
too delicate (a grip that only works in a narrow force window, a contact the simulator resolves erratically), the task
is changed to give a correct tool a reasonable margin; the bar is not lowered. A task whose correct tool works only by
luck would score the simulator, not the agent.

The physics runs on the CPU. On one machine an episode repeats exactly; on a machine with another CPU the same program
ends a little differently, usually by well under a millimetre but now and then enough to tip a part or miss a thread.
The largest differences come from the arm's inverse kinematics jumping to another arm configuration on one machine and
not on the other, which jerks the hand by several millimetres (`IK_SMOOTH = True` in the scene prevents most of them).
So the reference is a closed loop, as an agent's program has to be: after every step that can go wrong (a grasp, a
placement, a part that has to catch or seat) it reads the result from the robot's observation and retries or corrects
before it goes on. A reference that only replays fixed motions passes on the contributor's machine and fails on ours;
such a task is sent back.

Before the official runs on a machine, the maintainers run the hidden reference there (`robodiy hidden`, which reuses
the drawn seed): it must succeed, or the task is not run on that machine until it is fixed. The results record the
machine (CPU, GPU, driver) each run came from.

The reference solution is private, and so are the controls (a wrong-tool control is usually the reference with
another tool) and the records of the gate's episodes. A contributor keeps them in the task's private part
(`private/<name>/`, git-ignored), opens the pull request with the task and the gate's summary (`gate/report.json`) and
emails the private part packed by `robodiy pack` to the maintainers, who keep it in their private store (`RoboDIY-hidden`,
`references/<name>/`). The public repository holds the task, the gate's summary and the reference video. `robodiy check`,
`record`, `hidden` and `platform compat` read the reference from the private part ([task-format](task-format.md#the-private-part)).

## 2. Scores of a run

Every official run is judged from its record (the trace, the events, the API calls and the printed designs), never by a
learned judge.

1. **Success** (the primary score): the task's `tests/verify.py` passes. Reported per model and mode, on the public
   scene and on the hidden scene.
2. **Stage progress**: the share of the task's `[metadata] stages` reached, in order (already in every result).
3. **Tool adequacy** (design versus use), **TODO**: the agent's printed tools, mounted on the robot, used by the reference
   executor on the same scene. If the reference executor succeeds with them, the design was adequate and the run failed
   in its use. The reference program reads each tool's TCP and the sizes it depends on from the design; tasks whose
   reference cannot use a differently shaped tool report this score as not applicable.
4. **Failure cause**, **TODO**: one label per failed run, from the record, at the first stage that was not reached and not
   recovered (an irreversible event, such as a dropped part, is charged to the stage where it happened):

   | Label | Meaning |
   |---|---|
   | `no_tool` | no tool was printed, or only the stock fingers were used |
   | `wrong_concept` | the printed tool cannot do the job in principle (e.g. a hook where a socket is needed) |
   | `wrong_size` | the right kind of tool with a dimension or material that does not fit (fails the adequacy check) |
   | `use` | an adequate tool, used badly: too much force, a wrong approach, an unchecked step |
   | `budget` | the time or print budget ran out with the task on track |
   | `simulator` | a simulator fault (such runs are re-run, not scored) |

## 3. What a report contains

Per model and mode: success rate (public and hidden scene), mean stage progress, the adequate-design rate (TODO), and the
failure causes (TODO). A contributed task's numbers come from its contributor's ten official runs on the public scene
(`robodiy eval`, `gate/models/`); they are reported apart from the hidden-scene results of the maintainers' tasks.

## TODO

- [x] The private part for reference solutions (`private/<name>/`, `ROBODIY_PRIVATE`): `robodiy check / record / hidden /
      platform compat` read the reference and the controls from it; `robodiy lint` refuses them in a task folder;
      `robodiy pack` packs them for the maintainers.
- [x] The tasks' references, controls and gate episode records moved to the private store.
- [ ] Tool adequacy: `robodiy eval --tool-check <run>` mounts the run's printed tools and runs the reference executor.
- [ ] Failure labeler: one label per failed run from its record; a person reviews a sample of the labels.
- [ ] Apply both to the runs made so far (from their trajectories) and report them in the paper.
