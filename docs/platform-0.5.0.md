# Platform 0.5.0

This version corrects faults of the robot service, the printer and the texts that we found when we reviewed all tasks together
with their recorded runs. Every task in this repository is synced to it, checked again, and gated on it. If you have a task in
progress, the last section says what to do.

## What is different for the agent

- **Moves.** A straight `move_hand` is planned before it starts. The tool's working point stays on the line, also while the hand
  turns, and the arm never swings to another posture among the fixtures. A move that the arm cannot make does not start: the
  reply has `reached: false`, a `reason`, and what would help (only a goal out of the arm's reach is approached as far as it goes, and the
  reason says so). Any `yaw_deg` may be asked for; before, it had to lie within 170° of the robot's heading. If the wrist's stop is in the way of a turn, the hand turns the other
  way round (the reply has a `note`), but not while its tool stands in or beside something, a blade in its slot for example: then the move is refused. If the straight way leads through the robot's own base, the hand goes round it and says so (`note`), never with its load lower than the tool station's rim over the station, or the move
  is refused. Before, every unguarded move within 30 cm of the base's axis went by way of a point 46 cm away from it, without a word.
- **A steady hand.** The arm's commands came in steps, 30 a second, and the hand trembled with them, by 3 m/s² in a move of 0.1 m/s. What lay loose
  on a tool crept (a part with a friction of 0.15 by 4 mm over 30 cm), a smooth part slid in a light grip, and a cup lost parts at speed. The
  commands are even now. If your reference carries something loose, or if a part only went in because the hand trembled, run it again.
- **Slower where a joint has to turn fast.** Close to a posture with the shoulder's axes in line, a straight move now slows down. Before, the arm fell
  behind there and the tool left its line by up to 9 mm, enough to tear a part off a suction cup.
- **After a jam.** A hand that a jam has twisted turns back while it moves away (`note`). Before, every `move_hand` was refused there, even straight up.
- **No jerk at the start.** A move that starts out of a contact lets the old push fade within 0.3 s. Before, the arm let go at once and sprang back by up to 4 mm.
- **`reached` and `error_mm`** are measured at the tool's working point. Before, they were those of the hand's flange, so a hand that was bent by a load could
  report `reached` with the tip millimetres away. They still say nothing about the turn: if the hand is more than 1 degree off (its tool
  jams), the reply has `angle_error_deg`.
- **Heavy loads.** The arm holds up what it carries: at the start of every move a load of 1 kg or more sank by some millimetres (a dome of 2.8 kg by
  13 mm). A guarded move with a load in the hand no longer stops because the load swings; a touch of the load still stops it at once. And with
  something in the hand the arm changes its configuration (elbow, wrist) only if the line cannot be driven otherwise, because such a change tilts the load.
  It is no longer faster than the speed asked for (at least 0.1 m/s), and the `note` says how far the hand left its line, leaned and turned.
- **A stuck hand.** At the end of a move the arm corrects its aim by at most 25 mm. Before, a hand that something held was pushed on without a limit, and shot past
  the goal by more than 100 mm when it came free.
- **Guarded moves** (`--stop N`) also feel the push on the hand and the tool as a whole. A press that begins on a button, a lever or a
  screw stops at the limit now; before, the guard was blind there. A part whose hold (`breakForce`) has given way counts as carried. If something still pushes after the stop, the arm gives way to it.
- **Tool station.** The printer refuses a tool that does not fit through the station's opening, before it prints it and at no cost.
  `./robot spec` and `printer.md` say how far a tool may reach. Before, such a tool was printed, mounted and got stuck.
- **Printed sockets.** The collision shape of a printed tool has up to 256 pieces, not 64. With 64, one piece could bridge a corner of a
  hexagon socket by up to two millimetres, so that a well-drawn socket did not go over its nut. The print check now says how far the
  collision shape reaches into the drawing's cavities, and where (`collision`). If your reference prints a socket or another tool with a
  fine cavity, run it again. A mesh that is not closed gets a plain message; before, the check stopped over a missing Python module.
- **Thin walls and round edges of printed tools.** The simulator takes the pieces of a tool's collision shape as they are written. Before,
  it made a piece thinner than 0.7 mm up to 0.7 mm thicker, and a round piece lost corners by up to as much: a socket drawn 13.8 mm across
  its flats had 12.6 mm left and did not go over a 13 mm nut. The convex colliders of a scene that are thinner than a millimetre are exact
  now as well. If your reference works with a tight fit, a thin blade or a part that lies on a thin plate, run it again.
- **Long fingers are weak at their tips, whatever they declare.** The grip force of a printed finger pair falls with its lever. The lever was taken from
  the declared `tcp_mm` alone, so a 215 mm finger with its working point declared at 40 mm kept 70 N per jaw at its tips. Now it is at least the finger's
  length less 20 mm (no reference solution of ours is affected).
- **Printed tools stay where they press.** A narrow tool that pressed on a narrow or sprung part (a pin on a latch button, a blade on a shim) was often
  thrown off sideways, by up to 10 mm: from a shallow overlap of two bodies the simulator took the wrong side to push to. A printed tool is felt by its
  distance now. Its faces are where they are drawn, its outer edges are as round as 0.2 mm (a sharp tip gives way by at most 0.15 mm).
- **Houses.** A house's loose furniture of 10 kg or more, such as a prep table that only stands on the floor, no longer moves. What lay on it crept by
  itself: a pan's lid by 6 mm in 100 s. If your task is set in a house with such a table, run your reference again.
- **Tool changes.** The hand goes straight up as it is held; before, a tilted hand turned upright on the way and swung its tool sideways. If the arm
  cannot get high enough there, the request is refused and says so; before, the tool then crossed the bench low. A long tool (over
  about 25 cm) is carried over the station as high as the arm reaches there, with its end at least 2 cm above the box; before, the arm stopped short of
  it and pushed the tool into the station's top. A hand that a jam has twisted turns back on the way. The vacuum is switched off at a tool change. A corrected design may keep its name if the station refused the first version.
  Two designs whose names differ only in `-`, `.` or `_` were one tool; now the second name is refused. If no print is left, or the hand
  still holds something, the station says so before it prints, not after.
- **Suction cups hold what they should.** Three faults made them drop parts for nothing. The torque that opens a seal was taken about the hand, not
  about the cup's lip: a small cup beside the hand's axis lost a glass slide of 20 g at every lift. Every jerk of the arm was read as ten times
  the load: a 26 mm cup lost a part of 0.25 kg that went up at 0.1 m/s. And a cup that was pressed on harder than its holding force lost its
  seal. Now a part comes off when its weight and acceleration, or what holds it back, are more than the holding force, or more than holding
  force × lip radius about the lip, as `printer.md` says, and pressing on does no harm. `vacuum_holding` says at once that a part is off. If
  your reference or a control uses a cup, run it again; tries for a lost seal can stay.
- **Two arms.** A vacuum cup on the left arm never sealed, and a part on the cup of the arm at rest was not watched. Both are mended.
- **Waiting.** After a command that was cut off during a print, the next one waits until the printer is done, not for 10 minutes only.
  At the start of an episode the client waits up to half an hour for the simulator, which can take more than 10 minutes to start
  on a busy machine.
- **`inspect_tools`** (`./robot tools`) gives what `api_reference.md` says: the mounted tool, the TCP offsets and the printer's verdict on your designs.
- **`run_program.py`** no longer ends the episode when the program returns or stops with an error. Only `finish` does.
- **Texts.** The stock fingers are 18 mm wide and 15 mm thick at their tips (the old number was wrong). `api_reference.md` says what the wrist
  sensor does not feel, how hard a move pushes into something stiff, and how the jaws behave.
- **Modes.** In the privileged mode `recent_contacts` lists only what the robot and its tool touch. In the standard mode `set_vacuum` and
  `request_tool` no longer name the part; `set_vacuum` says why a cup did not seal (`why_not_sealed`).
- **`move_joints`** says whether the arm got there (`reached`).
- **Not a number.** A move, an opening or a time that is not a number (from a depth picture without a reading, for example) is refused.
- **Pictures** show every body where it is. Something thin that had been taken off a surface (a card, a washer, a chip) stayed in the pictures of
  the fixed cameras, for minutes, though not in their depth; it is gone at once now.

## What is different in the record

- Each contact pair has two forces: `N`, the push of one body on the other (the size of the vector sum, averaged over 1/30 s), and `F`, all
  contact points added up (the worst physics step, as before). A tight fit can read a very large `F` while it hardly pushes. **Judge
  force limits by `N`**, or by its median over 0.1 s.
- `linvel` and `angvel` come from the change of the pose since the row before. The solver's own speeds, used before, can read up to
  20 mm/s for a part at rest.
- Bodies are matched by their whole names.
- In a two-arm task `other_arm` also has `vacuum` and `attached`.
- If the simulator fails while the robot holds still at the end, the trial is an infrastructure error, not a result.
- `api.caption(text, focus_xyz=..., closeup=...)` of a reference reaches its video; before, only the text did.

## If you have a task in progress

1. Merge `main` into your branch, run `robodiy platform build`, then `robodiy sync tasks/<name>-standard`.
2. Look through your task for these points:
   - a force limit in `tests/verify.py` that reads `F`: use `N`, and allow for a single row (a median over 0.1 s);
   - a limit that ends the episode for good: let the agent put the thing back and try again, or say in the instruction that it is final;
   - "at rest" checks work with `linvel` and `angvel` as they are now;
   - a sentence, a control or a number in `public_inventory` that rests on the old size of the stock fingers (18 mm wide, 15 mm thick at the tip,
     112 mm below the flange);
   - `make_spec` gives `"clear_top_z"`, a height above every fixture and workpiece: every move reads it now, not only a tool change;
   - `extra_state`, `on_contact` or `privileged_observation` that reads a pose from the USD stage: take it from `env.part_state(name)` or a prim
     view. The stage is now brought up to date only before a picture, so it would be an old one;
   - a fixed camera that shows what the instruction calls hidden, or that hides what the agent has to see;
   - a limit, an order or a condition that `verify.py` checks and the instruction does not say.
3. Run your reference. If a move is refused, the reason says what helps: most often, enter with the hand turned by half a turn, or raise
   the tool above the fixtures first. If a design is too wide for the station, turn it to the hand's y axis.
4. Run `robodiy check` (the gate) again.
5. **Official runs and difficulty runs.** Repeat a run only if the change touches it. `robodiy report <job folders>` names the runs with a printed tool that the
   simulator made thicker than drawn, a part that crept on the tool that carried it, a tool that was thrown off its line, or a long finger that gripped too hard (it needs
   their records). Look yourself for a part that a vacuum cup dropped for nothing, a tool change that failed
   (`service_abort` in `events.json`; the reply says "motion failed"), or a text, a picture or a limit that you changed and that this run depended on. If only
   `verify.py` changed, judge the old record again with the new one. For a run that stands, add `"stands": "<why>"` to its `run.json`, in the
   same commit as the change of the task.
