# Space the five sliders

| Field | Value |
|---|---|
| Setting / robot | Lab / Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | 2 anticipated prints, 2 tool changes |
| Hidden property | Individual slide resistance |
| Author | Han0726-coder |

## 1. Scenario

A 246 × 118 × 8 mm base carries five independent 55 g stops. Two 248 × 44 × 8 mm beams
span the supports, with a 221 mm opening between the bearings. The middle and upper
surfaces are 78 and 134 mm above the bench. Each carriage measures 18 × 19 × 8 mm.
Amber, green and white ride on the upper beam. Blue rides on the middle beam.
Their upright posts are 9 mm in diameter and project 20 mm above the carriages.
Magenta hangs from the middle beam with a 9 mm post projecting 42 mm down.
The rail camera shows the upper posts and ticks. The channel and cross cameras
show blue. The underside camera shows magenta.

Five declared prismatic joints under `/World/Cell/Guides/` connect the carriages to the world.
Amber, green, white and the suspended magenta stop travel along x at the rail centreline in y.
The middle blue stop travels along y at an x offset of −28 mm. Joint limits are ±111 mm from
the rail centre along each axis. Zero-stiffness, zero-target-velocity viscous drives provide drag.
There is no scripted motion, snap to target or kinematic attachment.

A 135 g porous polymer guard measures 300 × 38 × 12 mm overall. Each long side has a 5 mm
overhang at the top. Three 24 × 17 mm windows surround the upper posts when the guard is seated.
Two pads outside the rail support the guard 13 mm above the upper deck. Its open end fits around
a 10 × 10 mm key. The guard is a free rigid body with gravity and compound box colliders.
None of the workpieces can hold a vacuum seal.

## 2. Goal sentence

Move the five optical stops through the inspection pattern to their final marks in one stroke and fit the guard.

## 3. Design intent

The bench needs an inspection alignment during the transition to its operating spacing.
Amber, blue and green reverse direction while magenta and white keep advancing.
Each post is damped and has no return spring, so the arm must transmit force in both
directions during one straight stroke. The guard sits on the frame so that its weight cannot change the calibration. It has to come
out of a storage channel and pass over the three upper posts without pushing them.
The solid beams separate three working heights. Blue and magenta face opposite ways.
Access from one side of the middle beam cannot reach both. The two horizontal axes
must remain coordinated through the inspection pattern.

## 4. Stock gripper comparison

The outer posts start at least 117 mm apart and move farther apart. Stock fingers open to 80 mm.
Serial adjustment breaks coordination. The storage channel also leaves 11 mm on either side of the
guard lips, less than the 15 mm thickness of a stock fingertip. A successful alternative grasp is valid.

## 5. Tool structure

Two prints are anticipated. Any design or combination that meets the measured conditions is valid.

## 6. Reference solution

Private. The reference and controls are separate from the task.

## 7. Success predicates

- Move the five posts together through two calibration patterns. First move from the starting positions
  to the short ticks, then from the short ticks to the long ticks. At least one recorded sample must show
  all five centres within 2.5 mm of their short ticks at once. No dwell is required.
- On each leg there must be one shared fraction of travel from zero to one at each sample. Each centre
  must be within 2.5 mm along its guide axis of the position given by that fraction between its two endpoints
  for that leg. The fraction may pause but never decrease within a leg. Both legs share the inspection
  sample, where the first fraction reaches one and the second starts at zero. The rule applies throughout
  the episode, including before movement and after arrival.
- From the first post leaving its starting band (2.5 mm either side) until all five first reach their marks
  (within 2.5 mm each), the wrist flange (`hand_flange_xyz` in `observe`) must follow one straight stroke. It must
  stay within 3 mm of the line through its two endpoint positions and may backtrack by at most 2 mm along that
  line. The hand may turn by at most 3 degrees from its orientation at the start of the stroke. You may use
  multiple commands. Approach and withdrawal are free.
- Leave the guard level and upright on both supports, its open end around the gold key. For the last second,
  its bounding-box centre must be within 3 mm along each horizontal axis of the midpoint between the supports.
  In height it must be within 1.5 mm of its fully seated height. Its orientation must be within 2 degrees of
  the upright orientation with the open end along positive x. Each support must carry a median normal load of
  at least 0.1 N over that second.
- Keep the guard from pushing on the stops throughout the episode. At each sample take the largest normal push
  between the guard and any stop. The median over any five consecutive samples must be at most 0.5 N.
  A normal push is the magnitude of the net normal force averaged over the sample.
- For the last second, all five post centres must stay within 2.5 mm of their own marks along their own guide axes.
  The guard and all five stops must be released, moving at most 3 mm/s and turning at most 0.05 rad/s.
  No part may remain attached. A contact between any of these six parts and the robot or its tool counts as
  touching if the sum of normal force magnitudes for that pair exceeds 0.5 N in any physics step.
  The record is sampled at 30 Hz, with eight physics steps per sample.
- The physics audit requires six dynamic bodies with gravity, the five declared guides and no other
  active joints on those bodies. The simulator must never write their poses after reset.

## 8. Stages

1. Stops moving. A stop leaves its initial band.
2. Inspection pattern. All five posts reach the short ticks together on a valid first leg.
3. Marks reached. All five are in their bands at once.
4. Guard seated. The guard is in its target pose with all five posts still on their marks.
5. Done. The assembly passes all checks, including support, release and settling.

## 9. What varies between seeds

The rail centre ranges from 407 to 437 mm in x and −25 to 25 mm in y. For amber, green,
magenta and white, start offsets along x are −75, −15, 15 and 45 mm. Their goals are −95,
−6, 45 and 95 mm. Blue starts at −7.5 mm along y and finishes at +7.5 mm. Each of the ten
offsets varies independently by ±1.5 mm. Drag is 12–34 N s/m independently per guide and
hidden in both modes.

Short ticks mark inspection and long ticks mark the final positions. Four patterns are
equally likely. The amber inspection mark is 7–9 mm past its final mark along negative x.
Green goes 7–9 mm past its final mark along positive x. Blue goes either 7–9 mm past its
final mark along positive y or 7–9 mm from its start along negative y. All three distances
vary independently.

Independently of the blue mark, magenta and white have one of two alignments. The entries
give each post’s travel at inspection as a share of its total travel to the final mark.
Both positions vary independently within the selected row.

| Magenta | White |
|---|---|
| 80–84% | 47–51% |
| 54–58% | 60–64% |

Window centres follow the three upper target offsets. The channel centre varies independently from 374 to 410 mm
in x and from 230 to 255 mm in y. The orientation and dimensions of the channel are fixed.

## 10. Assets and licences

The room, workbench and lighting adapt [Yunbei Zhang’s set-the-dip-switches](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/set-the-dip-switches-standard) from RoboDIY Exam under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). This task changes the working scene, objects and interaction.

The platform image supplies the Franka robot assets via RoboDojo (Apache-2.0), Poly Haven warehouse lighting and concrete textures (CC0), and the generated wall texture. The shelving, totes and drums are NVIDIA SimReady props under the Isaac Sim asset terms. See the [platform asset inventory](https://github.com/RoboDIY-Exam/RoboDIY-Exam/blob/main/platform/assets/README.md). No third-party asset files are included in these task folders.

## 11. Risks

Blue and magenta are hidden from above. A tool must clear both beams and the
bearing blocks on entry and withdrawal. Carriage coast can change the spacing during withdrawal. The long guard may tip on pickup, catch
a post or come to rest on the key. Both ends must bear on the supports after release.
