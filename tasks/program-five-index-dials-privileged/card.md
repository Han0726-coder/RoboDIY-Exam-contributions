# Program five index dials

| Field | Value |
|---|---|
| Setting / robot | Lab / Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (custom tool); 1 tool change |
| Hidden property | Individual angular damping |
| Author | Han0726-coder |

## 1. Scenario

A lab panel holds five independent rotary dials. On each dial, a coloured pointer starts at zero
(world +X). Follow the matching dotted arc on the stationary panel from zero to the broad tick.
The arc gives the direction even for a half turn. Align the centreline of the pointer with the centre
of the tick. Each dial carries a circle of metal pins perpendicular to its face.
The three middle faces point up (+Z). Amber faces −Y and white faces +Y. Use the panel, amber_face
and white_face cameras to see the faces directly. Use the dotted arcs to read the direction on each face.

The dial locations and settings vary. The bearings have separate, hidden viscous damping. The dials
can coast after contact. They have no motor, spring or automatic indexing.

## 2. Goal sentence

Turn all five dials to their marked settings in one straight stroke, then release them.

## 3. Design intent

A single hand translation must produce five coordinated rotations with different directions and travel.
The challenge is to transmit motion selectively and stop each dial without disturbing it during release.

## 4. Stock gripper comparison

The stock fingers cannot span the row. Four dials missed the start window in the public trial.
The printed control started all five on time, but a dial overshot its target by 44.94°.
The allowance is 8°. Both controls scored zero.

## 5. Tool structure

One open-set print is anticipated. Any tool or unmodified hand that meets the same motion and release
conditions is valid. The verifier never consults the design identity.

## 6. Reference solution

The reference passed twice on the public scene with the same final state. Its implementation and
the control programs are private.

## 7. Success predicates

Success is judged from the motion recorded at 30 Hz. Each dial starts at 0°. Viewed directly from its pin side, a
positive angle turns counterclockwise on that face and a negative angle turns clockwise. The signed targets have
magnitudes of 45°, 90°, 135° or 180°. Turns accumulate, so +180° and −180° require opposite motions.

- Start the five dials together. At the first sample where any dial has turned more than 30° toward its
  target, every dial must have turned more than 4° in its own required direction. They may finish at
  different times.
- Throughout the episode, no dial may go more than 4° to the wrong side of zero, fall more than 6° behind
  its furthest progress or pass its target by more than 8°. Once all five are within 8° of their respective
  targets at the same sample, they must remain in those bands through the end.
- Use one straight hand stroke from the first sample where any dial is more than 4° from zero until the
  first sample where all five are in their target bands. The hand centre must move between two distinct
  points, stay within 3 mm of the line through them and backtrack at most 2 mm along it from its furthest
  advance. Hand orientation must stay within 5° of its orientation at the start of that stroke. Pauses and
  multiple commands are allowed. The hand can approach and withdraw freely outside the stroke.
- Throughout the last second, all five dials must be within 8° of their targets, moving at most 3 mm/s
  and turning at most 0.05 rad/s. Release them. No attachment may remain, and no robot or tool contact
  with any dial may exceed 0.005 N.
- The five dials must remain dynamic with gravity enabled. Only their five declared guides may be active.
  The physics audit must show no undeclared joint on a dial.

## 8. Stages

1. Dials turning. A dial first leaves its ±4° starting band.
2. All engaged. All five have turned more than 4° in their own directions together by the first sample
   where a dial exceeds 30° toward its target.
3. Marks reached. All five are in their target bands at once after engagement.
4. Done. Every predicate holds, including the straight stroke, release and final second of stability.

## 9. What varies between seeds

The panel shifts on the bench. Each dial has a small independent offset across the row. The signed
targets change, including the direction of the half turn. The visible trail and tick encode each target.
The hidden angular damping varies independently by bearing. The side wheels
also vary in height. Pin positions vary relative to their pointers. Each wheel turns on one declared
revolute guide normal to its face at its centre. Physical pin contacts transmit torque.

## 10. Assets and licences

The room, workbench and lighting adapt [Yunbei Zhang’s set-the-dip-switches](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/set-the-dip-switches-standard) from RoboDIY Exam under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). This task changes the working scene, objects and interaction.

The platform image supplies the Franka robot assets via RoboDojo (Apache-2.0), Poly Haven warehouse lighting and concrete textures (CC0), and the generated wall texture. The shelving, totes and drums are NVIDIA SimReady props under the Isaac Sim asset terms. See the [platform asset inventory](https://github.com/RoboDIY-Exam/RoboDIY-Exam/blob/main/platform/assets/README.md). No third-party asset files are included in these task folders.

The cell layout and single-arm task scaffolding also adapt [Han0726-coder’s Space the five sliders](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/space-the-five-sliders-standard) under CC BY 4.0. The rotary mechanics, targets and motion tests are new.

## 11. Risks

Pins can hide a pointer in oblique views. The three face views show the corresponding coloured arcs.
Fast collisions can cause bounce or coasting. Signed rotation is reconstructed from successive
headings, which assumes less than half a revolution between samples.
