# Space the five sliders

| Field | Value |
|---|---|
| Setting / robot | Lab / Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (custom tool); 1 tool change |
| Hidden property | Individual slide resistance |
| Author | Han0726-coder |

## 1. Scenario

A 246 × 84 mm rail with five independent 55 g stops. Each base measures 18 × 19 × 8 mm and carries a 9 mm
diameter post projecting 20 mm. Five declared world-to-carriage prismatic joints under `/World/Cell/Guides/` permit x motion only, with
limits 111 mm either side of the rail centre. Zero-stiffness, zero-target-velocity viscous drives provide drag.
There is no scripted motion, snap to target or kinematic attachment.

## 2. Goal sentence

Set all five stops on the optical rail to their matching marks in one coordinated stroke, then release them.

## 3. Design intent

A calibration changeover requires a common progression from a clustered pattern to an expanded one.
Moving a single stop to completion before starting the others misaligns the group during the changeover.

## 4. Stock gripper comparison

The outer posts move apart and span at least 117 mm initially. Two short stock fingers have an 80 mm
maximum opening. This limits direct access to both outer posts at once. A serial adjustment may reach
the final marks yet violate the coordination requirement.

## 5. Tool structure

One open-set print is anticipated. Any tool or unmodified hand that meets the same motion and release
conditions is valid. The verifier never consults the design identity.

## 6. Reference solution

Private. The reference and controls are separate from the task.

## 7. Success predicates

- The amber, blue, green, magenta and white posts must move together. At each recorded instant there must be
  a common fraction of travel between zero and one that puts each post within 2.5 mm of its measured position
  along the rail. For example, at half travel each post should be halfway from its own start to its own mark.
  The fraction may pause but never decrease. This applies throughout the episode.
- From the first post leaving its starting band (2.5 mm either side) until all five first reach their marks
  (within 2.5 mm each), the wrist flange (`hand_flange_xyz` in `observe`) must follow one straight stroke. It must
  stay within 3 mm of the line through its two endpoint positions and may backtrack by at most 2 mm along that
  line. The hand may turn by at most 3 degrees from its orientation at the start of the stroke. You may use
  multiple commands. Approach and withdrawal are free.
- For the last second, all five post centres must stay within 2.5 mm of their own mark along the rail, moving
  at most 3 mm/s and turning at most 0.05 rad/s. Release all five. A contact force above 0.5 N between a stop
  and the robot or its tool counts as touching during that final second. The check uses the simulator record at 30 Hz.
- Physics audit requires five dynamic stops with gravity, their declared guides and no other active joints.

## 8. Stages

1. Stops moving. At least one centre leaves its initial 2.5 mm band.
2. Group halfway. All have covered half of their individual travel with the group still coordinated.
3. Marks reached. All are within their target bands at once after the group halfway stage.
4. Done. All requirements hold, including release and settling.

## 9. What varies between seeds

The rail centre ranges from 407 to 437 mm in x and −25 to 25 mm in y. Start offsets from the centre
are −75, −45, −15, 15 and 45 mm. Goals are −95, −60, −6, 45 and 95 mm. Each of the ten offsets
varies independently by ±1.5 mm. Drag is 12–34 N s/m independently per guide and hidden in both modes.

## 10. Assets and licences

The room, workbench and lighting adapt [Yunbei Zhang’s set-the-dip-switches](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/set-the-dip-switches-standard) from RoboDIY Exam under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). This task changes the working scene, objects and interaction.

The platform image supplies the Franka robot assets via RoboDojo (Apache-2.0), Poly Haven warehouse lighting and concrete textures (CC0), and the generated wall texture. The shelving, totes and drums are NVIDIA SimReady props under the Isaac Sim asset terms. See the [platform asset inventory](https://github.com/RoboDIY-Exam/RoboDIY-Exam/blob/main/platform/assets/README.md). No third-party asset files are included in these task folders.

## 11. Risks

Clearance, backlash and carriage coast may affect synchrony. Residual motion during withdrawal can shift a stop off its mark.
