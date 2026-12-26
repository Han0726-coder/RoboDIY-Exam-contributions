# Inspect grooves and seat plate

| Field | Value |
|---|---|
| Setting / robot | Industrial, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 with CPU dynamics at 240 Hz and TGS |
| DIY | One print and two tool changes |
| Hidden property | The depth at each of the twelve marks |
| Author | Cheng Wan |

## 1. Scenario

A free 70 g open-cell metal plate measures 80 × 50 × 25 mm. The two grooves are 60 mm long, 6 mm wide and
20 mm apart. Six marks per row at 10 mm pitch index the contact sites. The opaque couplant
surface sits 12 mm above the underside. It models optical occlusion only, with no fluid
forces. The task measures contact at the rigid floors. It makes no claim about material removal.

The blue nest leaves 1 mm play on each side. Matching 5 mm diameter, 18 mm tall pins stand on
the green support. The 7.6 mm through-bores have 24 facets and are offset from the bottom
centre by (−24, −19) and (20, 19) mm. The contact geometry leaves both bores open. All
supports are fixed. The plate has gravity, no joints and no constraints to either support.
The porous metal passes air. The simulator models this as a surface that cannot form
a vacuum seal. It does not simulate airflow or deformation of the metal.

Each groove has six flat steps with boundaries halfway between adjacent marks. Opaque paste
hides the floors and offers negligible resistance. One of the twelve sites is at least 1.5 mm
deeper than every other site. Both observation modes withhold the floor heights and contact
counts. Air passes through this porous metal, so a vacuum cup cannot hold it.

The six green rework fixtures form two rows of three. Choose the one corresponding to the
deepest site, using the plate's **starting orientation**.

- The groove on the lower world-y side maps to the row of fixtures with lower world y.
  The other groove maps to the row with higher world y.
- Within each groove, read the six orange marks in order of increasing world x. Marks 1–2
  map to the fixture with the smallest x in that row, 3–4 to the middle, 5–6 to the largest.
- All six pairs of pins fit the plate. Only the assigned pair counts. Each pair has its own
  rotation. Keep the marked face up.

## 2. Goal sentence

Inspect both grooves and seat the plate on the pair of pins assigned to the deepest site.

## 3. Design intent

A plate needs a low-load inspection before it leaves a fixture. A single fixed descent risks
missing a low step or overloading its higher neighbour. The grip must clear the low guides
and allow rotation without losing registration with the two pins. The inspection identifies
the thin region for rework. Even perfect seating on the wrong fixture routes the part to the
wrong operation and fails the task.

## 4. Why the stock gripper fails

A stock fingertip is 18 mm wide and 15 mm thick. The shoulders are only 6 mm apart, and the floors
are 16–21 mm below the top. The stock control attempts both rows and the transfer. The second
control uses a 9 mm wide tip that bridges the shoulders.

## 5. Tool structure

Open set, with three prints allowed. The reference calls for one print and a return to the
stock fingers. The plate stays in the same world throughout, including station visits.

## 6. Reference solution

The program, designs, controls and trial records stay in the private package.

## 7. Success predicates

- Each orange tick points across the adjacent groove to a site on its centreline. Inspect all
  12 sites, six in each row, before the first lift. A site needs 0.12 s of
  accumulated tool contact inside that groove within 4.5 mm in plan and 1 mm in height of its floor
  target. Only contacts whose normal load on the floor is 0.25 to 12 N per point and at least 90%
  of the contact force count. Each site counts at most once per physics step (240 Hz).
- During inspection the plate's bottom centre must stay within 3 mm horizontally and 1.5 mm vertically
  of the centre of the blue nest's supporting face. Lift that point at least 25 mm above the face.
- Do not load the plate, the blue nest and the green fixtures with more than 60 N, added up, at any time (the push of
  the robot and its tools on them, averaged over 1/30 s, as the median over any 0.1 s). While a tool with jaws is
  mounted, its forces on the plate add up and do not cancel: both jaws count (peak of each 1/30 s, same median). The
  stock fingers push with up to 70 N per jaw when they are closed far below the width of what they hold, and with less
  when the commanded opening is only a little below it.
- For the entire final second, each bottom bore centre must be within 1.4 mm horizontally of its
  assigned pin axis, the plate's bottom centre within 3 mm vertically of that green supporting face and its
  upper face within 3 degrees of level, facing up. Let go completely, with no robot or tool contact
  (a touch counts from 0.5 N) or suction attachment. The plate must stay below 0.01 m/s and 0.1 rad/s throughout that second.

Only in-episode inspection counts. The audit also requires a dynamic plate with gravity,
no pose writes after reset and no undeclared attachments.

## 8. Stages

1. **one groove inspected** — six accepted sites in either row.
2. **both grooves inspected** — all twelve sites accepted.
3. **plate lifted** — the first 25 mm lift follows inspection.
4. **correct pallet seated** — both bores align on the assigned fixture after the lift, within height and tilt limits.
5. **done** — all predicates hold, including the final second and the load limit.

## 9. What varies between seeds

The nest moves by up to 8 mm in x and 10 mm in y. Each rework pallet moves by up to 4 mm
in x and 6 mm in y. Its pin pattern turns 18 to 30 degrees in either direction. One uniformly
chosen site has a floor 4–5 mm above the underside. The other eleven have independent heights
of 6.5–9 mm. The fixture layout carries no indication of which site is thin.

## 10. Assets and licences

The task uses procedural geometry and materials (CC BY 4.0) and the platform's Franka
and tool station. The Franka asset comes from RoboDojo (Apache 2.0). No external downloads.

## 11. Risks

Tool tilt can cause a shoulder strike. The contact filter excludes wall loads and repeated
reports in the same physics tick. Small changes of grasp angle can leave one bore on a pin.
A transient seated pose alone cannot pass the final release test.
