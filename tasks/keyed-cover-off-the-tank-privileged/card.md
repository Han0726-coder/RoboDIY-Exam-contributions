# Keyed cover off the tank

| Field | Value |
|---|---|
| Setting / robot | Industrial, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz, TGS |
| DIY | ×1, one tool change in the reference |
| Hidden property | Which opposed pair of pockets has the undercuts |
| Author | Yuan Liu |

## 1. Scenario

The 420 × 340 mm tank top has a 241.4 mm square rebate. The cast aluminium plate measures
240 × 240 × 18 mm including its underside bosses, with 2.5 mm ribs and a 12 mm high splash curb on top.
The curb is 4 mm wide and set back 6 mm from the edge. The cover weighs about 1.915 kg. It has four 44 × 13 mm blind pockets at a radius of 80 mm. The neck
ends at 6.5 mm depth and the floor is 12.5 mm down. The wet surfaces use minimum friction
combination with static and dynamic coefficients 0.05 and 0.045.

Four orange spring clips prevent vibration from unseating the plate. Their two wings overhang
adjacent edges by 4 mm. Each 140 g slide has 16 mm travel along its corner diagonal, a spring
of 180 N/m with 3 mm preload and 10 N·s/m damping. The joints connect the slides to the fixed
tank frame. Each wing has a low toe 4–10 mm above the plate and a raised tab 10–26 mm
above it, set back 8 mm from the toe. The fixed hood starts 7 mm outside the cover edge with
36 mm of clearance below its roof. Only contact couples them to the cover. The 350 mm square rubber mat sits beside the tank.

## 2. Goal sentence

Take the square access cover off the parts-washer tank and lay it flat on the grey bench mat.

## 3. Design intent

The clip at each corner must clear both edges of the ascending plate. A slide returns
when unloaded, so freeing one corner and moving on leaves the previous corner latched.
The hood above the slide limits upward travel for any contact extending under the roof.
Keeping the plate supported as it rises can therefore conflict with holding the clips open.
A successful alternative can use any contacts that achieve the same result.

## 4. Why the stock gripper fails

The 0.7 mm perimeter clearance provides no exposed gripping edge. The stock fingers cannot
span the 160 mm between opposite pocket centres or reach all four corners. Even a direct opposed
friction grip at 70 N per jaw supplies at most 7 N against about 18.8 N of weight.
The stock control tests pocket entry, diagonal spreading, pressing and tilted approaches.

## 5. Tool structure

Open set. One printed PA12 finger pair handles both the fixed-frame retainers and the free
casting. The control with a plain pair of lifting hooks lacks the separate corner contacts.

## 6. Reference solution

The private package contains the program, designs, controls and test records.

## 7. Success predicates

- Final centre at least 60 mm outside the rebate, every corner at least 5 mm inside the mat,
  lowest point −0.5 to +2.0 mm from the mat surface and tilt at most 5°.
- No tool or robot contact above 0.5 N, no attachment or vacuum, TCP clearance at least 25 mm,
  speed below 1 mm/s and angular speed below 2°/s. All these and placement must hold for the last second.
- Once the cover's centre has risen 18 mm, tilt at most 12° at every sample with load above 0.5 N on the tool.
  Wet blind pockets retain solvent. This handling limit represents spill prevention without a fluid solver.
- Push (vector sum, averaged over 1/30 s, median over 0.1 s) at most 150 N for the cover on any one fixture (top plate
  with rebate and hoods, tank with hold-downs, mat, bench, floor) and 60 N for robot and tool together on the
  top plate with rebate and hoods. No floor contact or descent over 5 mm below mat level.
- The four slides return within 0.5 mm of their stops. Gravity and rigid-body dynamics stay enabled.
  No driven joint acts on the cover.

## 8. Stages

The underside reaches the tank top. The centre clears the rebate by 60 mm. The cover rests flat
inside the mat. All conditions pass.

## 9. What varies between seeds

Tank and mat positions vary independently by ±20 mm, tank yaw by ±20° and cover yaw relative
to the tank by ±0.15°. Either opposed pair can have the undercuts. Their depth varies from 7.5 to
8.5 mm. Neither the pair nor the depth is reported; touch, or a slanted look into a pocket, tells the pair. The mass interval spans both orientations.

## 10. Assets and licences

Own geometry (bench, tank, top plate, rebate, cover, clips, hoods, mat, walls, floor, walkway lines) authored in `scene.py`. From the
platform image: ambientCG Metal029 (CC0, bench top); the Franka (Apache-2.0); NVIDIA Skies `carpentry_shop_01_4k.hdr`
and SimReady props `industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only; NVIDIA Isaac Sim additional
software and materials terms).

## 11. Risks

Spring resistance can be confused with a hard stop. A corner that comes back too soon can
catch the rim. Check the individual clip strokes, press loads and transfer tilt in the episode record.
