# Extract the circuit board

## 1. Scenario

A depot technician removes a populated circuit board from a service fixture. Some of its devices project far below the laminate. The service frame shields the pads from accidental strikes through the deck. The empty storage nest has seats at both ends.

## 2. Goal sentence

Support the three green pads as you lift the board out of its sockets, carry it by the reinforced edges into the blue nest and withdraw the tools.

## 3. Design intent

Each lower window has a fixed protective rail under its bearing patch. An open side of each rail gives access to the space between it and the board. The board is one free 320 g body. Each of four blade connectors passes between two independent spring contacts. Eight prismatic joints under /World/Cell/Springs constrain the contact shoes along world y. Each slider has 2.8 mm travel, a linear force drive of 480–560 N/m, damping 6.45 N s/m and a target 0.10 N divided by its stiffness beyond the inward stop. The inserted blades spread the contacts by approximately 1.2 mm per side. The last 11 mm of each blade narrows by 1.65 mm per side. Actual collisions, friction and spring reaction determine release. No program detaches, drives or rewrites the board. No part accepts a modeled vacuum seal.

## 4. Why the stock gripper fails (measured)

Three separate bearing patches sit at different heights above a windowed frame. The outer pads are 96 mm apart on centres. A direct upward approach meets the rails before it reaches the pads. Two parallel gripping faces also lack independent support depths for the three loaded regions.

On the public scene, the stock gripper achieved no lift under distributed support. With the printed control, the board tilted 5.39° during extraction, exceeding the 3° limit.

## 5. Tool structure

An underside support must clear the devices on the way in, fit the open areas of the frame and distribute its reaction across the three reinforced patches. The edge bands become accessible as the board rises. Neither tool identity nor which hand carries a load is scored.

## 6. Reference solution

The reference passed both public-scene trials. The reference program and control designs are private.

## 7. Success predicates

All parts must retain gravity and dynamics, with only the declared mechanism. At 240 Hz a contact hook measures normal impulses at actual contact points in board coordinates. It groups all shapes within the same step. Point order is independent of name order, so underside loads use absolute projection on the board normal, within 0.6 mm of the pad face and with normal fraction at least 0.90. Hazard contacts are checked on the device and plug surfaces with a 0.5 mm nominal boundary allowance, except for mating hardware. Any positive hazardous impulse fails. The rest of the unreinforced surface allows 0.6 N of robot load averaged over three 30 Hz frames.

From 2 mm rise of the lowest plug tip through 26 mm, tilt is limited to 3°. Each step with at least 65% of board weight supported and at least 10% per pad counts toward distributed support. Over 2–7, 7–13, 13–20 and 20–26 mm, at least 70% of new upward distance must be supported and each patch must take at least 10% of the distance-weighted load. Reseating against a shoe within 1 mm rise, 3° and 2.5 mm horizontal registration per axis restarts extraction. Damage persists.

Across the middle 20–80% of y travel at least 70% of new distance must have loaded edge contact with a horizontal impulse fraction of at least 65% and pad load below 35% of weight. Re-entering the first fifth restarts transfer. The final second requires an upright board within the nest walls (0.3 mm allowance), within 1.5 mm of all four covered seat centres and at least one seat contact. Both hands must be free of all moving parts. Each body must stay within 5 mm/s and 0.08 rad/s. For each interval overlapping the final second, divide the displacement of each moving body’s origin and its shortest rotation angle by the time between consecutive recorded poses. The lower openings and deck clearance planes must be clear on a 2 mm ray grid. Sampling gaps over 0.04 s invalidate the record.

## 8. Stages

The first lift interval has distributed support. All four blades clear under distributed load. The edge grip takes the board across the transfer interval. The board rests in its nest with the bay clear and both hands released.

## 9. What varies between seeds

The pad triangle, its matching rails and three principal devices can be reflected across the local x axis. The frame and receiver positions vary, the three pad heights are permuted and the eight spring stiffnesses vary independently. Matching gauge blocks and stripe counts identify the heights. Only the stiffnesses are hidden.

## 10. Assets and licences

Original board, nest and extraction mechanism. Bay, lighting, bench and two-arm setup adapted from RoboDIY Exam's pull-bushing-with-two-arms and the six-pin fixture under CC BY 4.0. Poly Haven warehouse HDRI and SimReady props are supplied by the platform image.

## 11. Risks

Check the visibility of the pad markings, effective spring friction, simultaneous contact sampling, small transfer loads, empty-bay sensor readings and motion clearance at the station. The contact model measures loads on a rigid assembly. It cannot resolve local stress, laminate flex or actual material damage. A rigid load measurement does not characterize stresses on a real circuit board.
