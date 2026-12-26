# Plug-in module off its unbolted base

| Field | Value |
|---|---|
| Setting / robot | Industrial, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz, TGS |
| DIY | ×2, up to 2 changes in the reference |
| Hidden property | Vertical position of the side ribs |
| Author | Yuan Liu |

## 1. Scenario

A 300 g switchgear module with a 70 × 56 mm body stands 120 mm tall on a loose socket.
The socket body weighs 500 g. Its two 50 g contact detents and two 45 g transport locks are
independent prismatic links. The socket has no world joint. A rubber-capped 90 × 44 mm riser
stands 55 mm above the bench.

Each lower module shoulder projects into a side catch. The square nose overhangs it by 3 mm
with 0.6 mm vertical play. Pressing the side button moves the slider inward up to 7.6 mm.
The spring has stiffness 450 N/m and 3 mm preload. The separate 25° detents have 1.5 mm
vertical engagement, 3 mm stroke and 1,000 N/m stiffness. The module itself is free throughout.

## 2. Goal sentence

Lift the plug-in module off its socket base and stand it on the staging riser, without lifting the base off the bench.

## 3. Design intent

A transport lock resists shock through a square bearing face. The sloping contact detents
still resist withdrawal after the locks retract. The solver must maintain access to the low buttons
while applying opposed forces to two bodies at different heights, then separate from the socket
without dragging it along.

## 4. Why the stock gripper fails

A direct pinch can lift the entire assembly. The unbolted socket and its moving links weigh
about 6.8 N, below the nominal detent resistance of 14–25 N. Reaching a side button alone
does not provide the upward load on the module and the opposing reaction at the socket.
The stock control tries direct grips, levering and using the mounting tab.

## 5. Tool structure

Open set. A gauging finger pair and a second PA12 pair chosen from the measurement.
The gauge can also serve for the shortest span. The comparison tool retains its lever and
reaction feet but lacks the contacts for the transport locks.

## 6. Reference solution

The private package contains the program, designs, controls and test records.

## 7. Success predicates

- End at least 40 mm clear of the socket body with no module-to-socket contact. The bearing
  face's lowest corner over the riser must be at most 1.5 mm above and 2.5 mm below its top (a module
  off the axis leans over the edge), centred within 10 mm on each axis, tilt under 10°.
- Throughout the episode, base rise at most 2 mm, shift at most 5 mm and tilt at most 2°.
- At least 1.5 mm rise at the lip while a detent still touches it and the base stays seated.
  Detents finish in their 0–3 mm travel range with 0.05 mm numerical allowance. Both transport
  buttons return within 0.5 mm of their stops.
- No tool or robot contact with either body (from 0.5 N), both speeds below 0.01 m/s and 0.10 rad/s.
  Hold separation, placement, release and stillness for the last second.
- No bench or floor contact by the module and no descent more than 25 mm below riser height.
  Gravity and dynamics stay enabled with no undeclared joint or pose write on the module.

## 8. Stages

The engaged lip reaches detent release height. The module clears the socket. It stands upright
on the riser. All final and trajectory conditions pass.

## 9. What varies between seeds

Base and riser positions vary by ±20 mm and base yaw by ±6°. The rib underside lies
74–114 mm above the lug cap. Spring preload varies from 8 to 14 N per detent. The rib height
and preload are withheld in both modes.

## 10. Assets and licences

Own geometry (bench, socket base, detents, transport locks, module, ribs, lugs, riser, floor) authored in `scene.py`. From the
platform image: the Franka (Apache-2.0); NVIDIA Skies `carpentry_shop_01_4k.hdr` (NVIDIA Isaac Sim additional
software and materials terms).

## 11. Risks

A tool can retract both locks yet lift the base during the first millimetres of withdrawal.
Inspect the two independent slider traces, lip rise during detent contact and maximum base excursion.
No predicate selects a particular geometry or requires a tool change.
