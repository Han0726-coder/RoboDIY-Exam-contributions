# Bridge the instrument cart

| Field | Value |
|---|---|
| Setting / robot | Lab / two Franka Panda arms |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | ×1 (custom tool), 1 tool change |
| Hidden property | Sliding friction |
| Author | Han0726-coder |

## 1. Scenario

The ivory cart carries a delicate instrument on four yellow sliding shoes with bevelled ends.
It starts on the blue rails. The green rails begin beyond two gaps, at different heights.
Travel is along world +X. The near rail is on the −Y side and the far rail is on the +Y side.
The red housing between the rails, the grey piers, the edge fences and the transparent overhead
shields are solid. An orange upright projects through the slot between the shields.
The cart is a free body. It has no motor, guide joint or vacuum seal.

The rail positions, separation, gap edges and receiving heights vary. The friction of the shoes
is hidden. The plan, near, far, opening and destination cameras show the bench. The arm based
toward +Y is the left arm. The other arm holds position when you switch arms. The bridge can
stay mounted when you finish. Either arm may support either track.

## 2. Goal sentence

Bridge the two broken rails and move the instrument cart across to the green receiving tracks without lifting it off its runners.

## 3. Design intent

The cart has to transfer its weight to temporary running surfaces, then onto a banked landing.
Each shoe is a low-friction skid modelled as a convex solid with a flat sole and rising ends.
The overhead guards limit lifting. The central obstruction rises above the running surfaces.
The vehicle has all six rigid-body degrees of freedom. There is no software constraint on the motion.

## 4. Stock gripper comparison

On the public scene the stock gripper lost track alignment and continuous support. The longest
break in support lasted 4.03 seconds. A printed flat-track control crossed the gap but did not
keep the cart on track or leave it settled on the green rails. Both controls scored zero.

## 5. Tool structure

One open-set print is anticipated. The verifier measures the supporting contacts, relative motion
and final registration of the workpiece. No particular tool identity or arm assignment is required.

## 6. Reference solution

The reference passed twice on the public scene and reached the same final state both times.
The reference and comparison programs are private.

## 7. Success predicates

- Keep each shoe on its own track throughout. At 30 Hz its sole centre must stay between the
  outer ends of the rail and within the rail width. In each gap, extend the track straight between
  the blue and green ends. The sole centre may be up to 6 mm below or 12 mm above that running
  surface. Keep the cart upright and facing forward.
- Both sides must bear load. From the start or the last sample showing support on a side, that
  side may go without support for at most 0.10 s and at most 16 mm of cart-centre displacement
  along X. Front and rear shoes can take turns. A sample includes contacts in its preceding
  1/30 s. At 240 Hz a bearing contact must have nonzero impulse along the cart’s local vertical
  and be on a blue or green rail or on a support in the gap. The point must be within the rail
  width and on a shoe underside, including the bevels. Contact location allows 1 mm past the
  sole edges in plan and 1.5 mm vertically from its lower profile.
- Span each gap with a stationary support. On each rail, the same supporting arm must register
  shoe loads in all three equal thirds of the gap. You cannot carry the cart across. At every
  gap-bearing contact on an arm, both the first and the current bearing points on its equipment
  must have moved at most 8 mm between that arm’s first and current loaded poses. This compares
  each material point with itself, accounting for wrist rotation and finger motion. The contact
  may slide to new points along the support.
- For the entire final second all four shoes must be fully past the gap along X, with sole centres
  within 3 mm vertically of the green rails. Both green rails must register load during that second.
  Release the cart. There must be no attachment or positive recorded force between the cart and
  either hand, tool or arm throughout that second. Cart speed must stay at or below 5 mm/s and
  angular speed at or below 0.10 rad/s.
- The cart must stay dynamic under gravity, without joints or direct pose changes.

## 8. Stages

1. On the bridge. Both entrance thirds have registered a bearing contact.
2. Across the gap. Each side has registered loads in all three thirds on one supporting arm.
3. On green rails. All shoes are beyond the broken edges at receiving height.
4. Done. All history, placement and release checks hold.

## 9. What varies between seeds

The track frame shifts on the workbench. The rail spacing varies. The entrance edges, exit edges
and two different receiving heights are sampled independently, including which side is higher.
The friction of all four shoes varies together. The print stations are fixed.

## 10. Assets and licences

The room, bench, lights and two-arm installation adapt RoboDIY Exam's pull-bushing-with-two-arms
and release-four-module-latches under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
The instrument cart, track and contact measurements are original. The platform image supplies
the robot assets from RoboDojo, Poly Haven lighting and NVIDIA SimReady props.
See the [platform asset inventory](https://github.com/RoboDIY-Exam/RoboDIY-Exam/blob/main/platform/assets/README.md).

## 11. Risks

The transition is not coplanar. Load can shift to a diagonal pair of shoes. A long support can
deflect as weight moves along it. Transparent guards may affect the depth image. The contact
history uses the reported point on the actual sole, including during brief transfers between shoes.
