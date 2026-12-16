# Clean the inside of a test tube

| Field | Value |
|---|---|
| Setting / robot | Laboratory bench, single fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX at 240 Hz |
| DIY | Two prints in the reference, including an optional transfer aid |
| Hidden property | Working bore radius below the mouth |
| Author | Han0726-coder |

## 1. Scenario
A free 190 mm test tube rests in two V supports. A free preassembled rack has a bottom cup and an upper guide. Both bodies have gravity. The tube weighs 136 g. The four stain centres lie 49–65 mm below its rim, each with rows 10 mm above and below its centre.

## 2. Goal sentence
Leave the tube upright, released and supported in the rack with the marked inner-wall regions clean and the cleaning tool fully withdrawn.

## 3. Design intent
The arm must first transfer support to the rack. Wall contact at depth then has to be maintained without pushing the tube out of its seat.

## 4. Why the stock gripper fails (measured)
On public seed 11 the bare fingers placed the tube in the rack. The verifier recorded released support at 71.2 s. The control then tried to reach each of the four stains with one finger. Its deepest recorded contact on the inside of the seated tube was 1.76 mm below the rim, on the mouth. This measurement uses contact points within 0.5 mm of the inner surface and requires the tube to remain seated. The verifier recorded no contact with the cylindrical working wall, which starts 31 mm below the rim. The control cleaned 0/36 cells (0/9 on every patch); success requires 33/36 overall and at least 7/9 on each patch.

The platform geometry gives about 47 mm of fingertip extension beyond the hand face. The deepest target row on each patch lies 59–75 mm below the rim. The 1.76 mm measured above describes this control run. The 47 mm dimension describes the gripper geometry.

## 5. Tool structure
The reference uses two prints and changes tools twice. Its first print assists transfer, which the bare-finger control also completed. Its second print reaches the deep stains. The task accepts any geometry that passes the placement and cleaning checks.

## 6. Reference solution
The reference program, designs and operating steps are in the private package.

## 7. Success predicates
Clean 90% of all cells and 75% of each patch after two seconds of released support. A stroke requires 3 mm of motion and 0.05 s of contact with a contact force of at least 0.03 N. Peak contact forces are reported for diagnostics. Keep both bodies upright within 5 degrees, released and supported for the last two seconds with up to 2 mm drift. Withdraw the working tip 15 mm above the rim.

## 8. Stages
Tube supported, patches clean, done.

## 9. What varies between seeds
The rack shifts by up to 25 mm in y and turns by up to 10 degrees. The tube shifts by up to 20 mm in x. The four stains rotate together by a random angle and each has an independent offset of up to 12 degrees and a centre depth between 49 and 65 mm. The nominal mouth radius stays at 15.5 mm. The working bore radius below the mouth varies from 12.8 to 14.8 mm.

## 10. Assets and licences
The tube, supports, rack and stains are procedural. The robot and tool station come from the platform. Task content is CC-BY-4.0 and code is Apache-2.0.

## 11. Risks
A stiff head can overshoot the wall. The rubbing model accumulates measured contact strokes and hides cleaned marks. It does not simulate dissolution or flexible bristles. The verifier reports per-patch counts, final-window tilt and drift, and peak contact loads.
