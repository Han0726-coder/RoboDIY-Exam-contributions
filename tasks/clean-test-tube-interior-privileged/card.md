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
The gate stock control seated the tube at 71.2 s on public seed 11. It cleaned 0/36 cells. Its deepest **contact** on the inner surface while seated was 1.76 mm below the rim. We measured **fingertip insertion** separately with a bare finger centred in the opening. This control seated the tube, lowered the finger until contact blocked the descent, then attempted an axial stroke and withdrew.

| Seed | Working bore diameter | Deepest observed fingertip below rim | Depths of the four patches’ deepest rows | Cleaned |
| --- | ---: | ---: | ---: | ---: |
| 11 | 28.01 mm | 29.59 mm | 61.08–73.85 mm | 0/36 |
| 36 | 29.18 mm | 29.74 mm | 61.27–73.01 mm | 0/36 |

We reconstructed the stock collision mesh from the recorded hand pose and finger joints in the moving tube frame, counting interior vertices only while the tube satisfied the seating checks. In both scenes the finger entered the tapered section. Descent stopped before the cylindrical working wall at 31 mm. The stock finger widens towards the carriage. The nominal 47 mm extension past the hand face describes the gripper geometry. Even that length falls short of the deepest row on every patch tested. A separate seed 40 attempt stopped during transfer and supplies no reach measurement.

A wrong-tool control on seed 11 used a 36 mm diameter brush head at the 31 mm mouth. It completed placement, stopped on contact during the cleaning approach, and cleaned 0/36 cells.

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

On seeds 21–40, the same reference cleaned 36/36 cells in every scene, with 9/9 on each patch. That leaves three cells above the overall threshold and two above the per-patch threshold. Across the 20 final two-second windows, tube tilt was at most 0.006° and tube drift at most 0.012 mm. Rack tilt stayed below 0.000003° and drift below 0.00020 mm. The limits are 5° and 2 mm for each body. Peak inner-wall loads ranged from 0.519 to 1.218 N. The verifier records these loads as diagnostics.
