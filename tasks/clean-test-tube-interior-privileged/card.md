# Clean the inside of a test tube

## 1. Scenario
A free 190 mm test tube rests in two V supports. A free preassembled rack has a bottom cup and an upper guide. Both bodies have gravity. The tube weighs 136 g. The four stained areas are 40–60 mm below its rim.

## 2. Goal sentence
Leave the tube upright, released and supported in the rack with the marked inner-wall regions clean and the cleaning tool fully withdrawn.

## 3. Design intent
The arm must first transfer support to the rack. Wall contact at depth then has to be maintained without pushing the tube out of its seat.

## 4. Why the stock gripper fails (measured)
The proposed limitation is access to the band inside a narrow tube. The stock control attempts a transfer and probes four sides of the opening. Measurements on the current platform are pending.

## 5. Tool structure
Two printed tools, two tool changes. The task accepts any tool geometry that satisfies the physical checks.

## 6. Reference solution
The reference program, designs and operating steps are in the private package.

## 7. Success predicates
Clean 90% of all cells and 75% of each patch after two seconds of released support. A stroke requires 3 mm of motion and 0.05 s of contact with a contact force of at least 0.03 N. Peak contact forces are reported for diagnostics. Keep both bodies upright within 5 degrees, released and supported for the last two seconds with up to 2 mm drift. Withdraw the working tip 15 mm above the rim.

## 8. Stages
Tube supported, patches clean, done.

## 9. What varies between seeds
The rack centre shifts by up to 5 mm in y and the tube centre by up to 4 mm in x. The nominal mouth radius stays at 15.5 mm. The working bore radius below the mouth varies from 12.8 to 14.8 mm.

## 10. Assets and licences
The tube, supports, rack and stains are procedural. The robot and tool station come from the platform. Task content is CC-BY-4.0 and code is Apache-2.0.

## 11. Risks
A stiff head can overshoot the wall. The rubbing model accumulates measured contact strokes and hides cleaned marks. It does not simulate dissolution or flexible bristles. Multi-seed contact, bare-finger reach and force margins need physical verification.
