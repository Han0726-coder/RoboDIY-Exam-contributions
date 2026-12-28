# Route six sample balls

| Field | Value |
|---|---|
| Setting and robot | Industrial bench with two Franka Panda arms |
| Simulator | Isaac Sim 5.1 with PhysX 5 at 240 Hz |
| DIY | Two prints and two tool changes in the private reference |
| Hidden properties | Individual slide damping and ball friction |
| Author | Han0726-coder |

## 1. Scenario
A grading bench releases six colored material samples together. Each receiving well is reserved for
one sample. Mixing the samples or sorting them again after landing invalidates the batch.
Each ball is 18 mm in diameter and weighs 8 g. Each 105 g cassette carries a 61 × 28 mm plate.
The paint on the front repeats the initial ball colors for the main camera. It has no collider.

## 2. Goal sentence
Send all six sample balls into the wells of their own colors in one gravity-fed batch.

## 3. Design intent
Three independent cassettes each carry two adjacent samples. A narrow upper slot shows their
colors and retains the balls. A rigid link connects each bronze plate to its orange handle. Three
unpowered prismatic joints at `/World/Cell/Carriage/Draw0`, `Draw1` and `Draw2` allow 34 mm of travel
toward −y. A fixed backstop closes the rear of the three pockets. A ball loses support as its plate retreats. Rotational damping of 9 per second represents
rolling losses. No controller moves a sample or triggers another plate.

## 4. Stock gripper comparison
The handles are staggered across a span of 128 to 134 mm. The middle one projects the most or
the least. Pulling one does not release the other two. With the other arm occupied below the rack,
the stock fingers can draw successive handles, but the first pair falls while the others wait.
Even if the releases coincide, the two pads cannot independently redirect six simultaneous falls
spanning 160 to 167.5 mm. Drawing the handles alone sends the samples between the banks.

## 5. Tool structure
The upper operation needs coordinated motion at separate contact points. The lower one needs
different directions and ranges across a row of falling samples. Neighboring samples trade order
within the same bank. Direct paths cross in plan view and the frame has a transverse tie on the
−y side. The samples have finite diameters and occupy the gap at nearly the same time.

## 6. Reference solution
The reference and comparison programs are in the private package.

## 7. Success predicates
At 30 Hz each trailing edge must reach the row of centers by the first crossing below its own
plate by either sample of that pair.
All six must make this crossing within 0.20 s of the first and clear the outlets no later than the
first arrival below rim level. All centers must cross below the rims within 1 s of the first passage
below the plate. Once below the plate, no center may rise more than a radius from its running minimum.
From first arrival below rim level each center must remain below the rim in its matching opening.
During the final 1 s the centers must stay one radius above the well floors within 1.5 mm.
No positive arm or tool contact or attachment may remain on a moving part. Every moving part must
stay within 5 mm/s and 0.10 rad/s. All nine parts remain dynamic under gravity with just the declared
slides, no pose writes after reset and trace gaps at most 0.040 s.

## 8. Stages
The three gates have reached the center line. All six samples have cleared their plates within
the release window. All six have entered their matching wells in a single descent. The final
stage requires stable placement, hands off and an intact physical record.

## 9. What varies between seeds
The rack center ranges from 405 to 443 mm in x and −13 to 13 mm in y. The cell pitch spans
32 to 33.5 mm. Handle offsets along −y are 86, 132 and 178 mm in varying order with up to
3 mm of variation each. The center handle is either the closest to the row or the farthest.
The sample colors are shuffled. The two outer pairs share a bank and the middle pair lands in the opposite bank.
The bank assignment can reverse. Each pair of wells has its x coordinates 22.5 mm either side
of its feeder midpoint. Its offsets from the row are 40 and 60 mm with up to 2 mm variation.
Either well may be farther away. Each opening is 38 by 36 mm.
The hidden slide damping varies from 7 to 15 per second. Ball friction ranges from 0.14 to
0.26 static and 85 percent of that dynamic.

## 10. Assets and licences
The workcell and lighting adapt [Yunbei Zhang's pull-bushing-with-two-arms](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/pull-bushing-with-two-arms-standard)
and the contributor's align-and-insert-pin bench under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
The feeder, balls, wells and scoring are original. Only bundled platform assets are used.


## 11. Risks
A sample may strike a rim or rebound after a poor landing. Two trajectories can intersect. One slide can lag the others under
uneven contact. These events count under the same measured criteria as any other motion.
