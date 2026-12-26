# Select five sample containers

| Field | Value |
|---|---|
| Setting / robot | Lab, one Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | One printed tool and one tool change |
| Hidden property | Independent filled mass, 18 to 32 g |
| Author | Han0726-coder |

## 1. Scenario
A full 5 × 5 rack holds 25 free containers. Each has a cylindrical body 20 mm across and 60 mm
tall. The handle on top is 15.6 mm wide, 12 mm deep and 25 mm high. Its opening is 12 mm wide,
18 mm high and 10 mm deep. Behind the front lip the ceiling rises 4 mm. A white stripe marks
the open side. Five handles are red and the rest are blue. A fixed analyzer has two gold banks
with two and three open wells respectively. Its other positions are plugged. Source and receiver
wells are 25 and 30 mm wide respectively and 45 mm deep. No retention joints or scripted
attachments are used. The platform vacuum model is available on all containers.

## 2. Goal sentence
Transfer all five red-capped containers together to the receiving rack without moving the blue-capped containers.

## 3. Design intent
Test selective handling of opposing recessed openings and simultaneous transfer to two analyzer banks. The spacing of
the samples must change during transfer. The rules leave the choice of contact, motion and assignment
to the agent. This differs from a single tube extraction against a breakable joint.

## 4. Why the stock gripper fails (measured)
On the public layout, even the narrowest projection of the five target centres spans 135.2 mm.
The stock jaws open to 80 mm. During the group attempt, the hand rose 100 mm while all five
bases stayed on the rack floor. Moving the samples individually eventually filled five wells,
but broke the 5 mm limit on height differences during transfer.

A printed control with flat tongues lifted all five together and carried them to the receiver. While it lowered
them, four tipped over onto the rack. The fifth rose about 120 mm with the hand when it withdrew. None was
seated at the end.

## 5. Tool structure
Open set. The station opening is 380 × 270 mm. Both reference runs used one print and one
tool change. The verifier checks the state and contacts of the containers. It permits any tool
or motion that meets the same conditions.

## 6. Reference solution
The private package contains the program, designs and procedure. Both public reference runs
seated all five samples. The maximum vertical spread through arrival was 0.11 mm in each run.
The same program also passed all ten additional layouts tested.

## 7. Success predicates
Scoring uses the simulator record at 30 Hz. The vertical axis is world +z. Bottom and top centres are
the centre of the circular base and the centre of the flat cap roof, respectively. Every recorded row counts,
including the final hold.

- All 25 containers start upright at their assigned well centres, with top and bottom centres within
  2.5 mm of their seated reference points. Throughout the run, both ends of each blue container
  must stay within 4 mm in 3D of their respective reference points. Rotation about their own vertical axis is allowed.
- Transfer the five red containers together. They must first clear the source deck with all five
  bottom centres above deck level. They must also arrive together above five different receiving wells,
  in any order. A bottom centre is aligned when it projects within half the receiving well width of a
  well centre. Arrival is the first row of the final uninterrupted alignment of all five with distinct
  wells, starting above deck level. The two decks are at the same height.
- From the start through arrival, the highest and lowest red bottom centres must differ by at most 5 mm.
  From clearance through arrival, all five must stay above deck level and must not be set down en route.
  A set-down is a recorded row where a red container meets the stillness limits below and touches
  another surface without a connection to the robot, directly or through other red containers. For this
  check, a connection means positive recorded contact with the arm or tool, or a vacuum seal. Contacts
  between red containers can transmit that connection. After arrival, lowering need not be synchronous.
- For the entire last second each red container must occupy a different receiving well, in any order.
  Its bottom centre must be within 7.5 mm horizontally of the well centre and within 1 mm vertically of
  the well floor. Its axis must be within 5 degrees of upright.
- During that same second, release all 25 containers. No attached part and no robot or tool contact
  above 0.17 N with a container (just under the weight of the lightest one). This is a release check only.
  Each container must move at most 3 mm/s and rotate at most 0.05 rad/s. Both speed checks use the distance
  and shortest rotation between consecutive recorded poses divided by elapsed time. Gravity and rigid body
  physics remain active.

## 8. Stages
Five clear together, five seated, done. The final stage requires every predicate, including physical integrity.

## 9. What varies between seeds
The five selected positions span the two grid axes, including an interior sample.
Grid pitch is 47–48 mm. The two receiver banks are separated by a 35.5–36 mm or 57.5–58 mm gap. The split can
run in either direction, and the bank with three open wells can lie at either end. Both rack
centres vary. The handle openings face opposite ways on the two sides of the split. Individual fill masses range from 18 to 32 g and are hidden in both modes.

## 10. Assets and licences
New racks and samples under CC BY 4.0. Room, visual props, bench and lighting adapted from RoboDIY Exam
tube-from-the-full-rack, CC BY 4.0, with a narrower bench and wider tool station. The platform supplies
Franka, SimReady stool and bin and the surgery HDRI from its simulator image.

## 11. Risks
A handle can obscure nearby caps. A successful lift alone does not establish that the
containers will stay aligned when the spacing changes or that all five will release cleanly.
The printed control illustrates this risk at the receiver.
