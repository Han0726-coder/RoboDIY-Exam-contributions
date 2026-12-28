# Run a spectrometer measurement

| Field | Value |
|---|---|
| Setting | Laboratory bench, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX at 240 Hz, record at 30 Hz |
| DIY | Four printed designs, eight tool changes |
| Author | Yunbei Zhang |

## 1. Scenario

A spring-latched lid covers a deep sample port. A quartz blank occupies the holder, a filled sample stands in the four-well rack, and a loose PTFE stopper rests beside it. A red method card specifies a numbered filter. The start switch sits below the instrument face.

## 2. Goal sentence

Exchange the blank for the sample, seal it, select the method filter and start the measurement.

## 3. Design intent

The sliding socket and recessed release rail require two simultaneous contacts. Extracting the spring-held blank by friction risks an excessive squeeze. The open sample must follow its gripper below the instrument face without spilling. The overflow capillary at one rim corner must enter the single relief in the seal collar. A wrongly clocked plug bears on a glass tip before its load reaches the main rim. The switch can crease from excess travel after electrical make at a force well below its gross overload rating.

## 4. Why the stock gripper fails

Its fingertips cannot enter the latch slot, the 10 mm cell mouth or the button pinhole. A grip outside the sample stops at the 14 mm holder opening. Depressing the latch alone leaves the cover in place.

## 5. Tool structure

Open-set stock fingers and a printer. The reference uses a two-tine lid key, opposed lifting toes, an inside-grip finger pair and a slender pin. The inside-grip pair also carries the stopper by its post. The pin can survey the four rim heights, work the dimples and operate the switch.

## 6. Reference solution

The private reference derives the transfer poses from observations, advances into resistance by small increments and reads the detent display and lamps. Each print costs 60 simulated seconds. The four-design cap matches the reference.

## 7. Success predicates

The record must show the ordered cycle, final green lamp and a released, still assembly for the last second (less than 1 cm/s and 0.1 rad/s, robot contacts at most 0.25 N). The blank must be within 2 mm of its rack axis and 1 mm of the floor, tilted under 4°. The sample must be within 2 mm of the holder axis, from −0.5 to +1 mm of its floor, tilt below 3° and beam error at most 10°. The relief must face the intact overflow vent within 8°. The stopper must have clicked, taken up at least 2 mm, be within 1.5 mm of centre and 1 mm of the rim, and tilt at most 4°. The chosen filter must settle within 3°. Lid end tolerances are 2 mm, returned latch travel at most 1 mm. Start requires 2.0 continuous seconds with the switch active and the assembly correct.

Independent inspections reject sample tilt over 12°, a descent above 5 cm/s (blank anywhere, sample inside the holder), cell–room-floor contact, blank jaw load above 20 N, seal load above 30 N or switch load above 15 N. Inspection also rejects a vent contact above 3.0 N and more than 0.45 mm of loaded switch travel beyond electrical make. The switch travel uses a three-row median with unloaded rows zeroed (robot push at most 0.25 N). Force limits use three-row rolling medians of net pushes. The blank contact hook separates the two jaw impulses in the hand frame before adding their magnitudes. Failure of inspection preserves credited assembly stages.

## 8. Stages

Lid open → blank in the rack → sample seated → stopper home → filter set → lid latched → measurement started → done.

## 9. What varies between seeds

The rack and instrument poses, sample start well and orientation, and method number vary. Hidden quantities are the overflow vent corner (four possible orientations), the seat depth (rim 4–10 mm below the face), blank release force (4–8 N), PTFE seating load (6–12 N), filter detent torque (0.15–0.35 N·m) and switch threshold (3–7 N), spring and recess depth. The blank hangs on its leaf at a height independent of the holder floor.

## 10. Assets and licences

Authored bench, instrument, workpieces and rack, CC-BY-4.0. Laboratory backdrop assets and platform Franka are inherited from the original scene. The indoor HDRI is from Poly Haven, CC0.

## 11. Risks and declared mechanisms

The small rigid parts use increased mass and inertia for contact stability. Colliders model the wells, returns, rail teeth, socket, dimple walls, pinhole and cell walls. All mechanism joints are under /World/Cell/Mech. CoverSlide guides the lid. LatchSpring returns its toothed rail. BlankLeaf yields under pull and disengages at its seeded load. StopperSeal models the collar’s short axial compression and change in rest length after the click. WheelDetent is a revolute spring whose equilibrium advances every 30°. ButtonSpring guides the start switch. Its make travel is the seeded actuation force divided by stiffness, measured from the gravity-loaded rest position. VentBond fixes the instrumented glass lip to the cell so that its contact load is measured independently. A sustained overload removes the protruding fractured lip from collision and view and latches the inspection failure. The sample and the rest of its rim continue to collide normally. The electrical hold timer and display read these physical states. No arm attachment or vacuum seal moves a workpiece. Breakage and spillage are irreversible grading flags; the vent tip disappears when chipped, and the scene omits loose glass fragments and fluid dynamics.
