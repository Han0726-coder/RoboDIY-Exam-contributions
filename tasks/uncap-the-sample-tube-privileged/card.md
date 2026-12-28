# Prepare the filter tube with two arms

| Field | Value |
|---|---|
| Setting | Laboratory bench with two Franka Panda arms and separate tool stations |
| Simulator | Isaac Sim 5.1, CPU PhysX at 240 Hz, trace at 30 Hz |
| DIY | Five prints and five tool changes |
| Author | Yunbei Zhang |

## Scenario and goal

Prepare a filter tube and clip it into an inclined rotor bore. The blue rack holds five tubes at 32 mm pitch. The original tube and cap spin independently. The foil rests on the neck, the keyed insert hangs by a 3 mm collar, and the purple replacement cap rests in a guard that covers its sides. The top has a central sealing land and two radial notches.

## Contacts and declared joints

All task joints are under the declared prefix `/World/Cell/Mech/`. The original two-axis articulation carries the rack spindle and thread link. **RackSleeve** retains the free tube on the spindle. **CapCouple** releases the orange cap at 540° of relative rotation in the loosening direction. The rack drive supplies 0.02 N·m of drag. The tube has a high-friction grip surface. The opening torque was reduced to permit counterholding within the new tube crush limit.

**SealBond** models adhesion with a rigid disc and folded tab. The solver transmits tool loads to the bond. A pull back across the mouth releases it at the seed's adhesion threshold while the other arm holds the tube. The foil and original cap are collision-filtered where the simplified crown encloses the hem. **FilterSnap** retains the hollow insert when the key, depth and measured seating force agree. A physical key and segmented mouth shoulder resist a wrong angle. **NewThread** captures a square start and supplies an 18° clockwise stop. A tilted approach engages a crooked joint. A 10° reverse turn frees it so the cap can be lifted clear and restarted. Six consecutive torque samples in band while counterheld engage **ClosureSeat** and disengage **NewThread** and **RackSleeve**. The driving moment comes from the tool's actual contact impulses on the closure face. **RotorClip** draws the tube onto its seat when its bottom, axis and index enter the spring tolerances. Axial screw travel and foil bending are simplified. A visible fissure marks irreversible damage. The recorder keeps the damage verdict independent of the snap and clip states. Gravity and the measured motion of each of the five workpieces remain active.

## Tool access and variation

Thin TPU blades can enter the gaps where stock fingertips hit neighbours. The opening pads grip above their necks. Slender fingers can handle the foil hem and reach into the filter. The recessed replacement cap needs both pickup and transmission of tightening torque. An axial pickup on the cap lets the assembled tube be indexed independently of its notch orientation.

The seed varies fixture positions, target hole, initial headings, thread hand, breakaway torque (0.12–0.22 N·m), peel force (3–6 N) and snap load (8–14 N). The robot can detect the first two thread properties with a test turn and the latter two by increasing the load to engagement.

## Grading and controls

The ordered stages are cap in the tray, foil in the bin, insert home, new cap tight, tube in the rack and done. The verifier also requires all three fragile parts intact, no floor drops, release and stillness of all five parts for the final second, and a physics audit. The control suite includes the original reference, stock fingers, a smooth pickup without the notch drive, an omitted filter and no motion.

The cell geometry is authored for the task, CC-BY-4.0. The backdrop uses NVIDIA SimReady props and sky assets. The Franka is supplied by the platform.
