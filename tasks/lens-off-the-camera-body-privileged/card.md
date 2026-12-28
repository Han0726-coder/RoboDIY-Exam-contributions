# Service the camera mount

| Field | Value |
|---|---|
| Setting | Two Franka arms at the maintenance bay ESD bench |
| Simulator | Isaac Sim 5.1, PhysX, 240 Hz physics, 30 Hz record |
| Tools | Four prints, five changes including return to stock fingers |
| Author | Yunbei Zhang |

## Scenario and intent

A mirrorless body on a fixed foam cradle retains the original recessed release button and captive lens. Inside the 48 mm optical well, a 34 × 24 × 1.5 mm focusing screen rests on two rails above a mirror. A metal tab projects through a notch. Two spring tongues cover the opposite edge. The small work area requires simultaneous clearance for the holding and lifting hands. The old lens pad, empty case, fresh screen tray, replacement lens stand, alignment dots, shutter collar and two indicator lamps are visible.

## Physics and declared mechanisms

All movable components are gravity-enabled. The screens, holders, mirror, tab, tongues, flange and guide ring have physical contact geometry. Nothing attaches a screen to a hand. Under the declared joint root `/World/Cell/Mech/`:

- The existing bayonet allows 0–60° of twist. The 2 mm release and 8° bypass switch its drive from locked to the seed's 0.20–0.40 N·m resistance. From 58° it breaks free. The 3 mm release button uses the existing hidden 2–4 N/mm spring.
- Each bail tongue slides 0–6.5 mm along its guide. Their springs together exert 3–6 N at 4.5 mm. Their positions and the two arms' actual contacts establish concurrent engagement.
- A second bayonet guide engages at the marked seated pose with the screen flat and bail closed. A capped angular drive resists clockwise motion by 0.5–1.2 N·m. A cam depresses the release plunger until the 59–60° notch retains the lens. Axial moment is measured from normal and friction impulses on the installed barrel.
- The shutter travels 2.4 mm. Its drive changes slope continuously at the hidden first pressure point. Amber indicates the first-contact force band. A timed hold and release lights the green lamp. The second point and overload limits are recorded separately from mechanical progress.

## Evaluation

Old lens on pad → old screen in case → fresh screen flat → bail closed → new lens locked → shutter test passed → done. The verifier also requires both concurrent screen crossings, the final serviced state, the original lens's release and stillness, no original lens drop, dynamic-body integrity, and intact release button, optical surfaces, bayonet and shutter. All tolerances and irreversible limits appear in the instruction. Contact loads are judged on a three-row median.

## Variation and assets

The seed varies the body and pad locations, replacement orientation, spring forces, shutter points and turning resistances. Camera fixtures and workpieces are authored geometry (CC-BY-4.0). The maintenance bay, two robot stations, SimReady shelving and totes, Poly Haven CC0 warehouse sky and platform Frankas are carried forward from the original scene.
