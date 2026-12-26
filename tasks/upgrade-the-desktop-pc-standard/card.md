# Desktop PC upgrade: side panel, graphics card and SSD

| Field | Value |
|---|---|
| Setting | Electronics service bench |
| Robot | One fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1 with PhysX CPU dynamics at 240 Hz |
| DIY | Five printed tools, nine tool changes, five prints allowed |
| Author | Yunbei Zhang |

## Service bench

The 260 × 360 × 135 mm steel case supports a 250 × 350 × 3 mm, 330 g panel on a ledge. The panel has 1.3 mm of play at the foot of the sloped recess and a 60 × 25 mm paper label. The camera shows both captive slotted heads at the panel edges. The simulator checks the seal around the entire vacuum lip, including contact with the paper.

Each 320 g card has a 150 × 100 × 34 mm envelope and a 1.6 mm connector tongue offset to one side. The shroud leaves space for the SSD below it. The guards leave 7 mm on either side at the grip position. At the end of the slot the guide opens into a 12 mm gap. Its latch lies 60 mm below the top of the card. Two rests in the red tray support the removed card upright. The replacement starts on a carrier with a slot for its tongue and two feet under its shroud.

The 17 g SSD is 22 × 80 × 3.5 mm. Two inclined saddles support it at the ends and leave access to its edges. The socket accepts the gold edge at 20–25°. The opposite end lands on a standoff. The case, motherboard, coolers, socket guides, trays and board bodies have contact geometry. Labels, package markings, fan hubs and ventilation details provide visual cues.

## Declared mechanisms

All task joints are under `/World/Cell/Mech/`. Ordinary rigid parts retain gravity. Changes of constraint are triggered by measured joint or part positions.

- **Screw0 and Screw1** are revolute articulations with independent handed travel stops and 0.35–0.50 N·m of capped friction. Passing 86° on both cams releases **PanelClamp**. Returning both within 12° while the panel is seated closes the clamp; the verifier asks that each was turned home over the seated panel.
- **LatchSlide** guides a spring-loaded button over 3.5 mm. Its collider is drawn 0.2 mm smaller and has a rest offset of 0.2 mm, so that the solver does not throw a narrow pin off it. At 2 mm travel the 4–8 N spring goes over centre. **OldLatch** opens and the button stays down until a replacement seats.
- **SlotFriction** resists upwards motion with a capped velocity drive of 15–30 N until the tongue clears. Tilting more than 8° while still in the connector raises resistance to 200 N. Rails guide the tongue.
- **M2Socket** engages the SSD as a revolute bearing at its gold edge when the edge comes to rest within 2 mm of the seat, or passes within 0.75 mm of it, at the specified angle and square to the socket within 3°. The bearing sits where the edge is, at most 1.3 mm from the seat. A lower lip with a ramp carries the edge at seat height, and an engaged board stays up at its slant. Its torsion spring opposes approximately 3–6 N at the tail. At 0.55° from flat, or below, **SSDClip** holds the seated pose.
- **NewContacts** supplies a hidden 12–23 N at the bottom of the last 4.5 mm of insertion. When the connector is home and square against that force, **NewLatch** holds the card and the retention button returns. **ButtonDetent** catches it within 0.1 mm of the upper stop.

## Verification and controls

The verifier checks the eight operations in order, load limits, floor contacts, and the last second of released, stationary assembly. On every part but the SSD the smaller of the vertical contact load and the net wrist force counts, as a 0.1 s median; on the SSD the contact load itself counts. It measures the downward wrist angle during contact with the SSD (3° allowance). It projects the old shroud's corners into the tray footprint and checks the SSD, latch, replacement and panel independently. The 30 Hz record includes the two cam angles, board pose errors, engagement states and vertical contact loads.

The stock fingers meet the surface around each recessed fastener and cannot pinch the sheet. A plausible thicker driver bottoms out on the two lands beside the slot. The no-operation control leaves both cams closed.
