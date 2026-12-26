# The scene module (`environment/sim/task/scene.py`)

A task's scene module tells the platform's simulator library (`platform/sim/robodiy_sim`) what to build and what to
record. It never says how to solve the task. The platform imports it in the robot service (the task's `sim`
container), which builds the scene of the episode's seed and runs the live episode; the verifier reads only the record.

The library does everything else: the Franka Panda and its stock fingers, the tool station and the printer's mounts,
the robot API and its service, physics stepping (PhysX 5, CPU dynamics at 240 Hz, TGS), the cameras and their depth
images, the wrist force/torque sensor, the recording and the video.

## Required names

| Name | What |
|---|---|
| `TASK_ID`, `TITLE`, `GOAL`, `LEVEL` | the task's id (its folder name), the title shown in videos, the goal sentence (as in instruction.md), easy / medium / hard |
| `TOOL_NAMES` | `{"T00": "stock fingers"}` |
| `Q0` | the robot's start pose: 7 arm joints and 2 finger joints (rad, m) |
| `MAIN_CAM`, `PIP_OFF`, `PIP_FOCAL` | the video's wide camera `(eye, target, focal_mm)`; the close-up camera's offset from what it follows, and its focal length |
| `PARTS` | `{name: prim path}` of every workpiece the recorder tracks (pose, velocity, contacts) |
| `SEALABLE` | `{name: bool}`: may a vacuum cup seal on the part |
| `DECLARED_JOINTS` | path prefixes of the declared mechanisms (hinges, springs): list the root prim of each, for example its articulation root. A joint is declared when its path starts with one of them. The integrity audit lists every joint that references a part (`PARTS`); `verify.py` fails an undeclared one. Joints of a fixture that never references a part are listed too, so the card and the review can name them |
| `make_spec(seed, variant=None)` | the scene of a seed, as JSON data. Everything that varies comes from `np.random.default_rng(...)` seeded by the seed; nothing else may vary. Hidden quantities are in the spec too, listed under `"hidden"`. The platform reads these entries: `"seed"`; `"robot_base"` `[x, y, z]` (m); `"clear_top_z"`, a height (m, world) above every fixture and workpiece, where the arm may change its posture; `"station"` `{"center_xy": [x, y], "top_z": z, "opening": [0.25, 0.15], "depth": d}` (m; the opening's size along world x and y) |
| `workspace(spec)` | TCP bounds `{"x": [lo, hi], "y": ..., "z": ...}` the API enforces (copy them to `[metadata] workspace_bounds`) |
| `build_scene(A, spec, backdrop=True)` | author the cell with the helpers below: floor, bench, `S.add_station(...)`, fixtures, workpieces. `backdrop=True` adds the visual-only room (no collision) |
| `add_lights(A, spec)` | the lights (`S.add_rect_lights`, an optional HDRI dome) |
| `privileged_observation(env)` | what `observe()` adds in the privileged mode (`{"objects": ..., "fixtures": ...}`): part poses and sizes and fixture geometry. Never a hidden property |
| `name_of(prim_path)` | the name of a static collider in the contact log (`"bench"`, `"housing"`), or `None` (the raw prim path is used). See the contact names in [task-format.md](task-format.md#the-episode-record) |
| `extra_state(env)` | `{key: number}` recorded in every trace row for `verify.py` (a measured force, a joint angle), or `{}`. Take poses from `env.part_state(name)` or a prim view, here and in `on_contact`, not from USD: while an episode runs, the stage is brought up to date only before a picture |
| `public_inventory(open_set=True)` | the tools `inspect_tools` lists: the stock fingers T00 and the printer |

## Optional names

| Name | What |
|---|---|
| `CAMERAS(spec)` | the cell's fixed cameras `{name: (eye, target, focal_mm)}` the agent can look through (640 × 480, RGB and depth); place them as a real cell would have them, not following the seed. Default: the wide camera and a side view. The wrist camera on the hand is always added |
| `post_build(H, spec)` | called after the robot is built, with the build handles (for example to add a second arm) |
| `BIMANUAL = True`, `Q0_LEFT` | a two-arm task (with `[metadata] arms = 2`): `post_build` calls `bimanual.add_second_arm(H, spec, task)`, which adds the left arm at `spec["arms"]["left"]["base"]` with its own tool library and its own tool station (`spec[spec["arms"]["left"]["station_key"]]`); `Q0_LEFT` is its start pose. The agent selects the arm its requests drive with `use_arm("right" \| "left")`; its contact names are `robot:L.<link>` and `tool:L.<tool>`; the left wrist camera is `wrist_left` |
| `on_contact(env, n0, n1, points, friction=())`, `on_contact_wants(n0, n1)` | a per-step contact hook (for example to measure the load on part of a workpiece); `on_contact_wants` filters the pairs it receives. It is asked once per pair of names and the answer is kept, so it may depend on the names only. The points are those of the start of the physics step, `env.part_state` gives the pose after it: on a part that the hand carries at 0.25 m/s the two are 1 mm apart. Leave that much room when you tell the regions of a part apart, or go back by `linvel` / 240 |
| `FRICTION_ANCHORS = True` | also pass friction impulses to `on_contact` |
| `FAST_CONTACTS` | on for every task since platform 0.5.0 (the faster contact path). `IK_SMOOTH` has no effect any more: a straight move is planned before it starts and never jumps to another arm configuration |
| `hud(env)` | a line of measured values, kept in the video's frame log (the current video style does not draw it) |
| `pip_focus(env)`, `pip_offset(spec)` | where the close-up camera looks, and from where |
| `FOOTER`, `INTRO_LINE` | what is declared or assumed, and the task's setup, in one line each (kept in `task_meta.json`; the current video style does not draw them, so `card.md` is where a mechanism is declared) |

## OmniGibson tasks

A task with `[metadata] simulator = "omnigibson"` happens in a house of BEHAVIOR-1K (OmniGibson 3.9.2, in the
platform image). OmniGibson loads the house and the BEHAVIOR objects the task names; everything else is the same as
in every other task: the Franka with its tools and printed designs, the task's own parts (`build_scene` with the
helpers below), the robot service, the record, the verifier, the video. The scene module also defines:

| Name | What |
|---|---|
| `OG_SCENE(spec)` | the house: `{"scene_model": "Beechwood_0_int", "load_room_instances": ["kitchen_0"]}` (optionally `load_object_categories` or `not_load_object_categories`, and `remove_objects`: names of house objects to take out, such as a chair in the robot's way). Loose furniture of the house of 10 kg or more comes to rest on the floor in the first second and stands still from then on (kinematic); lighter things and what has doors or drawers can move |
| `OG_OBJECTS(spec)` | BEHAVIOR objects to add: `[{"name", "category", "model", "position", "orientation" (x, y, z, w), "scale", "fixed_base", "mass", "part"}]`; `mass` (kg) replaces the dataset's density; with `part` (the default) the object is a workpiece: its root link joins `PARTS` and its contacts are reported |
| `spec["robot_base_quat_wxyz"]` | the arm's base orientation (a house is not built around +x). `move_hand` accepts a yaw within 170° of the robot's heading, and the arm's routes round its base and to the tool station are taken about `spec["robot_base"]` |

The house is the backdrop (no `add_backdrop`); `add_lights` may add nothing. The BEHAVIOR-1K dataset is not in the
image (its licence forbids redistribution): each host downloads it once, `robodiy platform data behavior <dir>`, and
exports `ROBODIY_BEHAVIOR_DATA=<dir>`; the task's compose file mounts it read-only.

## Helpers (`from robodiy_sim import author as S`)

`A` is the authoring context passed to `build_scene` (`A.stage` is the USD stage).

| Helper | What |
|---|---|
| `A.mat(name, color, rough, metal, emissive=None)`, `S.textured(A, name, color_path, ...)` | visual materials |
| `A.pmat(name, mu_s, mu_d)` | a physics material |
| `A.box`, `A.prism`, `A.hull`, `A.mesh`, `A.xform` | geometry (visual) |
| `A.collider_box`, `A.make_collider(prim, pmat)`, `S.ring_colliders`, `S.cone_ring_colliders` | static colliders |
| `S.rigid(A, path, xyz, yaw_deg, mass)` | a dynamic rigid body (a workpiece, or the moving link of a declared mechanism) |
| `S.add_station(A, spec, ...)` | the tool station; `spec["station"]` gives its place |
| `S.add_ref_prop(A, path, url, xy, yaw)` | a referenced USD prop (visual) |
| `S.add_rect_lights(A, rects, target, dome=(hdri, intensity, rotation))` | lights |
| `S.ROOT` | `/World/Cell`, under which every task prim lives |
| `S.TEX`, `S.SKIES`, `S.SIMREADY`, `S.ISAAC_ROOT`, `S.GENERATED` | asset roots inside the image (CC0 textures, NVIDIA skies and SimReady props, procedural images) |
| `from robodiy_sim import paths` | `paths.ROBODOJO` (RoboDojo assets), `paths.ASSETS` |

Only assets in the image may be used ([platform/assets](../platform/assets/)): a scene must build with no network.
To add an asset, add it to `platform/assets/` in a platform pull request.

## Rules

- Gravity stays on for every workpiece. No welds, pose writes, kinematic parts or hidden attachments during an
  episode; the integrity audit (`audit.json`) records every part and every joint that references one.
- Every mechanism that is not plain contact physics (a spring-loaded press fit, a detent) is declared: its root prims
  in `DECLARED_JOINTS`, and a description in `card.md` (the site shows the card with the video).
- The scene is a pure function of the seed (put the seed in the spec as `"seed"`); the verifier refuses a record of
  another seed.
- What the instruction says is hidden is never in `privileged_observation`: the robot service reports only the
  platform's robot state and sensors, plus `privileged_observation` in the privileged mode.

## Thin and round colliders

PhysX builds a convex hull with a tolerance of 0.0007 in the units of its points, and with at most 64 corners, 64 faces and 32 corners in a
face. For a mesh written in metres that means:

- A hull thinner than 0.7 mm would become up to 0.7 mm thicker. The platform prevents that for every convex mesh collider under `S.ROOT` that
  is thinner than a millimetre when the scene is built (`S.exact_thin_hulls`). For one that you make later, call `S.exact_hull(mesh)` before
  `A.make_collider`.
- A round hull loses the corners that stand out by less than 0.7 mm: a pin of 8 mm becomes an octagon, 7.4 mm across its flats. If a fit
  depends on it, call `S.exact_hull(mesh)` too.
- A hull with too many corners or faces grows, by about 1 % of its radius: give a round collider at most 30 corners in a ring.

Measure a fit with the parts in the simulator, not on the drawing.

A ring of many hulls (the rim of a dome, the lip of a lid) that stands on a part which can move creeps by itself, by up to 4 mm a minute: the load jumps
from one hull to the next. Let it stand on three or four of them, 0.1 mm lower than the rest.

## Joints that let go

A `FixedJoint` with a `breakForce` is a simple model of a grip, a clip or a spot of glue. PhysX has a trap there:

- **Set `breakTorque` to 1e6**, so that the force limit alone decides. If the world is the joint's first body (no `body0`), PhysX compares `breakTorque`
  with a torque about the world's origin, not about the part: a joint 0.5 m from the origin with `breakTorque` 0.2 N m lets go at about 0.2 N,
  whatever `breakForce` says. If a torque has to decide, make the part `body0`, put the joint's frame at its centre of mass, and measure.
- **Measure the pull that frees the part**, in a short test that pulls the way an agent would: the event `joint_broke` in `events.json` says when it lets
  go, the contacts of the tool say with what force. That is the number the instruction may give.

## Soft parts

A button, a lever or a clip on a spring gives way so softly that a narrow flat tool sinks some hundredths of a millimetre into its box before it feels
a force. PhysX then sometimes takes the short way out for the one to the side and throws the tool off with 15 to 60 N. Draw the collider of
such a part 0.2 mm smaller all round and give it a rest offset of 0.2 mm (`PhysxSchema.PhysxCollisionAPI(prim).GetRestOffsetAttr().Set(.0002)`,
contact offset 1 mm): it is felt where it is drawn, and the two never overlap. Printed tools have such a rest offset themselves; the stock
fingers, and your parts among each other, have none. Press the part 40 times at different places with a pin of 3 to 5 mm and watch the sideways force.
