# tk_build — a TotK-style building system for any RigidBody3D

Two pieces, both working on plain `RigidBody3D`s (no custom body type, no setup on the bodies):

- **`UltraHand`** (`hand/ultra_hand.gd`, GDScript): the hand. Grab, carry, rotate, glue with face/axis snapping, unglue, blueprints.
- **`BondServer`** (`native/src/bond_server.cpp` in the source repo, GDExtension): the physics shortcut that makes 1000-part builds cheap (`max_parts`, default 1000).

```
addons/tk_build/
  tk_build.gdextension   loads bin/ (BondServer)
  bin/                   the built library, from native/build.sh
  hand/                  UltraHand
  fx/                    UltraHandFx, GooMesh, its shaders and default materials
  devices/               TkDevice and the Zonai devices
```

## Using it in another project

1. In this repo, run `native/build.sh` (add `--release` for exports). It clones godot-cpp on first run and
   writes the library into `addons/tk_build/bin/`. Build on each platform you ship; `bin/` is not committed.
2. Copy `addons/tk_build/` into your project's `addons/`. There is no plugin to enable: the extension loads
   itself and every class (`UltraHand`, `UltraHandFx`, `BondServer`, the devices) is a global `class_name`.
3. Add a `BondServer` and an `UltraHand` to your scene and drive the hand from your own input
   (`demo/build_hand.gd` is a full example). Nothing in the addon reads `InputMap` except
   `SteeringStick.read_input`, which is off by default and uses `move_forward/back/left/right`.

Requires Godot 4.7 (the demo and tests run on Jolt Physics). Keep your player's `CharacterBody3D` on its own collision layer
(see "Vehicles and riding").

## Tests (from the repo root)

```
native/build.sh                                                     # godot-cpp on first run
godot --headless --path . --script res://tests/test_bond.gd         # 26 checks: welding, unbonding, the caps, refreshing shapes
godot --headless --path . --script res://tests/test_articulation.gd # 78 checks: hubs, joints, limits, lead_body, forces, contacts
godot --headless --path . --script res://tests/test_devices.gd      # 8 checks: wheel, fan, stabilizer
godot --headless --path . --script res://tests/test_devices_more.gd # 32 checks: the rest of the Zonai set
godot --headless --path . --script res://tests/test_ultra_hand.gd   # 17 behaviour checks
godot --headless --path . --script res://tests/test_ride.gd         # 37 checks: getting on, riding, flying, the seat, cars, the Mk2
godot --headless --fixed-fps 60 --path . --script res://tests/bench_1000.gd -- weld  # or -- hubs, -- joints
```

A new script with a `class_name` is unknown to the tests until the global class cache is rebuilt: run
`godot --headless --editor --quit` once in the project root after adding one.

## The shortcut: weld, don't joint

A glued build is supposed to be rigid. So the BondServer does not simulate it as N bodies and about 3N fixed
joints. A solver can only approximate those joints, and long chains of them sag and jitter. Instead, each connected group of parts is **one `RigidBody3D` (an "Assembly")** that carries every part's
collision shapes:

- The parts' own bodies leave the physics space. Their nodes stay where they are in the tree, with their meshes and
  scripts, and are moved to follow the assembly only when it moves. A sleeping build costs nothing.
- Mass is the sum of the parts' masses and the centre of mass is their weighted average. Inertia comes from the
  compound shape.
- A hit on an assembly maps back to its part through `part_from_hit(collider, shape)`. The shape owners'
  owner object *is* the part.
- Unbonding dissolves the assembly and regroups what is still connected. Each piece keeps the velocity its
  point had, so a spinning build that breaks flies apart correctly.
- A part whose shapes or mass changed while welded is re-copied by `refresh_parts([part, ...])`: one rewrite per
  island however many of its parts are listed, mass and centre of mass recomputed, velocity and spin kept. It
  returns the number of islands refreshed. A lone part refreshes nothing: its own body is already current.
- Assemblies are filled while **outside** the scene tree, so the engine builds the compound once per weld
  instead of once per shape. `bond_all()` adds any number of bonds and welds each group once (union-find
  for the cap).
- The glue search does not query 1000 parts. It runs one box query over the whole build, ranks parts by
  cached AABBs, then probes only the 4 nearest parts, plus a single test motion of the whole body.

Measured on a 10×10×10 cube of crates with 2700 bonds (`tests/bench_1000.gd`, wall time per 60 Hz frame):

| | welded (BondServer) | welded + 4 hinged wheels | 1000 bodies + 2700 joints |
|---|---|---|---|
| build | **8.2 ms** | 21 ms | 168 ms |
| drop + settle | **0.15 ms**/frame (max 1.9) | 0.36 ms/frame (max 2.3) | 2.42 ms/frame (max 6.7) |
| carry + spin | **0.44 ms**/frame | 0.46 ms/frame | 3.6 ms/frame, and the hand cannot lift it |
| bend under load | 0 | 0 | 1 mm |
| glue one more part on / shake it off | 3.2 ms / 2.5 ms | 2.9 ms / 2.4 ms | — |

Four motored hinged hubs (`tests/hub.gd`) on that build are five islands and four joints: +0.21 ms/frame settling (the motors keep the
build awake after it lands), and carrying is within noise. The four wheels hang 0.1 m clear of the floor, so that
column measures the joints and the motors, not ground contact or traction. (The `Wheel` device no longer uses a
hinge; see Devices.)
All three columns were measured back to back in one session; the machine moves these by about 10% run to run.
They are `template_debug` numbers: `native/build.sh` defaults to `optimize=none`.

Read these against the library before articulated islands, on the same machine: 6.5 ms to build the cube,
0.13 ms/frame settling, 0.44 ms/frame carrying (a single run, against the 3-run medians above). Build got worse:
+1.7 ms on the table's runs, +2.1 ms in the session that also ran the old library. Carrying was +0.16 ms
worse in that session and reads the same as before here, so it is no worse than a few tenths. Welding 1000 parts
is still the faster way to *build* them (8.2 ms against 168 ms for 2700 joints) and the faster way to *run* them.

Two costs had to be fixed to get here, both visible only at 1000 parts:

- `bond_all` used to ask `get_island_count` once per touched part — 5400 times for 2700 bonds — and every answer
  walked the whole build: 6 ms of welding, 1240 ms of island counting. It now counts each build once and answers
  the rest of that build's parts from the one walk.
- `UltraHand` used to ask `lead_body` once per physics frame, which walks the build too. It caches the held part's
  own island at hold time and re-holds when `body_of(part)` moves or the body it holds has been retired by a
  regroup (a hub's own body never moves), so a carried build costs a hash lookup a frame.

In the demo (`T` spawns the cube), the real renderer holds and spins the 1000-part cube at about 130 fps.
Number keys spawn each device directly (the demo lists them on screen; `[` is a wheel); `]` spawns a car with four
wheels and a steering stick (W/S drives, A/D steers); `M` spawns a Mk2, two fans and a stick: stand on it and
it flies (W/S pitch it forward and back, A/D bank it into a turn, jump to get off); `Z` switches a build's devices on or off, aiming at the nearest part to the
crosshair when the ray misses.

**What a player could notice:**
- Builds never flex or break under load. The joint version would bend slightly.
- Inertia assumes uniform density across the build's shapes. A single heavy part spins the build slightly
  wrong; the centre of mass is still right.
- While welded, a part's own body is out of the simulation. Its `body_entered`, contact monitoring and
  `linear_velocity` go quiet; read them from `body_of(part)` instead.

## Articulated islands

A part with a child node that has a `tk_joint()` method is a **hub**: it keeps its own `RigidBody3D` and hangs off
the islands it is bonded to on a `HingeJoint3D`, one joint per (hub, island) pair. A hub cannot be welded into an
island and two hubs cannot be bonded to each other, so islands are welded over rigid edges only, and the joint is
the bond.

- A build is capped at `max_islands` simulated bodies (default 32): one per island, one per hub — a hub counts
even before it has a joint. `max_parts` refuses the one bond that would pass it; `max_islands` refuses the
whole batch, so a `bond_all` of two bonds where one would pass the cap adds neither.
- `lead_body(part)` is the build's biggest island, and it is what `UltraHand` carries. A hub is the light thing at
  the edge, so grabbing a hub lifts the build it is bolted to, not the hub.
- A device gets two things and needs nothing else: `apply_at_part(body, part, force)` pushes on the body that
  simulates the part, at the part's own anchor; and the `part_contact(part, other, point, normal, impulse)` signal
  reports island contacts mapped back to the part that touched. Contacts are opt-in per part, with the
  `tk_contacts` metadata: with no part opted in nothing monitors and the pump returns before it walks anything.
- `devices/` has one device per way a part can act. Each resolves its island from `body_of()` every tick, so no
  device can hold a body that the next weld frees.

## Devices

Every device is a small `TkDevice` node under a part. `active` gates its tick and `tk_stop()` lets it let go
(a wheel brakes); a game switches a build's devices with `build_hand.gd`'s Z, into which TotK's
devices are wired already.

| device | what it does (TotK node it follows) | path |
|---|---|---|
| `Wheel` | drives on the ground along its own rolling direction, and steers itself (`ExecuteFastWheelMotion`) | acts on the build |
| `Fan` | thrust of its own mass along -Z, fading toward `max_speed`; sideways air drag (`ExecuteWindGeneratorApplyImpulse`) | acts on the build |
| `Rocket` | thrust of its own mass along -Z for as long as it is on (`ExecuteRocketMotion` without its burn limit) | acts on the build |
| `Balloon` | lift of its own mass while a flame burns under it (`LiftFireArea`) | acts on the build |
| `HoverStone` | holds the pose it was switched on in, position and rotation (`ExecuteFloatingStoneMotion`) | acts on the build |
| `Stabilizer` | levels the build's up axis, except while a stick flies it (`ExecuteTiltingDoll`) | acts on the build |
| `SteeringStick` | a seat: switches the build's devices on, hands wheels its input, flies the build's attitude (`ExecuteControlCombinedVehicle`) | drives |
| `HomingCart` | drives at the nearest `tk_target` node (not decompiled) | drives |
| `FlameEmitter` | sets fire: `ignited` per body in its cone, heats a Balloon above it; pushes nothing | events |
| `Cannon` | spawns a projectile and takes the recoil | pushes others |
| `TimeBomb` | radial impulse, then frees its part | pushes others |
| `ShockEmitter` | electrifies: `shocked` per `tk_conductive` body on a timer; pushes nothing | events |
| `Spring` | launches whatever touches it along its +Y, and its own build takes the reaction | reacts |
| `BreakOnImpact` | unbonds its part when the build lands hard | reacts |

Contacts are opt-in through the device, not the scene: `uses_contacts()` + `tk_contact()` makes the base set the
part's `tk_contacts` meta and filter `part_contact` down to this part. `wants_contact(p)` widens that to the rest of
its island (break-on-impact hears whatever part hit). `bodies_within(center, radius)` is the shared shape query the
flame, shock and bomb devices use, deduped to one entry per body and skipping the part's own island.

## UltraHand

| Call | TotK equivalent |
|---|---|
| `grab()` / `release()` | pick a body under the camera ray. Its whole welded build follows, level: yaw only, so looking up or down never tilts it |
| `rotate_held(axis, steps)` | 45° steps (UP = world up, RIGHT = camera right) |
| `adjust_distance(d)` | push / pull, within `near_distance`..`far_distance` |
| `get_bond_candidate()` | the glue preview `{part, other, other_body, from, point, normal, travel}` |
| `bond()` | snap flush and square, then weld |
| `unbond()` | the shake: detach the grabbed part |
| `save_blueprint(part)` / `build_blueprint(bp, at, parent)` | Autobuild. Parts are stored as packed scenes, with their layout and bond pairs |

The hand drives one body (the part, or its assembly) by velocity, so held builds still collide. It lets go
only when the grab point has been stuck more than `cancel_distance` from the hand for `cancel_time`, so a
fast mouse flick doesn't drop a big build.
Per-body opt-outs (metadata, any value): `tk_no_grab`, `tk_no_bond`, `tk_no_align`.

Signals: `bonded(part, other, point, normal)` fires after `bond()` welds. Each device fires
`TkDevice.active_changed(on)` when it is switched on or off, so a game's art can light up or animate.

## Visual feedback (`UltraHandFx`)

Add an `UltraHandFx` node and set its `hand`. It shows what the hand is doing, the way TotK does. Every look
is a setting, so a toon or a realistic game can restyle it. An empty slot turns that effect off.

| Setting | Default | What it does |
|---|---|---|
| `held_overlay` | `ultra_hand_glow.tres`: a green fresnel rim over a faint tint (edges 0.075–0.5, TotK's) | laid over every mesh of the held build (`material_overlay`), and put back on release |
| `target_overlay` | `ultra_hand_target.tres`: the same shader in TotK's yellow (`UltraHandVoxelRendererParam` 5, 5, 1.5), softened | the build the glue would stick to |
| `glue_mesh`, `glue_material`, `glue_radius` | a column plus two strings, `ultra_hand_glue.tres` (the `ultra_hand_glue.gdshader` goo), 0.13 m | the glue preview between the two contact points: translucent goo that flares onto each surface, necks and sags as it stretches |
| `glue_in_time`, `glue_out_time` | 1.667 s, 1.0 s | TotK's 100 / 60 frame fade in and out |
| `stretch_contraction` | 0.15 | TotK's `StretchContractionRate`: the glue thins as the gap grows |
| `joint_mesh`, `joint_material`, `joint_size` | squashed sphere, `ultra_hand_joint.tres` (a lumpy goo splat; between two flush faces it is sealed inside, as real glue would be), 0.3 m | the blob left at each joint |
| `joint_visibility` | `ALWAYS` | or `WHILE_HOLDING` / `NEVER` (what TotK does here is unknown) |

Joint blobs follow their build and disappear when the bond breaks, however it breaks. Bonds made in code
get a blob only if the code reports one with `add_glue(a, b, point, normal)`. The blobs are children of the
fx node, never of your parts, so blueprints never carry them. A build saved while held saves no glow either.

The demo's devices are scenes in `demo/devices/` built from Blender models. Run
`blender -b --factory-startup --python tools/make_device_models.py` to rebuild them. Each shape points the
way its device works. `device_glow.gd` lights the `Marking*` meshes while the device is on.

## What the analysis of the game found

Target: `exefs/main` (the ARM64 NSO, v1.2.1 update build). `tools/nso2elf.py` turns it into an ELF for
IDA (LZ4 segments, relocations applied, base `0x7100000000`). The data comes from `romfs.bin` through `index.json`.

**Ultrahand / Autobuild tuning struct.** The reflection visitor is `sub_7100BB5898`. It pairs each field name
with a struct offset and a pointer into a float table at `0x7102D0A1D0`. Those floats are the shipped
defaults, and `UltraHand` uses them. That they are defaults is an inference: they sit next to the reflection
table and their values are plausible in-game.

| Field | Value | Used here as |
|---|---|---|
| UltraHandBondConnectLength | 3.0 m | `bond_distance` |
| UltraHandAdjustNormalAngle | 20° | `adjust_normal_angle` (face-flush snap) |
| UltraHandAdjustAxisAngle | 10° | `adjust_axis_angle` (square-up snap) |
| UltraHandMoveRangeNear / Far | 1 / 20 m | `near_distance` / `far_distance` |
| UltraHandMoveRangeUpper / Lower | 8.9 / −6.1 m | `move_range_upper` / `move_range_lower` |
| UltraHandCancelFar/Back/Upper/Lower | 28 / 6 / 16.9 / −14.1 m | the game measures these from the player; here `cancel_distance` = 6 means "stuck" |
| UltraHandShootSpeed, BondShootDelay | 27, 0.16 s | not used (beam visuals) |
| AutoBuilderSearchRadius (Min/Max) | 10 (3/20) m | not used: Autobuild here does not consume parts lying nearby |

**Per-actor build flags** (`sub_7101AF63C0`): AcceptUltraHand, AcceptAutoBuilder, IgnoreBondConnection,
IgnoreBondConnectAngleAlign, BondConnectionAdjustOnly, AllowBondPenetration, BondExtrusionReduction(Strong),
BondRecalculateNormal, BondCreateAxisFixed, SoftBondWeakAngularConstraint, CreateRoughBond, RejectAutoBuilderSave,
UltraHandMotionSelfOnly, UltraHandNoMoveBlock, … The three opt-outs listed above are the ones ported.

**Blueprint format** (`Game/BluePrint/CombinedActorInfo/*.cai`, magic `CmbAct`):
- 21 fixed actor slots of 0x118 bytes each. A slot holds a 3×4 world transform, further matrices, and a 128-byte actor name.
- 20 bond slots of 12 bytes each, recording the indices of the two bonded parts. In the shipped drafts they form a tree.
- An AABB at the end.

So TotK caps a build at 21 parts, and its bonds are pairwise between parts. This addon raises the cap to 1000
(`BondServer.max_parts`). The game's sounds (`Constraint_Creak_Bond_*`) suggest TotK uses physics constraints;
here the bond pairs are kept only as the graph that decides which parts are welded together.

**Vehicles and riding** (actor data in `Pack/Actor/*.pack.zs`: zstd with the `ZsDic` dictionaries, SARC, BYML):
- A Zonai wheel (`SpObj_FastWheel_A_01`) is two 350 kg bodies: the bonded mount and a rounded puck, joined by a
  sprung slider (`SliderSus`: travel 0..0.525, stiffness 1200, damping 50), not a hinge. It drives through
  constraints **to the ground**, auto-connected on contact and dropped when contact is lost: `LinearMotor` (a
  motor-only slider), `SideGrip` (a damper: lateral 22, yaw 5) and `ClampMotor` (a one-way ratchet against rolling
  back). The cart, the slip board and the fan's `Spike` are the same idea: ground dampers, not friction.
- **How the wheel drives** (`ExecuteFastWheelMotion`, the AI node `AI/SpObj_FastWheel_A_01.root.ainb` runs;
  its update is `0x71022fa1b0`, the motion `0x71022fa3fc`, the steering angle `0x71022fc208`, decompiled with
  Ghidra over that region only):
  - Ground: of the wheel body's contacts, the one with the largest impulse x (normal . the wheel's suspension
    axis). Drive direction = contact normal x **the wheel's own axle** (its mount's local X). Each wheel rolls its
    own way; nothing lines wheels up with the stick, so a wheel mounted backwards drives backwards.
  - Throttle comes from the build's control component, which the stick fills from the rider's input
    (`ExecuteActorSpecialPartsControlStick`, `QueryRidableGetRiderInput`). With no controller the wheel runs at a
    base speed; with one, the target lerps from base to top speed by input, negative reverses (speeds are km/h in
    a runtime parameter struct, x 0.2777).
  - Steering turns each wheel's constraint frame (a quaternion about the ground normal), not the build: wheels
    ahead of the control centre (a point the controller publishes, else the build's mass centre) along the
    control frame's forward turn one way, wheels behind it the other, scaled down near the centre; reversing
    mixes in a second angle. Outer and inner wheels' target speeds are scaled 1 +/- |steer| x lateral offset.
  - `SideGrip` (22, or 17 while drifting; yaw 5 or 2) and the motor force both scale with the suspension load.
    Switched off, all three ground constraints are disabled and the non-rolling puck skids to a stop.
- `Wheel` here follows that, without the second body: the wheel is welded, and a ray suspension plus forces at
  the contact stand in for the constraints. Drive and grip push at the axle (the mount), capped by `max_accel`
  and `friction` x load. Off, it brakes to 0, which is what the skidding puck amounts to. The demo wheel's cowl
  marks which way it rolls. Not taken from the game: the speeds, steering angles and thresholds, which sit in
  a parameter struct filled at runtime (`GamePhysicsGlobalParam/Default` ships empty), and the drift states.
- Link's body (`Player.phive__CharacterMatterRigidBodyParam`) is 10 kg with `ContactMassScale` 0.1, against devices
  of 100–2500 kg (stick 100, fan and rocket 300, cart 400, balloon 600, wheel 700, spring 1000, hover stone 2500):
  he barely moves what he stands on. Here the demo player is on collision layer 2, which builds do not mask, so
  builds hold him up without taking the push of a kinematic body. A `CharacterBody3D` in a game using this addon
  needs the same: on its own layer, kept out of the builds' mask.
- The steering stick is a seat (`RidableParam`: the rider is constrained to the stick, `IsIgnoreRiderMass` false).
  Here `SteeringStick.read_input` takes the move keys only while a `CharacterBody3D` in the `tk_rider` group
  stands on its build, and marks it with the `tk_seated` meta so the demo player stops walking while it drives.
  A player that moves by writing its position passes through builds that ignore it: move it with
  `move_and_slide()` (the demo's fly mode does).
- **The other devices** (each one's AI graph names its native node; the node's update is vtable slot 26):
  - Every device pushes with an **acceleration of its own mass**: the rocket multiplies its body's mass
    (`0x71024353c4`), the fan adds `accel x dt` to its own body's velocity, or an impulse of `accel x dt x mass`
    when piloted (`0x7102487104`). So a device brings its weight with its force, and the demo's devices carry
    TotK's masses (fan and rocket 300, stick 100, cannon, flame and shock 100, balloon 600, bomb 300, hover
    stone 2500, homing cart 3000 kg), at 1/100.
  - Fan: thrust x (1 - speed along its axis / top speed)^p; drag -0.5 |v| v across its axis (capped at 100);
    airflow its own build blocks, sampled at 9 points one per frame, takes 1/9 each; piloted, the push point
    moves 0.9 of the way to the control centre (at most 2.5 m); a lone powered fan on the ground is pinned
    by a `Spike` ground damper.
  - Hover stone: records its transform when switched on and steers its velocity back to it, linear and angular.
  - Stabilizer: works on the body's angular velocity, and does nothing while the build is piloted.
  - Flame and shock emitters, and the balloon, have no motion node at all: fire, electricity and hot air are
    the chemistry system's.
- **How a stick flies a build** (`ExecuteControlCombinedVehicle`, `0x7102269ca4`; its debug line reads
  `inertia(...) xz_vel_rate(...) maxvelPYR(...) strengthPYR(...)`): it commands turn rates per axis.
  The first input pitches, the second both rolls and yaws, so steering banks; each is
  `|input| x strength x (input x max rate - current rate)`, with the strengths and rates divided by
  `exp(inertia x k)`; pitch stops at a tilt limit; a critically damped spring levels the build; the sum is
  applied as an angular acceleration capped at 29. So a Mk2 flies by tilting its fans' thrust.
  Here the level spring is stiffer about roll than pitch (`level_roll`): the fan's 0.9 pull toward the mass
  centre leaves a little torque when the weight is off-centre (the Mk2's stick sits on one fan), and a soft
  roll spring let that hold the build at a lean that slid it sideways, about 11 degrees off its nose.
- Not taken from the game: every number set in that runtime parameter struct (speeds, thrusts, rates,
  strengths, tilt limit), the inertia scaling, the homing cart and the cannon, which were not decompiled, and
  how TotK's fire heats a balloon (here: a burning flame emitter pointing up, within 2 m under it).

## Not ported
- The energy budget: no battery device, no charge that runs out. Devices run while `active`.
- Construct head, hydrant/water, mirror/light beam, spikes and lights: content, not physics.
- Fuse (merging a material into a part's mesh and mass).
- Autobuild costs, and Autobuild using parts lying nearby.
- Soft or rough bonds.
- Fan airflow blocked by its own build, and the fan's ground pin.
- Fire and electricity as damage: the emitters only report `ignited` and `shocked`.
- The hologram preview.

Add them on top of `UltraHand` when a game needs them. Not handled: a welded part removed from the tree
without being freed, and a BondServer freed while parts are still welded. In both cases the parts stay out of physics.
