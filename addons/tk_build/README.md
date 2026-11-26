# tk_build — a TotK-style building system for any RigidBody3D

Two pieces, both working on plain `RigidBody3D`s (no custom body type, no setup on the bodies):

- **`UltraHand`** (`ultra_hand.gd`, GDScript): the hand. Grab, carry, rotate, glue with face/axis snapping, unglue, blueprints.
- **`BondServer`** (`src/bond_server.cpp`, GDExtension): the physics shortcut that makes 1000-part builds cheap (`max_parts`, default 1000).

```
./build.sh                                                                  # godot-cpp on first run
godot --headless --path ../.. --script res://tests/test_bond.gd             # 13 checks: welding, unbonding, the caps
godot --headless --path ../.. --script res://tests/test_articulation.gd     # 73 checks: hubs, joints, limits, lead_body, forces, contacts
godot --headless --path ../.. --script res://tests/test_devices.gd          # 7 checks: wheel, fan, stabilizer
godot --headless --path ../.. --script res://tests/test_ultra_hand.gd       # 17 behaviour checks
godot --headless --fixed-fps 60 --path ../.. --script res://tests/bench_1000.gd -- weld  # or -- hubs, -- joints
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

Four hinged wheels on that build are five islands and four joints: +0.21 ms/frame settling (the motors keep the
build awake after it lands), and carrying is within noise. The four wheels hang 0.1 m clear of the floor, so that
column measures the joints and the motors, not ground contact or traction.
All three columns were measured back to back in one session; the machine moves these by about 10% run to run.
They are `template_debug` numbers: `build.sh` defaults to `optimize=none`.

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
  the edge, so grabbing a wheel lifts the build it is bolted to, not the wheel.
- A device gets two things and needs nothing else: `apply_at_part(body, part, force)` pushes on the body that
  simulates the part, at the part's own anchor; and the `part_contact(part, other, point, normal, impulse)` signal
  reports island contacts mapped back to the part that touched. Contacts are opt-in per part, with the
  `tk_contacts` metadata: with no part opted in nothing monitors and the pump returns before it walks anything.
- `devices/` has one device per way a part can act: `Wheel` (a motor on its hinge), `Fan` (`apply_at_part`), and
  `Stabilizer` (a levelling torque on the island). Each resolves its island every tick, so no device can hold a
  body that the next weld frees.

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

## Not ported
- Zonai devices are the `devices/` trio (wheel, fan, stabilizer): content on top of `TkDevice`, not part of the
  addon's core. Fuse is still missing.
- Autobuild costs, and Autobuild using parts lying nearby.
- Soft or rough bonds.
- The hologram preview.

Add them on top of `UltraHand` when a game needs them. Not handled: a welded part removed from the tree
without being freed, and a BondServer freed while parts are still welded. In both cases the parts stay out of physics.
