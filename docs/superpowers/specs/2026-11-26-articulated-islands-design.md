# Articulated islands: 1000-part builds that can still move

Date: 2026-11-26
Status: proposed, waiting on approval
Revised after the builder check (the open questions it raised are answered inline; see "Decisions").

## Why

`e8faafe` made glued builds cheap by welding each connected group of parts into one compound `RigidBody3D`
(an "Assembly"). That model is right and stays. But it also removed the only thing every interesting TotK part
needs: a part that moves relative to its neighbours.

In the welded model a part is a *shape on the island body* (`absorb()` takes its body out of the space,
`sync()` writes its transform from `local`). Its velocity, its contact events and its pose all belong to the
build. `regroup()` defines islands as connected components over *every* bond, so there is no way to say "these
two parts are joined but may rotate". A wheel, propeller, hinge, spring, claw or anything motorised simply has
no place to exist.

The goal is to keep the 1000-part number and get articulation back — without paying per-part simulation cost
for it.

## Goals

- A build of 1000 parts still runs at the current frame times in `tests/bench_1000.gd`.
- Parts can articulate: motorised rotation (wheel, propeller), limited rotation (hinge, steering).
- Parts can act on their build without articulating: fan, rocket, balloon, hover stone, shock emitter, cannon.
- Parts can react to impact and contact: break-on-impact, spikes, triggers.
- Cost scales with **articulated parts**, not parts. A 1000-part cube stays 1 body; a car is ~5 bodies.
- Blueprints, `UltraHand` grab/rotate/bond/unbond keep working, and grab still means "lift the build".

## Non-goals

- TotK device parity. This ships the *model* plus three sample devices; the rest are content.
- Translation joints (piston, spring) in v1. The schema has room for them (`type`), the code has only hinges.
- Soft/rough bonds, cloth, bonds that break under solver stress (bonds break on explicit events only).
- Autobuild costs, hologram, Fuse.
- Articulation inside a part's own mesh (a wheel's cosmetic spin is a child `Node3D`, not physics).

## Anti-goals

- Any design where per-frame cost grows with part count.
- Giving every part its own body and hoping sleeping saves it. That is the `-- joints` benchmark column:
  2.35 ms/frame at rest, 3.9 ms/frame carried, and it sags.
- A second physics implementation (custom solver, prediction/networking). The engine's solver stays.

## Constraints

- Godot 4.7, godot-cpp GDExtension (`addons/tk_build/src`), GDScript for the hand and devices.
- Parts stay plain `RigidBody3D` nodes: no custom body class, no required setup on the part scene.
- Existing `BondServer` API keeps its meaning: `bond`, `bond_all`, `unbond`, `body_of`, `part_from_hit`,
  `get_parts`, `get_bond_pairs`, `get_part_transform`, `find_bond`, `max_parts`.

## Approaches considered

**A. Articulated islands — chosen.** Keep the bond graph and the weld. A part may *declare* a joint; that part
is a cut vertex, the island welds around it, and it keeps its own body attached by one real joint. Number of
bodies = number of islands, not parts.

**B. Rigid-only, fake the motion.** Wheels spin visually, friction is a force derived from a ray, hinges are
analytic. Zero C++ change. Rejected: a wheel cannot climb a step, nothing grips or gets crushed, and suspension
is impossible. The whole point of TotK's physics is that these things are real.

**C. Back to N bodies, fix the cost elsewhere** (islands that sleep, motion-only solving, custom solver).
Rejected: reaches at best what the weld already gives for free, and any custom solver is a rewrite.

Chosen because it is a small generalisation of the existing `regroup()` — the weld code, mass handling,
`part_from_hit`, blueprints and the hand all stay — and it puts the cost exactly where the fun is.

## The model

**Part** — a `RigidBody3D`. Unchanged.

**Bond** — an edge between two parts. Unchanged, still pairwise, still a graph.

**Hub (articulated part)** — a part that opts in by having a method:

```gdscript
func tk_joint() -> Dictionary:
    # anchor in this part's local space; the frame's Z is the hinge axis (wheel.tscn already maps its cylinder to Z)
    return {anchor = Transform3D(), type = "hinge",
            min = -180.0, max = 180.0,          # degrees about the axis
            motor_force = 20.0}                  # max impulse the device may command
```

Read by `BondServer` at weld time. Declaring it means: *do not absorb me into an island; keep my body and hang
it off the island with a joint.*

**Rigid edge / articulated edge.** An edge is articulated iff exactly one of its endpoints is a hub. Hub-hub
edges are refused (neither side can host the joint, and it has no use in the game).

**Island** — the C++ type stays `Assembly`; docs call it an island. One body carrying the shapes of all its
parts: a connected component of the graph **over rigid edges only**. A hub is its own one-part island. It welds
nothing.

**Joint** — a `HingeJoint3D` child of the `BondServer`, `node_a` = the non-hub endpoint's island, `node_b` =
the hub. **One joint per (hub, island) pair**, on the first articulated edge between them; further edges between
the same pair are ordinary bonds that add no joint, because two joints between the same two bodies over-constrain
them anyway (a wheel glued to the same plank twice simply cannot spin — TotK behaves the same way). Joint count
therefore equals *articulated pairs*, which is what a build cost.

A hub bonded to two planks that are otherwise unconnected gives two islands and two joints: planks either side
of a wheel. That is legal, correct, and the case that made "one joint per hub" wrong.

**Build** — every part reachable over *all* edges, articulated or not. This is a new grouping, distinct from
island, and it is what a player thinks of as "the thing in my hand". `get_parts`, `save_blueprint` and `unbond`
use it, so they keep meaning what they mean today.

Budget: `max_parts` caps total parts (unchanged). New `max_islands` (default 32, confirmed) caps simultaneously simulated
bodies per build. `bond_all` predicts island count with the same union-find (rigid edges merge islands, hub edges
never do, hubs with at least one joint add one) and refuses the bonds that would exceed it. 1000 parts with 31
hubs = 32 bodies, the cap.

## Three kinds of device, three code paths

| What the part does | How | Examples |
|---|---|---|
| acts on the build | force/torque at the part's anchor on its island body | fan, rocket, balloon, hover stone, shock emitter, cannon recoil, **stabilizer** |
| moves relative to the build | declares `tk_joint()`, device drives the joint motor / reads its state | big wheel, small wheel, propeller, steering hinge |
| only reacts | island contact events mapped back to parts, or island transform | break-on-impact, spikes, trigger, lights, fuse, construct head |

The stabilizer belongs to the first row and that is the point: TotK's stabilizer is a torque that levels the
build's up axis. It needs no articulation and no new physics.

Devices are small GDScript nodes, children of the part. They find the `BondServer` through the `bond_server`
group and re-resolve their island from `bonds.body_of(part)` every tick, so the weld path never calls into
GDScript:

```gdscript
class_name TkDevice extends Node
var island: RigidBody3D                       # re-resolved each tick; the part itself, or its island
func tk_tick(dt: float) -> void               # forces, motor target, visuals
```

## What changes in the code

`addons/tk_build/src/bond_server.{h,cpp}`

1. `Part` gains `bool hub` and a joint descriptor (`anchor`, `type`, `min`, `max`, `motor_force`), read from
   `tk_joint()` once per weld.
2. `regroup()` — the real change. Components over **rigid** edges only; a hub yields a one-part island that is
   *not* absorbed (its body goes back into the space as itself). Then one joint per (hub, island) pair.
3. `make_assembly()` — for a hub island, skip `absorb()`: re-enter the space, keep its own mass, `sync()` skips
   it. `body_add_collision_exception` between hub and island (a flush-glued wheel must not fight its own plank).
4. Joint bookkeeping: `std::map<uint64_t pair_key, JointRecord>`; create/destroy alongside islands in
   `regroup()`/`retire()`. A hub leaving the tree removes its joints via the existing `reweld` path.
5. `apply_at_part(island, part, force)` / `apply_torque_at_part(...)` — the one place that turns a part's anchor
   into a world point and a CoM-relative offset, so devices never do the math.
6. `lead_body(part)` — the largest island in the part's *build*. The hand holds this, so grabbing a wheel lifts
   the car and the wheel hangs off its joint. `body_of()` keeps its current meaning (the part's own island).
   `ids_of()` grows to return the build; `get_parts`/`save_blueprint`/`unbond` then need no other change.
7. Contact pump in `_notification(NOTIFICATION_INTERNAL_PHYSICS_PROCESS)`: for islands whose parts opted in
   (`tk_contacts` meta), `get_contact_local_shape(i)` → `part_from_hit(island, shape)` → signal
   `part_contact(part, other_body, point, normal, impulse)`. Opt-in, so the 1000-part cube turns on no
   monitoring and the bench does not pay for it.
8. `max_islands` + the predictive refusal in `bond_all()`.

`addons/tk_build/devices/` (new): `device.gd` (the interface), `wheel.gd` (hub + motor), `fan.gd` (force at
anchor), `stabilizer.gd` (level torque). Three files, one per row of the table, proving each path.

`addons/tk_build/ultra_hand.gd`: `_hold()` caches `bonds.lead_body(part)` instead of `body_of(part)`;
`_physics_process` is otherwise unchanged, and gap-closing/snapping keeps working because the hub follows the
island through its joint. `demo/wheel.tscn` gains a `wheel.gd` device and a `tk_joint()`.

`tests/`: new `tests/test_articulation.gd`; `bench_1000.gd` gains a mode with N hubs (default 4). The existing
15 checks must still pass.

## Decisions

Author's answers, 2026-11-26: grabbing a hub lifts the whole build; `max_islands` 32 is the right limit, with
no player-facing energy budget.

- **Hub with neighbours in two rigid components**: two islands, two joints. (Reviewer Q1; this supersedes
  "one joint per hub".)
- **A hub bonded to the same island twice**: one joint, the extra bonds add no joint. No refusal, no special
  case in `bond_all`.
- **Hub-hub bond**: refused, counted as not added by `bond_all`.
- **Grabbing a hub**: the hand holds `lead_body`, the largest island of the build, so a wheel lifts the car.
  No spin-in-place input. (Q3, confirmed.)
- **`get_parts` / `save_blueprint` / `unbond`**: operate on the whole build. Blueprints already carry the joint
  because `tk_joint()` lives on the part's script, which `PackedScene` packs. (Q2.)
- **Self-collision**: hub and its island always get a collision exception. (Q5.)
- **Hinge limits across a regroup**: Godot derives both reference frames from the one joint node, so a rebuilt
  joint re-zeros its angle and shifts asymmetric limits by however far it had turned. v1 accepts this: wheels
  and propellers use ±180 and never notice. Asymmetric limits are documented, with a `shortcut:` comment and the
  upgrade path (store the bind frame and the angle at rebuild, and re-derive the limit window). (Q4.)
- **Contact pump** ships in v1, opt-in per part, covered by a test rather than a content device. (Q7.)
- **`tk_joint()` schema** carries `type` from day one so a slider does not have to change every part scene and
  every saved blueprint. (Q8.)
- **What the builder still decides**: whether devices tick from the server loop or their own
  `_physics_process`.

## Spike result (run 2026-11-26, throwaway, deleted)

Scene: the real 1000-crate weld from the bench (1000 shapes, 1000 kg) with a 2 kg wheel (`wheel.tscn`
proportions, axis Z) on a `HingeJoint3D`, plus a collision exception between the two. Four phases: drop 5 m and
settle, motor to 10 rad/s free, drag the build sideways at 2 m/s while it spins, then rest the wheel on the floor
with its normal force going through the joint. Three runs:

| | result | criterion |
|---|---|---|
| anchor drift, worst of all phases | **0.04 mm** | < 10 mm |
| motored speed (free and loaded) | **10.00 rad/s** | within 10 % of 10 |
| cost of the joint, carry phase | −0.11 / +0.00 / +0.14 ms/frame | < 0.2 ms |

So: **happens on `HingeJoint3D`**, its axis is the joint frame's **Z** (as `wheel.tscn` already maps its cylinder),
and a joint between a small body and a 1000-shape compound costs nothing measurable — the spread across runs is
larger than the joint. The loaded phase is the strong one: 1000 kg of normal force through the hinge, no drift.

One finding for device content, not for the model: a 2 kg wheel with a 20 N·s motor impulse spins to speed but
moves the 1000 kg build **0.000 m** — it skids. Motor strength has to scale with what the build weighs (heavier,
bigger wheels; tunable `motor_force`), or one wheel can never drive a big contraption. That is the device's
tuning problem and it is why `motor_force` is per-joint data rather than a constant.

## Risk

Hinge joints are settled: drift, speed and cost all passed with margin. The remaining risk is not physics, it is
scope — the weld path is shared by every existing test, so the changes to `regroup()` have to keep the 15 current
checks green. That is what the characterisation tests in the plan are for.
