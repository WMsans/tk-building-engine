# tk_build — a TotK-style building system for any RigidBody3D

GDExtension (godot-cpp, Godot 4.7). Registers one node, `UltraHand`. It works on plain `RigidBody3D`s:
no custom body type and no setup on the bodies.

```
./build.sh                     # clones godot-cpp on first run, builds bin/libtk_build.*.so
godot --headless --path ../.. --script res://tests/test_ultra_hand.gd   # 15 physics checks
```
To try it, run the project: it opens `demo/main.tscn`.

## API

| Call | TotK equivalent |
|---|---|
| `grab()` / `release()` | Ultrahand pick and drop: casts a ray from `camera_path` and holds the whole bonded assembly |
| `rotate_held(axis, steps)` | 45° rotation steps around a camera-space axis |
| `adjust_distance(d)` | push or pull, clamped to `near_distance`..`far_distance` |
| `get_bond_candidate()` | the glue preview: `{part, other, from, to, normal}` |
| `bond()` | glue: snaps the parts flush, squares them up, and adds a fixed `Generic6DOFJoint3D` |
| `unbond()` | the "shake" that detaches the grabbed part |
| `save_blueprint(body)` / `build_blueprint(bp, at, parent)` | Autobuild: parts become `PackedScene`s, plus their relative transforms and bonds |
| `get_assembly(body)`, `get_bond_count()` | inspection |

Per-body opt-outs (set the metadata to any value): `tk_no_grab` (AcceptUltraHand=false),
`tk_no_bond` (IgnoreBondConnection), `tk_no_align` (IgnoreBondConnectAngleAlign).

How the hand moves things: the held parts are driven by velocity toward their targets, and their gravity is
turned off. They still collide with the world, and the joints between them carry no load. A part that gets
stuck more than `cancel_distance` away from its target makes the hand let go.

## What the analysis of the game found

Target: `exefs/main` (the ARM64 NSO, v1.2.1 update build). `tools/nso2elf.py` turns it into an ELF for
IDA (LZ4 segments, relocations applied, base `0x7100000000`). The data comes from `romfs.bin` through `index.json`.

**Ultrahand / Autobuild tuning struct.** The reflection visitor is `sub_7100BB5898`. It pairs each field name
with a struct offset and a pointer into a float table at `0x7102D0A1D0`. Those floats are the shipped
defaults, and this addon uses them. That they are defaults is an inference: they sit next to the reflection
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

So a build is capped at 21 parts (`max_parts`), and the bonds are pairwise welds between parts. The game's
sounds (`Constraint_Creak_Bond_*`) also suggest physics constraints rather than merged bodies. That is why
each bond here is a joint.

## Not ported
- Zonai devices (fans, wheels with motors) and Fuse.
- Autobuild costs, and Autobuild using parts lying nearby.
- Soft or rough bonds.
- The hologram preview.

Add them on top of `UltraHand` when a game needs them.
