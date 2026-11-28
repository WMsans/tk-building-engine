# Build feedback visuals: glue you can see, devices you can read

## Why

Playing the demo, two things are confusing:

1. **Sticking.** You can't see what is about to stick to what, or what is stuck afterwards. Today the only cue
   is one thin green line, and welded parts look the same as loose ones.
2. **Devices.** All eleven devices are 0.8 m cubes that differ only in colour. You can't tell what one does
   or which way it faces.

The fix follows how TotK does it: the hand's effects belong to the hand, and a device's shape is its label.
Every visual must be tunable, because the addon is meant for games of any visual style.

## What TotK does (from the v1.2.1 data; ideas, not code or assets)

| Finding | Source |
|---|---|
| Held builds get an HDR fresnel rim: colour (5, 5, 1.5), `FresnelLowerEdge` 0.075, `FresnelUpperEdge` 0.5, `FresnelThreshold` 0.2. A dedicated renderer draws it (`ultra_hand_voxel_renderer`) | `Bootup` pack, `System/GameGraphics/ModelSceneExtensionParam/Default` → `UltraHandVoxelRendererParam`; exefs strings |
| The glue is an actor (`UltraHand_Connection_Effect2`), a stretchy skinned blob (`VFX_UltraHand_Connection`). It is driven by `PointDistance` and a 0–1 `ConnectingRatio`, plus `IsAdjustPoint` | its actor pack's Blackboard table |
| Glue timing: `SkeltalAnimeFrameIn` 100, `FrameOut` 60, `FrameStretch` 60, `StretchExpansionRate` 0.25, `StretchContractionRate` 0.15 | `BondConnectionEffectParam/BondConnectionEffect` |
| The bond plays a "connected" event (`UltraHand_Connected`, `UltraHand_Bond_End`) | exefs strings |
| Devices carry no arrows or labels in data. Their job and facing come from the model; `SpObj_ZonauLight` markings light up when the device is running | `SpObj_FastWheel_A_01` pack: `ASInfo`/`AnimationParam/SpObj_ZonauLight` |

**Unknown:**
- how `FresnelThreshold` combines with the two edges (the renderer was not decompiled);
- whether glue at a joint stays visible all the time or only while Ultrahand is open;
- whether the bond *target* is highlighted too.

Each of these is a setting below, and its default is our call, not TotK's.

## Goals

- While holding a build, it glows at the rim.
- When a bond is in reach, a glue blob stretches between the two contact points. It grows as the gap
  closes and fades in and out instead of popping.
- After a bond, a glue blob stays at the joint. It follows the build and disappears when that bond is
  broken, whether by the hand's unbond, `break_on_impact` or anything else.
- Each device's shape shows what it does and which way it pushes. Its markings glow while it is on.
- Every look is swappable: a material, a mesh, a colour or a timing, set in the inspector. Turning a
  feature off means leaving its slot empty.

## Non-goals

- Aim highlight before grabbing (`UltraHand_FocusOn`): not what the user found confusing.
- Hand beam (`UltraHandStringEffectCurveRate`), sounds, and the HUD's text layout.
- Glue blobs on bonds made in code without a point (the 1000-part cube, autobuilt blueprints) unless the
  caller passes one (see `add_glue`).
- Copying TotK models, textures or shaders. Shapes are our own, modelled by script in Blender.

## Anti-goals

- A TotK-only look baked in: a toon or realistic game must be able to restyle every piece without
  editing addon code.
- Changing physics. Device masses stay as they are, and collision shapes change only to match the new
  silhouette roughly.
- Visual nodes leaking into a game's parts: a saved blueprint must not carry glow or glue.

## Approaches

- **A. Hand visuals in the addon, device looks in the demo (picked).** One addon node draws the rim glow,
  the glue preview and the joint glue. Each demo device becomes its own scene, like `wheel.tscn`. The hand
  feedback is reusable by any game, and the demo holds only its own art.
- B. Everything in the demo's `build_hand.gd`, with device shapes built in code. Fewer files, but nothing
  is reusable and `build_hand.gd` roughly doubles.
- C. Screen-space post-process outline plus particle glue. Closer to TotK's dedicated renderer, but much
  more machinery, and particles don't respond to the gap the way the stretchy blob does.

## Design

### `UltraHandFx` (new, `addons/tk_build/ultra_hand_fx.gd`)

A `Node3D` with `@export var hand: UltraHand`. Each frame it reads the hand's state:
`get_held()`, `get_bond_candidate()` and `bonds`.

**Rim glow.**
- `held_overlay: Material`. The default is `ultra_hand_glow.tres`, a ShaderMaterial on
  `ultra_hand_glow.gdshader`: unshaded, additive, `alpha = smoothstep(lower, upper, 1 - dot(N, V))`. Its
  uniforms `color` (5, 5, 1.5, 1), `lower_edge` 0.075 and `upper_edge` 0.5 are TotK's values. Using
  `threshold` 0.2 as a floor on alpha is our interpretation.
- While a build is held, every `GeometryInstance3D` under each of its parts (`bonds.get_parts(held)`)
  gets `material_overlay = held_overlay`. The previous overlay is kept in meta `tk_fx_overlay` and put
  back on release, and whenever the held build changes (weld, split).
- `target_overlay: Material`, default empty: the same thing for the bond target's build (the TotK
  behaviour is unknown).

**Glue preview.**
- `glue_mesh: Mesh` (default: a capsule) and `glue_material: Material` (default: the glow material with a
  softer, more opaque setup; tunable).
- It is stretched between `candidate.from` and `candidate.point`. The radius is
  `glue_radius * lerp(1, 1 - StretchContraction, stretch)`, so it thins as it stretches.
- `ConnectingRatio = 1 - gap / hand.bond_distance` scales it in.
- `glue_in_time` / `glue_out_time` (defaults 100 / 60 TotK frames at 60 fps, 1.67 s / 1.0 s, our
  reading of the units) fade it in when a candidate appears and out when it goes.
- This replaces the demo's `glue` ImmediateMesh line.

**Joint glue.**
- `joint_mesh: Mesh` (default: a squashed sphere), `joint_material`, `joint_size`.
- `joint_visibility`: `ALWAYS` (default, our call), `WHILE_HOLDING` or `NEVER`.
- `UltraHand.bond()` gains a signal: `bonded(part, other, point, normal)`. The fx node places a blob
  there, oriented to the normal. It stores the blob's transform relative to `part` and follows
  `bonds.get_part_transform(part)` each frame.
- Blobs are children of the fx node, never of a game's parts, so `save_blueprint`'s `duplicate()` never
  copies them.
- `add_glue(a, b, point, normal)` is public, so code-built bonds can opt in. The demo's car and Mk2 call
  it.
- Removal:
  - when `bonds.get_bond_count()` drops, the node rechecks its blobs with `bonds.get_bond_pairs()` and
    frees the ones whose pair is gone;
  - a blob whose part is freed goes too.

  `ponytail:` this is a poll on the bond count, O(blobs) only when the count drops. Add a BondServer
  `unbonded` signal if that ever shows in a profile.

**Blueprints.** `save_blueprint` puts back `tk_fx_overlay` on the duplicates it packs, so a build saved
while held doesn't save the glow.

### Device switch signal (addon, `devices/device.gd`)

`active` becomes a property with a setter that emits `active_changed(on: bool)`. This is the hook any
game's art uses to light up, spin or animate.

### Device looks (demo)

**Models come from Blender (user's decision).**
- A headless Blender script, `tools/make_device_models.py`, run as
  `blender -b --python tools/make_device_models.py`, builds every device model. It exports one `.glb`
  per device to `demo/devices/models/`, using Godot's axes (-Z forward, +Y up).
- Being a script, it can be rerun and tuned: change a number and rerun. Opening the output in Blender
  for hand edits is still possible.
- In each model, objects named `Marking*` carry an emissive material. Everything else gets the body
  material.

There is one scene per device in `demo/devices/`. Each is a RigidBody3D that instances its `.glb` and
carries its existing mass, device script and collision shape. The table in `build_hand.gd` keeps the
name and key, and points to the scene instead of script/colour/mass. `_spawn_device` just instantiates
the scene, as it already does for the wheel.

Shapes follow each script's real axis (our designs, not TotK's models):

| Device | Axis in code | Shape |
|---|---|---|
| fan | pushes along -Z | round housing around blades on the Z axis; a solid mount plate on the -Z (travel) side, open grille on +Z (exhaust) |
| rocket | pushes along -Z | cylinder with a nose cone at -Z and a flared nozzle at +Z |
| cannon | fires along -Z | barrel along Z, muzzle at -Z, block breech at +Z |
| flame emitter | fires along -Z | short squat body with a wide nozzle at -Z |
| spring | launches along +Y | base plate, coil (stacked tori), top plate |
| balloon | lifts up | large sphere above a small basket (the part's origin at the basket) |
| hover stone | holds its pose | flat wide slab |
| time bomb | explodes | sphere with a short fuse on top |
| shock emitter | radius | short post topped by prongs |
| homing cart | drives toward its target | low flat base with four small wheels |
| steering stick | front is -Z | base with a lever leaning toward -Z, a handle on top |
| break on impact | tears off | crate with crack lines |
| wheel | already has its cowl | unchanged |

A small demo script (`demo/devices/device_glow.gd`) on each scene does two things:
- finds the imported `Marking*` mesh instances;
- connects to `active_changed` and switches their emission between `off_energy` and `on_energy` (its
  exports).

It works on a per-instance copy of the marking material, so one device switching on doesn't light them
all. The colours come from the Blender script and the energies from the scene. Collision shapes are boxes
or cylinders that roughly match each silhouette.

The wheel stays as it is (its existing primitive scene). Remodelling it in Blender is optional.

## Left to the builder

- Exact primitive sizes and proportions, and the marking colour (TotK's Zonai teal-green is a fine start).
- Whether the glue preview mesh is a capsule or two spheres plus a cylinder.
- One runnable check in `tests/` (following the existing `test_*.gd` style). It should cover four things:
  overlay applied on grab and restored on release; a blob made on `bonded`; that blob gone after
  `unbond`; a blueprint saved while held carrying no overlay.
- README: a short "Visual feedback" section listing the `UltraHandFx` settings.
