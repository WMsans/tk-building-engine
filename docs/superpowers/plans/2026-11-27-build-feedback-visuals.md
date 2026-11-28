# Build Feedback Visuals Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make sticking visible (rim glow on the held build, a stretchy glue preview, glue left at joints) and
make Zonai devices readable by shape (Blender-made models with markings that glow when on). Every look is
tunable.

**Architecture:**
- One new addon node, `UltraHandFx`, reads the hand's state each frame and draws the three hand effects.
  Every material, mesh, size and timing is an export.
- The addon gains two signals: `UltraHand.bonded` and `TkDevice.active_changed`.
- The demo gets one scene per device, instancing a `.glb` that a headless Blender script generates.

**Tech Stack:** Godot 4 (GDScript, `.gdshader`), the tk_build GDExtension (unchanged), Blender 5.3 Python
(`bpy`, glTF export).

**Spec:** `docs/superpowers/specs/2026-11-27-build-feedback-visuals-design.md`

## Global Constraints

- **TotK values:**
  - rim colour (5, 5, 1.5, 1); `lower_edge` 0.075; `upper_edge` 0.5; `threshold` 0.2;
  - glue in 100 / out 60 frames at 60 fps (1.667 s / 1.0 s);
  - `StretchContractionRate` 0.15.
- **Never copy TotK code, models, textures or shaders.** The data was read for ideas only.
- **No glow or glue in blueprints:** visual nodes are never children of a game's parts, and saved
  blueprints carry no fx overlay.
- **No physics changes:** device masses stay as in today's `build_hand.gd` `DEVICES` table. The C++
  BondServer is not modified.
- **Model axes:** Godot -Z is forward/push, which is Blender +Y. Godot +Y is up, which is Blender +Z.
  Export glTF with `export_yup=True`.
- **Model size:** every device model fits a 0.8 m cube centred on its origin, except the balloon. The fan
  and the steering-stick base fill the full 0.8 m along X and Z, so the Mk2 and car layouts in
  `build_hand.gd` still touch.
- **Test command:** `godot --headless --path . --script res://tests/<file>.gd`. A run passes when it
  prints `PASS` and exits 0.
- **Existing tests must keep passing:** `test_bond`, `test_articulation`, `test_ultra_hand`,
  `test_devices`, `test_devices_more`, `test_ride`.

## Review Focus

1. **A game's own `material_overlay` on a part** must come back exactly after release. Test in Task 3.
2. **The held build changing mid-hold** (bond while held, then unbond): parts that leave lose the glow,
   and parts that join gain it. Test in Task 3.
3. **A bonded part freed (`queue_free`) or unbonded behind the hand's back** (`bonds.unbond`, as
   `break_on_impact` does): its blob goes away, with no errors. Test in Task 4.
4. **A glue preview with a zero gap** (the candidate already touching): the preview transform stays
   finite (no NaN basis). Test in Task 4.
5. **Two of the same device, one switched on:** only that one's markings light, because the material is
   per instance. Test in Task 6.

---

### Task 1: `TkDevice.active_changed`

**Files:**
- Modify: `addons/tk_build/devices/device.gd` (the `active` export)
- Test: `tests/test_fx.gd` (new, same harness as `tests/test_ultra_hand.gd`: `extends SceneTree`,
  `check()`, `step()`, `quit(fails)`)

**Interfaces:**
- Produces: `signal active_changed(on: bool)` on `TkDevice`. It is emitted only when the value actually
  changes.

- [ ] **Step 1: Write the failing test.** In `test_fx.gd` `_initialize`, add a `TkDevice` under a
  RigidBody3D and connect a counter. Then:
  - set `active = false` → one emit, with `on == false`;
  - set `active = false` again → still one emit;
  - set `active = true` → two emits.
- [ ] **Step 2: Run and see it fail.** Run `godot --headless --path . --script res://tests/test_fx.gd`.
  Expected: an error, because the signal doesn't exist.
- [ ] **Step 3: Implement.** `@export var active := true: set(v)`. It stores `v` and emits when it
  differs. Keep every existing read of `active` working (`_physics_process`, the demo's
  `_toggle_devices`).
- [ ] **Step 4: Run the tests.** Run `test_fx`, `test_devices` and `test_devices_more`. Expected: PASS.
- [ ] **Step 5: Commit.** `feat: TkDevice emits active_changed`

### Task 2: `UltraHand.bonded`, and blueprints shed fx overlays

**Files:**
- Modify: `addons/tk_build/ultra_hand.gd` (`bond()`, `save_blueprint()`)
- Test: `tests/test_fx.gd`

**Interfaces:**
- Produces: `signal bonded(part: RigidBody3D, other: RigidBody3D, point: Vector3, normal: Vector3)`.
  - It is emitted from `bond()` after `bonds.bond()` returns true, with the candidate dictionary's
    `part`, `other`, `point` and `normal`.
- Produces: the overlay meta contract that Task 3 writes.
  - A `GeometryInstance3D` whose `material_overlay` the fx replaced carries meta `tk_fx_overlay = [prev]`.
    `prev` is a Material or null; it is wrapped in an Array because `set_meta(k, null)` removes the meta.
  - `save_blueprint` puts back `material_overlay = meta[0]` and removes the meta on every
    `GeometryInstance3D` in each duplicate, before packing.

- [ ] **Step 1: Write the failing tests.** Same two-box setup as `test_ultra_hand.gd`.
  - Grab `a`, then bond. Check: `bonded` fired once, with `part == a`, `other == b`, and `point` within
    0.05 m of the face between them.
  - Give `a` a `MeshInstance3D` with `material_overlay = X` and meta `tk_fx_overlay = [null]`. Call
    `save_blueprint(a)` and instantiate the first part's scene. Check: its mesh has a null
    `material_overlay` and no `tk_fx_overlay` meta.
- [ ] **Step 2: Run and see it fail.** Run `test_fx`. Expected: FAIL.
- [ ] **Step 3: Implement both changes in `ultra_hand.gd`.**
- [ ] **Step 4: Run the tests.** Run `test_fx` and `test_ultra_hand`. Expected: PASS.
- [ ] **Step 5: Commit.** `feat: UltraHand emits bonded; blueprints shed fx overlays`

### Task 3: `UltraHandFx`: rim glow

**Files:**
- Create: `addons/tk_build/ultra_hand_fx.gd` (`class_name UltraHandFx extends Node3D`)
- Create: `addons/tk_build/ultra_hand_glow.gdshader` and `addons/tk_build/ultra_hand_glow.tres`
  (a ShaderMaterial using it)
- Test: `tests/test_fx.gd`

**Interfaces:**
- Consumes: `UltraHand.get_held()`, `get_bond_candidate()`, `.bonds`; `BondServer.get_parts()` and
  `get_bond_count()`; the Task 2 meta contract.
- Produces:
  - `@export var hand: UltraHand`
  - `@export var held_overlay: Material = preload("res://addons/tk_build/ultra_hand_glow.tres")`
  - `@export var target_overlay: Material` (default null)
  - `func update_fx(dt: float) -> void`. `_process` calls it; tests call it directly.
  - A null overlay means that effect is off.

- [ ] **Step 1: Write the failing tests.** Give box `a` a mesh whose `material_overlay = G` (the
  "game's own" overlay), and give `b` and a third box `c` plain meshes. Add an `UltraHandFx` with
  `hand` set.
  - Grab `a`, `update_fx(0.016)` → `a`'s mesh overlay is `held_overlay`.
  - Release, `update_fx` → `a`'s overlay is `G` again, with no meta left.
  - Grab `a`, bond to `b`, `update_fx` → `b` glows too.
  - `unbond()` the held `a`, `update_fx` → `b` no longer glows (overlay null, no meta) and `a` still glows.
  - Set `target_overlay = T`. Hold a part with `c` in reach, `update_fx` → `c` has `T`. Move away so
    there's no candidate → `c` is restored.
- [ ] **Step 2: Run and see it fail.** Run `test_fx`. Expected: an error (no `UltraHandFx` class).
- [ ] **Step 3: Write the shader.**
  - `render_mode unshaded, blend_add, depth_draw_never, cull_back`.
  - Uniforms: `vec4 color = vec4(5.0, 5.0, 1.5, 1.0)` (no `source_color`, so HDR passes through),
    `float lower_edge = 0.075`, `float upper_edge = 0.5`, `float threshold = 0.2`.
  - Fragment:
    `f = 1.0 - clamp(dot(NORMAL, VIEW), 0.0, 1.0); ALBEDO = color.rgb * color.a * max(smoothstep(lower_edge, upper_edge, f), threshold);`
- [ ] **Step 4: Implement `update_fx`'s overlay part.**
  - Keep a dictionary of applied instances (instance → which overlay applied).
  - Recompute only when the held part, the candidate's `other`, or `bonds.get_bond_count()` changed since
    last frame.
  - Recompute means: restore every applied instance from its meta, then apply to
    `part.find_children("*", "GeometryInstance3D", true, false)` for each part of the held build, and of
    the target build when `target_overlay` is set.
  - Skip freed instances (`is_instance_valid`).
- [ ] **Step 5: Run the tests.** Run `test_fx`. Expected: PASS.
- [ ] **Step 6: Commit.** `feat: UltraHandFx rim glow on the held build`

### Task 4: `UltraHandFx`: glue preview and joint glue

**Files:**
- Modify: `addons/tk_build/ultra_hand_fx.gd`
- Create: `addons/tk_build/ultra_hand_glue.tres` (StandardMaterial3D: albedo (0.75, 0.95, 0.3),
  emission (0.6, 0.9, 0.2) at energy 1.5, roughness 0.3)
- Test: `tests/test_fx.gd`

**Interfaces:**
- Consumes: `UltraHand.bonded`, `hand.bond_distance`, the candidate's `from`/`point`/`normal`,
  `BondServer.get_part_transform()` and `get_bond_pairs()`.
- Produces (all on `UltraHandFx`):
  - exports:
    - `glue_mesh: Mesh` (default `CapsuleMesh` with radius 0.5, height 1.0)
    - `glue_material: Material` (default `ultra_hand_glue.tres`)
    - `glue_radius := 0.08`
    - `glue_in_time := 1.667`, `glue_out_time := 1.0`
    - `stretch_contraction := 0.15`
    - `joint_mesh: Mesh` (default `SphereMesh`, radius 0.5, height 1.0)
    - `joint_material: Material` (default `ultra_hand_glue.tres`)
    - `joint_size := 0.3`
    - `enum JointVisibility { ALWAYS, WHILE_HOLDING, NEVER }` and
      `@export var joint_visibility := JointVisibility.ALWAYS`
  - `func add_glue(a: RigidBody3D, b: RigidBody3D, point: Vector3, normal: Vector3) -> void`
  - `func get_joint_count() -> int`
  - `func get_glue_alpha() -> float`
  - `var glue_preview: MeshInstance3D` (a child of the fx node)

**Behaviour:**
- **Preview fade.**
  - `_glue_alpha` moves toward 1 at `1 / glue_in_time` per second while a candidate exists. It moves
    toward 0 at `1 / glue_out_time` per second otherwise.
  - The preview keeps the last candidate's endpoints while fading out.
  - It is hidden at alpha 0, or when `glue_mesh` is null.
- **Preview shape.**
  - `gap = from.distance_to(point)`, `stretch = clamp(gap / hand.bond_distance, 0, 1)`.
  - `radius = glue_radius * _glue_alpha * lerp(1.0, 1.0 - stretch_contraction, stretch)`.
  - The basis's Y runs from `from` to `point`, and scale is `(2 * radius, max(gap, 0.001), 2 * radius)`.
  - When `gap < 0.001`, use the candidate `normal` as Y.
- **Joint blobs.**
  - On `hand.bonded`, call `add_glue(part, other, point, normal)`. It makes a `MeshInstance3D` child of
    the fx node: Y along `normal`, scale `(joint_size, joint_size * 0.5, joint_size)`.
  - Store `{node, a, b, local = get_part_transform(a).affine_inverse() * world}`.
  - Each frame, set `node.global_transform = get_part_transform(a) * local`.
  - Visibility follows `joint_visibility` (`WHILE_HOLDING` means while `hand.is_holding()`).
- **Joint removal.**
  - A blob is freed when `a` or `b` is no longer a valid instance.
  - When `get_bond_count()` drops, a blob is freed if `bonds.get_bond_pairs([a, b])` holds neither
    `[0, 1]` nor `[1, 0]`.
  - Mark this with `# ponytail: polls the bond count, O(blobs) only when it drops; add a BondServer unbonded signal if it shows in a profile`.

- [ ] **Step 1: Write the failing tests.**
  - Hold `a` with `b` in reach. `update_fx(0.1)` → `0 < get_glue_alpha() < 0.1`, and `glue_preview` is
    visible.
  - Ten more `update_fx(0.2)` calls → alpha is 1.
  - Move the candidate's gap to 0 (bond distance reached), `update_fx` →
    `glue_preview.global_transform.basis.determinant()` is finite and non-zero.
  - `bond()` → `get_joint_count() == 1`.
  - Release, then move the build: carry it with `hand` or set the assembly's transform, then
    `step(2)` and `update_fx`. The blob's position is within 0.05 m of the joint point moved by the same
    transform.
  - Call `bonds.unbond(a)` directly (not via the hand) and `update_fx` → `get_joint_count() == 0`.
  - Bond again, then `b.queue_free()`, `step(1)`, `update_fx` → count is 0, with no errors printed.
  - With `joint_visibility = WHILE_HOLDING` and nothing held, the blob is hidden.
- [ ] **Step 2: Run and see it fail.** Run `test_fx`. Expected: FAIL.
- [ ] **Step 3: Implement as above.**
- [ ] **Step 4: Run the tests.** Run `test_fx` and `test_ultra_hand`. Expected: PASS.
- [ ] **Step 5: Commit.** `feat: UltraHandFx glue preview and joint glue`

### Task 5: Device models from Blender

**Files:**
- Create: `tools/make_device_models.py`
- Create (generated, committed with their `.import` files): `demo/devices/models/{fan,rocket,cannon,flame_emitter,spring,balloon,hover_stone,time_bomb,shock_emitter,homing_cart,steering_stick,break_on_impact}.glb`
- Test: `tests/test_device_models.gd`

**Interfaces:**
- Produces, for each model, named nodes in the imported scene:
  - one or more meshes named `Marking*`, using a material named `Marking` (emissive teal
    (0.2, 1.0, 0.8), strength 1.0);
  - everything else on a material named `Body` (warm stone (0.62, 0.58, 0.5), roughness 0.8);
  - exactly one mesh named `Front`: the piece that shows the device's working direction.

**Shapes** follow the spec's table. In Godot axes, `Front` is:

| Model | `Front` | Where its centre must be |
|---|---|---|
| fan | mount plate | z < -0.2 |
| rocket | nose cone | z < -0.2 |
| cannon | muzzle | z < -0.2 |
| flame_emitter | nozzle | z < -0.2 |
| steering_stick | lever | z < -0.05 |
| spring | top plate | y > 0.2 |
| balloon | envelope | y > 0.5 |
| hover_stone | slab | y > -0.1 |
| time_bomb | fuse | y > 0.2 |
| shock_emitter | prongs | y > 0.2 |
| homing_cart | front bumper | z < -0.2 |
| break_on_impact | crack lines | anywhere |

- [ ] **Step 1: Write the failing test.** `test_device_models.gd` loads each `.glb` as a PackedScene and
  instantiates it. For each, check:
  - at least one `Marking*` MeshInstance3D;
  - exactly one `Front`, whose AABB centre satisfies its row above;
  - the merged AABB fits `[-0.41, 0.41]^3`, except the balloon;
  - the fan's and steering stick's AABB X and Z extents are ≥ 0.78.
- [ ] **Step 2: Run and see it fail.** Run `test_device_models`. Expected: FAIL (missing files).
- [ ] **Step 3: Write `tools/make_device_models.py`.**
  - Usage line in its header: `blender -b --factory-startup --python tools/make_device_models.py`.
  - One function per device, built from `bpy.ops.mesh.primitive_*` with modifiers applied.
  - It clears the scene per device and exports
    `bpy.ops.export_scene.gltf(filepath=..., export_format='GLB', use_selection=False, export_yup=True, export_apply=True)`.
  - Paths are relative to the script's repo root.
- [ ] **Step 4: Generate the models.** Run the Blender command, then `godot --headless --path . --import`.
  Expected: 12 `.glb` files and their `.import` files.
- [ ] **Step 5: Run the test.** Run `test_device_models`. Expected: PASS.
- [ ] **Step 6: Commit.** `feat: Blender-scripted device models`

### Task 6: Device scenes, the glow switch, and the demo wired up

**Files:**
- Create: `demo/devices/device_glow.gd` and one `demo/devices/<name>.tscn` per model from Task 5
- Modify:
  - `demo/build_hand.gd`: `DEVICES`, `_spawn_device`, `_process`, `_spawn_car`, `_spawn_mk2`, and
    remove the `glue` export
  - `demo/main.tscn`: remove the `Glue` node and its sub-resources; add an `UltraHandFx` node "Fx" with
    `hand = Player/Hand`; set the Hand's `fx`
  - `addons/tk_build/README.md`: a "Visual feedback" section with the `UltraHandFx` exports and what
    each does, plus the `bonded` and `active_changed` signals
- Test: `tests/test_device_looks.gd`

**Interfaces:**
- Consumes: Task 1 `active_changed`, Task 4 `add_glue`, Task 5 models.
- Produces:
  - `device_glow.gd` (`extends Node`) with `@export var on_energy := 4.0`, `@export var off_energy := 0.3`.
    - In `_ready` it finds the sibling `TkDevice` and the `Marking*` meshes under the parent.
    - It gives each mesh a duplicated surface-0 material via `set_surface_override_material`.
    - It applies the current state, and sets `emission_energy_multiplier` on `active_changed`.
  - Each scene's root is a RigidBody3D with:
    - the `DEVICES` mass;
    - `Model` (the `.glb` instance);
    - `Shape` (a box or cylinder roughly matching the model);
    - `Device` (the device script, `active = false`, except `true` for the steering stick);
    - `Glow` (`device_glow.gd`).
  - `DEVICES` entries become `{"name", "scene", "action"}`. Every device including the wheel uses
    `"scene"`, and `_spawn_device` only instantiates.
  - `BuildHand` gets `@export var fx: UltraHandFx`. `_process` only sets
    `candidate = get_bond_candidate()`.
  - `_spawn_car` calls `fx.add_glue(chassis, w, at.origin + Vector3(signf(x) * 0.5, -0.5, z), Vector3(signf(x), 0, 0))`
    for each wheel (rotated by `at.basis` if the car is yawed).
  - `_spawn_mk2` adds glue between the two fans at `at * Vector3.ZERO` (normal `at.basis.x`), and
    between fan 1 and the stick at their shared face (normal `at.basis.y`).

- [ ] **Step 1: Write the failing test.** `test_device_looks.gd`:
  - For every scene in `BuildHand.DEVICES`: instantiate it into a world with a BondServer; check that
    the root is a RigidBody3D whose mass matches a literal copy of today's `DEVICES` masses (fan 3, rocket 3,
    balloon 6, hover stone 25, spring 10, time bomb 3, cannon 1, shock emitter 1, flame emitter 1, homing cart 30,
    steering stick 1, break on impact 1, wheel 2), has a CollisionShape3D, and (all but the
    wheel) has a TkDevice child.
  - Make two fan instances. Set the first one's `Device.active = true` and wait `step(1)`. Check: the
    first fan's marking `emission_energy_multiplier == 4.0`, and the second's `== 0.3`.
- [ ] **Step 2: Run and see it fail.** Run `test_device_looks`. Expected: FAIL.
- [ ] **Step 3: Create the scenes and `device_glow.gd`; update `build_hand.gd`, `main.tscn` and the README.**
- [ ] **Step 4: Run every test.** Run `test_device_looks`, `test_fx`, `test_device_models`,
  `test_ultra_hand`, `test_devices`, `test_devices_more`, `test_ride`, `test_bond` and
  `test_articulation`. Expected: all PASS.
- [ ] **Step 5: Check the demo by eye.** Run `godot --path . demo/main.tscn`. Check:
  - grabbing a crate makes it glow;
  - moving it near another stretches the glue;
  - `G` leaves a blob, and `X` (unbond) removes it;
  - the 1-key fan shows its plate on the push side, and `Z` lights its markings;
  - the car and Mk2 show glue at their joints.

  Screenshot it for the user.
- [ ] **Step 6: Commit.** `feat: demo devices as Blender models with glowing markings; wire UltraHandFx`
