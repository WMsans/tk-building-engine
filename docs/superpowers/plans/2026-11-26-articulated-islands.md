# Articulated Islands Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Let a part declare a joint so it keeps its own physics body while the rest of the build stays welded, giving TotK-style wheels, hinges, fans and stabilizers without giving up 1000-part builds.

**Architecture:** A `tk_joint()` method on any child of a part makes that part a *hub*. `BondServer` welds islands over **rigid** edges only, leaves a hub as its own one-part body, and connects it to each neighbouring island with one `HingeJoint3D`. Cost scales with hubs, not parts. Devices are child nodes of a part that re-resolve their island from `bonds.body_of(part)` every tick (no attach callbacks), and either apply a force at the part's anchor or drive the joint motor.

**Tech Stack:** Godot 4.7, C++ GDExtension (godot-cpp pinned at `507ed9d840c01a3c5b2a39af8bb4000bfac30bf5`), GDScript for the hand and the devices, headless SceneTree scripts as the test runner.

**Spec:** `docs/superpowers/specs/2026-11-26-articulated-islands-design.md`

## Global Constraints

- `max_parts` stays 1000 (total parts per build). New `max_islands` = 32 (simulated bodies per build).
- Parts stay plain `RigidBody3D` nodes. No custom body class, nothing required on a part scene.
- Existing `BondServer` methods keep their meaning: `bond`, `bond_all`, `unbond`, `body_of`, `part_from_hit`, `get_parts`, `get_bond_pairs`, `get_part_transform`, `find_bond`, `max_parts`.
- Only two C++ files may change: `addons/tk_build/src/bond_server.h` and `addons/tk_build/src/bond_server.cpp`. No new `.cpp` (SConstruct globs `src/*.cpp`, a new file would need no change, but don't add one).
- Hinge axis is the joint frame's **Z**; joint anchor is the hub's part-local `anchor` transform. Confirmed by the
  spike, along with the 4.7 API names: `HingeJoint3D.FLAG_ENABLE_MOTOR`, `PARAM_MOTOR_TARGET_VELOCITY`,
  `PARAM_MOTOR_MAX_IMPULSE`, `PARAM_LIMIT_LOWER`, `PARAM_LIMIT_UPPER`.
- A `RigidBody3D` freed while jointed must not leave a joint behind: `sync()` walks the joint records every frame
  (at most 32) and drops any whose hub or island is gone.
- After any C++ edit: `addons/tk_build/build.sh` must succeed before tests run.
- Test commands (run from the repo root):
  - `godot --headless --path . --script res://tests/test_bond.gd`
  - `godot --headless --path . --script res://tests/test_articulation.gd`
  - `godot --headless --path . --script res://tests/test_ultra_hand.gd`
  - Each prints `  ok  ` / `  FAIL` per check and exits with the failure count.
- The 15 checks in `tests/test_ultra_hand.gd` must pass at the end of every task.
- Deviation from the spec, decided here: devices have no `tk_attach`/`tk_detach`. They resolve `island = bonds.body_of(part)` in their own tick. One fewer callback into GDScript from the weld path.

## Review Focus

- **A freed part or freed `BondServer` while welded.** Today this leaves parts out of physics; with joints it can leave a joint pointing at a freed body. Expect no crash and no phantom collision — Task 2 must handle a hub that leaves the tree.
- **Bond order inside `bond_all`.** A blueprint batch lists pairs in arbitrary order and may put the hub in the middle. Expect the same build whichever order the pairs come in — Task 2.
- **`tk_joint()` returning something unusable** (empty dictionary, `min` > `max`, a zero basis). Expect the bond to be refused or the joint clamped, never a crash — Task 2.
- **A build at `max_islands`.** Expect the bond to be refused and the build left exactly as it was, not half-regrouped — Task 5.
- **A sleeping island with a powered hub.** Expect the motor to wake it and the hub to spin, not the pair to sit frozen — Task 9.

---

### Task 1: Lock today's weld behaviour

**Files:**
- Create: `tests/test_bond.gd`

**Interfaces:**
- Consumes: existing `BondServer` API only.
- Produces: `test_bond.gd` as the regression net every later task runs.

- [ ] **Step 1: Write the test**

```gdscript
# godot --headless --path . --script res://tests/test_bond.gd
extends SceneTree

var fails := 0

func check(ok: bool, what: String) -> void:
	print(("  ok   " if ok else "  FAIL ") + what)
	if not ok: fails += 1

func box(pos: Vector3) -> RigidBody3D:
	var b := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	b.add_child(cs)
	b.position = pos
	return b

func step(n: int) -> void:
	for i in n: await physics_frame

func _initialize() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var floor := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor.add_child(fs)
	world.add_child(floor)
	var bonds := BondServer.new()
	world.add_child(bonds)
	var a := box(Vector3(0, 0.5, 0))
	var b := box(Vector3(1, 0.5, 0))
	var c := box(Vector3(2, 0.5, 0))
	var d := box(Vector3(3, 0.5, 0))
	var e := box(Vector3(4, 0.5, 0))
	for n in [a, b, c, d, e]: world.add_child(n)
	await step(2)

	print("weld")
	check(bonds.bond(a, b), "bond succeeds")
	check(bonds.get_bond_count() == 1, "bond adds one edge")
	check(bonds.body_of(a) == bonds.body_of(b) and bonds.is_assembly(bonds.body_of(a)), "two parts share one island body")
	check(bonds.get_parts(a).size() == 2, "the island reports 2 parts")
	check(is_equal_approx(bonds.body_of(a).mass, 2.0), "island mass is the sum of its parts")

	print("batch")
	check(bonds.bond_all([[b, c], [c, d], [a, c]]) == 3, "bond_all adds every pair")
	check(bonds.get_parts(a).size() == 4 and bonds.get_bond_count() == 4, "the batch welded one island of 4")

	print("hit mapping")
	var p := bonds.part_from_hit(bonds.body_of(a), 0)
	check(p in [a, b, c, d], "a shape hit on the island maps back to a part")

	print("unbond")
	check(bonds.unbond(c) == 3, "unbond drops every edge of that part")
	check(bonds.get_parts(a).size() == 2 and bonds.get_bond_count() == 1 and bonds.body_of(c) == c, "the rest regroups, the freed part is its own body")

	print("cap")
	bonds.max_parts = 2
	check(not bonds.bond(a, e) and bonds.get_bond_count() == 1, "a bond that would pass max_parts is refused")

	print("blueprint pairs")
	var pairs := bonds.get_bond_pairs(bonds.get_parts(a))
	check(pairs.size() == 1, "get_bond_pairs reports the surviving bond")

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
```

- [ ] **Step 2: Run it**

Run: `godot --headless --path . --script res://tests/test_bond.gd`
Expected: every line `ok`, last line `PASS`, exit 0. If any check fails, the invariant stated is wrong — fix the test, not the code, and say so in the commit message.

- [ ] **Step 3: Commit**

```bash
git add tests/test_bond.gd
git commit -m "test: characterise the welded-island behaviour before articulation"
```

---

### Task 2: Hubs and joints in `regroup`

**Files:**
- Modify: `addons/tk_build/src/bond_server.h`
- Modify: `addons/tk_build/src/bond_server.cpp`
- Create: `tests/hub.gd` (test double: a child node that declares a joint)
- Create: `tests/test_articulation.gd`

**Interfaces:**
- Consumes: Task 1's `test_bond.gd`.
- Produces:
  - `bool BondServer::is_hub(RigidBody3D *p_part) const`
  - `int BondServer::get_joint_count() const`
  - `Joint3D *BondServer::get_joint(RigidBody3D *p_hub)` — the first joint on that hub, or `nullptr`
  - `Part` gains `Transform3D anchor`, `float limit_lower`, `float limit_upper`, `float motor_force`, `bool hub`.

- [ ] **Step 1: Write the tests**

`tests/hub.gd` — a stand-in device that declares a joint, so Tasks 2-8 need no real wheel:

```gdscript
extends Node
## Test double: any child of a part that has tk_joint() makes that part a hub.

@export var min_deg := -180.0
@export var max_deg := 180.0
@export var anchor := Transform3D()

func tk_joint() -> Dictionary:
	return {anchor = anchor, type = "hinge", min = min_deg, max = max_deg, motor_force = 20.0}
```

`tests/test_articulation.gd` — first block:

```gdscript
# godot --headless --path . --script res://tests/test_articulation.gd
extends SceneTree

var fails := 0

func check(ok: bool, what: String) -> void:
	print(("  ok   " if ok else "  FAIL ") + what)
	if not ok: fails += 1

func box(pos: Vector3) -> RigidBody3D:
	var b := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	b.add_child(cs)
	b.position = pos
	return b

## A part that declares a hinge. `min_deg`/`max_deg` default to a free-spinning wheel.
func hub(pos: Vector3, min_deg := -180.0, max_deg := 180.0) -> RigidBody3D:
	var b := box(pos)
	var j = load("res://tests/hub.gd").new()
	j.min_deg = min_deg
	j.max_deg = max_deg
	b.add_child(j)
	return b

func step(n: int) -> void:
	for i in n: await physics_frame

func _initialize() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	world.add_child(floor_body)
	var bonds := BondServer.new()
	world.add_child(bonds)

	var a := box(Vector3(0, 0.5, 0))
	var b := box(Vector3(1, 0.5, 0))
	var w := hub(Vector3(2, 0.5, 0))
	for n in [a, b, w]: world.add_child(n)
	await step(2)

	print("hub detection")
	check(bonds.is_hub(w) and not bonds.is_hub(a), "a part whose child has tk_joint() is a hub")

	print("weld around the hub")
	check(bonds.bond_all([[a, b], [b, w]]) == 2, "both bonds are accepted")
	check(bonds.body_of(a) == bonds.body_of(b) and bonds.is_assembly(bonds.body_of(a)), "the rigid pair welded")
	check(bonds.body_of(w) == w and not bonds.is_assembly(w), "the hub keeps its own body")
	check(bonds.get_joint_count() == 1 and bonds.get_joint(w) is HingeJoint3D, "one hinge joint attaches it")

	print("joint placement")
	var j := bonds.get_joint(w)
	check(j.global_transform.origin.distance_to(w.global_position) < 0.02, "the joint sits on the hub's anchor")
	check(j.node_a == j.get_path_to(bonds.body_of(a)) and j.node_b == j.get_path_to(w), "the joint spans the island and the hub")

	print("the hinge actually moves")
	bonds.body_of(a).freeze = true
	w.sleeping = false
	j.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, true)
	j.set_param(HingeJoint3D.PARAM_MOTOR_TARGET_VELOCITY, 5.0)
	j.set_param(HingeJoint3D.PARAM_MOTOR_MAX_IMPULSE, 20.0)
	await step(60)
	check(absf(w.angular_velocity.z) > 4.0, "the hub spins about the joint axis (%.2f rad/s)" % absf(w.angular_velocity.z))

	print("unbond removes the joint")
	check(bonds.unbond(w) == 1 and bonds.get_joint_count() == 0, "unbonding the hub drops its joint")
	check(bonds.get_parts(a).size() == 2, "the island is untouched")

	print("freed hub")
	var w2 := hub(Vector3(0, 0.5, 3))
	world.add_child(w2)
	await step(2)
	bonds.bond(w2, b)
	check(bonds.get_joint_count() == 1, "second hub jointed")
	w2.queue_free()
	await step(2)
	bonds.bond(box(Vector3(0, 0.5, 6)), a) # any weld: a tree change
	await step(2)
	check(bonds.get_joint_count() == 0, "a hub that left the tree takes its joint with it")

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
```

- [ ] **Step 2: Run it to see it fail**

Run: `godot --headless --path . --script res://tests/test_articulation.gd`
Expected: FAIL — `is_hub` does not exist on `BondServer` (script error), or the first check fails.

- [ ] **Step 3: Implement in `bond_server.h`**

```cpp
class Joint3D; // scene/3d/joint_3d.hpp

// public:
bool is_hub(RigidBody3D *p_part) const;
int get_joint_count() const { return (int)joints.size(); }
Joint3D *get_joint(RigidBody3D *p_hub);

// Part gains:
//   bool hub = false;            // a child declares tk_joint()
//   Transform3D anchor;          // part-local joint frame
//   float limit_lower = -180.0f, limit_upper = 180.0f, motor_force = 20.0f;
// private:
struct JointRec { uint64_t island = 0; Joint3D *joint = nullptr; };
std::unordered_map<uint64_t, std::vector<JointRec>> joints; // hub id -> one per island
void scan_hub(uint64_t p_part);           // fills the hub fields from a child's tk_joint()
void make_joints(uint64_t p_hub);         // one per neighbouring island, none twice
void drop_joints(uint64_t p_hub);
void drop_joints_to(uint64_t p_island);   // called from retire()
bool rigid_edge(uint64_t p_a, uint64_t p_b) const; // edge exists and neither end is a hub
```

- [ ] **Step 4: Implement in `bond_server.cpp`**

`scan_hub`: for each child of the part, if `child->has_method("tk_joint")`, take the returned `Dictionary`, set `Part::hub = true`, read `anchor` (Transform3D), `min`, `max`, `motor_force` (floats, degrees); clamp `limit_upper >= limit_lower`; return after the first child that declares one. Called from `regroup` for every part in `p_ids` before components are computed.

`rigid_edge`: `!parts[a].hub && !parts[b].hub` and `b` is in `adj[a]`.

`regroup`: replace the component walk over `adj` with a walk over `rigid_edge` only, starting from non-hub parts. A part with no rigid neighbour becomes its own body (the existing lone-part branch). **A hub is never absorbed**: give it `parts[id].assembly = 0`, put its body back in the space, restore `snap` pose and velocity, exactly like the current lone-part branch. After every island exists, call `make_joints` for each hub in `p_ids`.

`make_joints`: for each neighbour of the hub, resolve `island = parts[n].assembly ? parts[n].assembly : n`; skip duplicates and skip itself; `memnew(HingeJoint3D)`, `add_child`, `set_global_transform(hub->get_global_transform() * anchor)`, `set_node_a(get_path_to(island body))`, `set_node_b(get_path_to(hub))`, then limits (`FLAG_USE_LIMIT` only when `limit_lower > -180 || limit_upper < 180`, `PARAM_LIMIT_LOWER/UPPER`, `PARAM_MOTOR_MAX_IMPULSE`) and record it in `joints[hub]`. Paths are set before the transform is allowed to drift — set transform first, then paths, then params, then re-set the transform once more (Godot caches each body's frame on path assignment).

`drop_joints`: `remove_child(j); j->free();` immediately (not `queue_free`, the island may be freed in the same call), clear the vector.

`retire`: call `drop_joints_to(p_asm)` and erase any hub records whose island is that id.

`reweld`: after the `parts.erase(id)` branch for a freed or out-of-tree part, call `drop_joints(id)` and drop its bonds like the code already does. `sync()`'s broken-island path already routes through `reweld`.

`sync()`: at the top, walk `joints` and `drop_joints` for any record whose hub or island is no longer a live node
in the tree (`rb()` returns null). This is the only thing that catches a hub freed without a weld touching it, and
the list is at most 32 long. Then the existing assembly loop.

`_bind_methods`: bind `is_hub`, `get_joint_count`, `get_joint`.

- [ ] **Step 5: Rebuild**

Run: `addons/tk_build/build.sh`
Expected: `==> Done.` Note: `bind` errors on `get_joint` returning a `Joint3D*` are resolved by including `scene/3d/joint_3d.hpp` and `scene/3d/hinge_joint_3d.hpp`.

- [ ] **Step 6: Run the tests**

Run each of:
- `godot --headless --path . --script res://tests/test_articulation.gd` → all `ok`, `PASS`
- `godot --headless --path . --script res://tests/test_bond.gd` → `PASS`
- `godot --headless --path . --script res://tests/test_ultra_hand.gd` → `PASS`

- [ ] **Step 7: Commit**

```bash
git add addons/tk_build/src/bond_server.h addons/tk_build/src/bond_server.cpp tests/hub.gd tests/test_articulation.gd
git commit -m "feat: articulated islands — a part that declares tk_joint() keeps its own body on a hinge"
```

---

### Task 3: One joint per island, at most

**Files:**
- Modify: `addons/tk_build/src/bond_server.cpp`
- Modify: `tests/test_articulation.gd`

**Interfaces:**
- Consumes: `make_joints`, `get_joint_count` from Task 2.
- Produces: nothing new; the "one joint per (hub, island) pair" rule.

- [ ] **Step 1: Add the tests** (before the `PASS` line of `tests/test_articulation.gd`)

```gdscript
	print("a hub between two loose parts")
	var p1 := box(Vector3(0, 0.5, -6))
	var p2 := box(Vector3(0, 0.5, -12))
	var w3 := hub(Vector3(0, 0.5, -9))
	for n in [p1, p2, w3]: world.add_child(n)
	await step(2)
	check(bonds.bond_all([[w3, p1], [w3, p2]]) == 2, "both sides of the hub are bonded")
	check(bonds.body_of(p1) == p1 and bonds.body_of(p2) == p2, "the two sides are not welded through the hub")
	check(bonds.get_joint_count() == 2, "one joint per island")

	print("twice to the same island")
	var n1 := box(Vector3(3, 0.5, 40))
	var n2 := box(Vector3(4, 0.5, 40))
	var h := hub(Vector3(3.5, 0.5, 41))
	for n in [n1, n2, h]: world.add_child(n)
	await step(2)
	bonds.bond(n1, n2)
	var before := bonds.get_joint_count()
	check(bonds.bond(h, n1) and bonds.bond(h, n2), "the hub bonds to two parts of the same island")
	check(bonds.get_joint_count() == before + 1, "the second bond adds no second joint")
	check(bonds.body_of(n1) == bonds.body_of(n2), "the island is untouched by the hub")
```

- [ ] **Step 2: Run it to see it fail**

Run: `godot --headless --path . --script res://tests/test_articulation.gd`
Expected: FAIL on `one joint per island` (two joints, or a weld through the hub).

- [ ] **Step 3: Implement**

`make_joints` already skips islands it has seen; the failure mode is the `island` resolution for a neighbour that is itself a part with `assembly == 0` — resolve through `parts[n].assembly` first, and skip a neighbour equal to the hub. `regroup`'s rigid walk must also skip a hub neighbour even when `adj` has the edge (that is what `rigid_edge` returns false for).

- [ ] **Step 4: Rebuild and test**

Run: `addons/tk_build/build.sh && godot --headless --path . --script res://tests/test_articulation.gd && godot --headless --path . --script res://tests/test_bond.gd && godot --headless --path . --script res://tests/test_ultra_hand.gd`
Expected: all `PASS`.

- [ ] **Step 5: Commit**

```bash
git add addons/tk_build/src/bond_server.cpp tests/test_articulation.gd
git commit -m "fix: one joint per (hub, island) pair, never a weld through a hub"
```

---

### Task 4: The hub does not collide with its own island

**Files:**
- Modify: `addons/tk_build/src/bond_server.cpp`
- Modify: `tests/test_articulation.gd`

**Interfaces:**
- Consumes: `make_joints`, `drop_joints` from Task 2.
- Produces: nothing new.

- [ ] **Step 1: Add the test**

```gdscript
	print("flush against the island")
	var w5 := hub(Vector3(3.5, 0.5, 20))
	world.add_child(w5)
	var c5 := box(Vector3(3.0, 0.5, 20)) # 0.5 m apart: the faces touch
	world.add_child(c5)
	await step(2)
	bonds.bond(w5, c5)
	check(bonds.body_of(c5).get_collision_exceptions().has(w5), "the island ignores the hub")
	check(w5.get_collision_exceptions().has(bonds.body_of(c5)), "the hub ignores the island")
```

- [ ] **Step 2: Run it to see it fail**

Run: `godot --headless --path . --script res://tests/test_articulation.gd`
Expected: FAIL on both exception checks.

- [ ] **Step 3: Implement**

In `make_joints`, after recording the joint: `rb(island)->add_collision_exception_with(hub); hub->add_collision_exception_with(rb(island));`. In `drop_joints_to`/`drop_joints`, remove both directions with `remove_collision_exception_with` before freeing the joint — only for pairs created here, never touch exceptions the game added itself, so track them on `JointRec` (`uint64_t island` is enough; the exception exists iff the record exists).

- [ ] **Step 4: Rebuild and test**

Run: `addons/tk_build/build.sh && godot --headless --path . --script res://tests/test_articulation.gd && godot --headless --path . --script res://tests/test_bond.gd && godot --headless --path . --script res://tests/test_ultra_hand.gd`
Expected: all `PASS`.

- [ ] **Step 5: Commit**

```bash
git add addons/tk_build/src/bond_server.cpp tests/test_articulation.gd
git commit -m "feat: a hub never collides with the island it hangs off"
```

---

### Task 5: `max_islands`, with a clean refusal

**Files:**
- Modify: `addons/tk_build/src/bond_server.h`
- Modify: `addons/tk_build/src/bond_server.cpp`
- Modify: `tests/test_articulation.gd`

**Interfaces:**
- Consumes: Task 2's `regroup`.
- Produces: `int max_islands` (property, default 32), `int BondServer::get_island_count(RigidBody3D *p_part_or_body) const` — islands in that part's build.

- [ ] **Step 1: Add the test**

```gdscript
	print("island budget")
	var s1 := box(Vector3(0, 0.5, 30))
	var s2 := box(Vector3(1, 0.5, 30))
	var h1 := hub(Vector3(2, 0.5, 30))
	var h2 := hub(Vector3(3, 0.5, 30))
	for n in [s1, s2, h1, h2]: world.add_child(n)
	await step(2)
	var saved := bonds.max_islands
	bonds.max_islands = 3
	check(bonds.bond(s1, s2) and bonds.get_island_count(s1) == 1, "two welded parts are one island")
	check(bonds.bond(h1, s1) and bonds.get_island_count(s1) == 2, "a hub adds a body")
	check(not bonds.bond(h2, s1), "the bond that would make a third body is refused")
	check(bonds.get_island_count(s1) == 2 and bonds.get_bond_count() == 2, "the build is left exactly as it was")
	bonds.max_islands = saved
```

- [ ] **Step 2: Run it to see it fail**

Run: `godot --headless --path . --script res://tests/test_articulation.gd`
Expected: script error — `max_islands` and `get_island_count` do not exist.

- [ ] **Step 3: Implement**

`get_island_count(part)`: over the part's build (all edges, as Task 6 will define it — for now `component(id)` is enough), count distinct `parts[id].assembly ? assembly : id` values.

`bond_all`: keep a record of the edges added in this call. After `reweld(ids)`, compute `get_island_count` for each touched part; if any exceeds `max_islands`, remove the recorded edges with `remove_edge`, `reweld(ids)` again, and return 0. Log nothing (a refusal is a normal outcome).

`max_islands` gets a public member, `set_max_islands`/`get_max_islands`, `ADD_PROPERTY` next to `max_parts`.

- [ ] **Step 4: Rebuild and test**

Run: `addons/tk_build/build.sh && godot --headless --path . --script res://tests/test_articulation.gd && godot --headless --path . --script res://tests/test_bond.gd && godot --headless --path . --script res://tests/test_ultra_hand.gd`
Expected: all `PASS`.

- [ ] **Step 5: Commit**

```bash
git add addons/tk_build/src/bond_server.h addons/tk_build/src/bond_server.cpp tests/test_articulation.gd
git commit -m "feat: cap a build at max_islands bodies, refusing the bond that would pass it"
```

---

### Task 6: A build is bigger than an island

**Files:**
- Modify: `addons/tk_build/src/bond_server.h`
- Modify: `addons/tk_build/src/bond_server.cpp`
- Modify: `addons/tk_build/ultra_hand.gd`
- Modify: `tests/test_articulation.gd`

**Interfaces:**
- Consumes: Task 2's hub graph.
- Produces:
  - `std::vector<uint64_t> BondServer::build_of(uint64_t p_part) const` — the connected component over *all* edges.
  - `RigidBody3D *BondServer::lead_body(RigidBody3D *p_part) const` — the island in that build with the most parts.
  - `get_parts`, `unbond` switch from `ids_of` to `build_of`.
  - `UltraHand._hold()` caches `bonds.lead_body(part)` instead of `bonds.body_of(part)`.

- [ ] **Step 1: Add the test**

```gdscript
	print("a build across a joint")
	var k1 := box(Vector3(0, 0.5, 40))
	var k2 := box(Vector3(1, 0.5, 40))
	var k3 := box(Vector3(2, 0.5, 40))
	var kw := hub(Vector3(3, 0.5, 40))
	for n in [k1, k2, k3, kw]: world.add_child(n)
	await step(2)
	bonds.bond_all([[k1, k2], [k2, k3], [k3, kw]])
	check(bonds.get_parts(kw).size() == 4, "get_parts on a hub reports the whole build")
	check(bonds.get_parts(k1).size() == 4, "and from a welded part too")
	check(bonds.lead_body(kw) == bonds.body_of(k1), "lead_body is the biggest island")
	check(bonds.lead_body(k1) == bonds.body_of(k1), "lead_body of a welded part is its own island")

	print("the hand lifts the build by the hub")
	var cam := Camera3D.new()
	world.add_child(cam)
	cam.global_position = kw.global_position + Vector3(0, 0, 3)
	cam.look_at(kw.global_position)
	var hand := UltraHand.new()
	hand.bonds = bonds
	hand.camera = cam
	world.add_child(hand)
	await step(2)
	check(hand.grab() and hand.get_held() == kw, "the ray grabs the hub")
	check(hand.body == bonds.body_of(k1), "the hand drives the big island, not the hub")
	cam.global_position += Vector3(0, 4, 0)
	await step(60)
	check(kw.global_position.y > 3.5 and k1.global_position.y > 3.5, "hub and build both come up")
	hand.release()
```

- [ ] **Step 2: Run it to see it fail**

Run: `godot --headless --path . --script res://tests/test_articulation.gd`
Expected: FAIL — `lead_body` does not exist; `get_parts(kw)` returns 1.

- [ ] **Step 3: Implement**

`build_of`: same walk as `component` but from a part id, over `adj` (all edges). Accept an island id too (a body the
server made): resolve it to its parts and walk from those, so `get_parts(body_of(part))` keeps working.
`ids_of` keeps its island meaning (used by `sync` and `find_bond`).
`get_parts` uses `build_of`. `unbond` uses `build_of(p_part)` for its reweld set, so joints and islands around the part are rebuilt.
`get_island_count` (Task 5) switches from `component` to `build_of`, so a build joined only through joints is
measured across all of it.
`lead_body`: resolve each id in `build_of` to its island id (`parts[id].assembly ? assembly : id`), count parts per island via `assemblies[asm].parts.size()` (a hub has 1), and return the `RigidBody3D` of the biggest; ties go to the lowest instance id.
`_bind_methods`: bind `lead_body`.
`ultra_hand.gd` `_hold()`: `body = bonds.lead_body(part)`. Nothing else changes — `_physics_process`'s `bonds.body_of(part) != body` check must become `bonds.lead_body(part) != body` or a hub grab will re-hold every frame.

- [ ] **Step 4: Rebuild and test**

Run: `addons/tk_build/build.sh && godot --headless --path . --script res://tests/test_articulation.gd && godot --headless --path . --script res://tests/test_bond.gd && godot --headless --path . --script res://tests/test_ultra_hand.gd`
Expected: all `PASS`.

- [ ] **Step 5: Commit**

```bash
git add addons/tk_build/src/bond_server.h addons/tk_build/src/bond_server.cpp addons/tk_build/ultra_hand.gd tests/test_articulation.gd
git commit -m "feat: a build spans its joints; the hand lifts the biggest island of it"
```

---

### Task 7: Forces at a part's anchor

**Files:**
- Modify: `addons/tk_build/src/bond_server.h`
- Modify: `addons/tk_build/src/bond_server.cpp`
- Modify: `tests/test_articulation.gd`

**Interfaces:**
- Consumes: `xform_of`, `snap`'s CoM expression, `body_of`.
- Produces: `void BondServer::apply_at_part(RigidBody3D *p_body, RigidBody3D *p_part, const Vector3 &p_force)` — applies `p_force` on the body simulating `p_part` at `p_part`'s origin. `p_body` may be `null`, in which case it is resolved with `body_of`.

- [ ] **Step 1: Add the test**

```gdscript
	print("force at a part's anchor")
	var f1 := box(Vector3(0, 0.5, 50))
	var f2 := box(Vector3(2, 0.5, 50))
	for n in [f1, f2]: world.add_child(n)
	await step(30) # let them settle
	bonds.bond(f1, f2)
	var island := bonds.body_of(f1)
	island.sleeping = false
	var spin := island.angular_velocity.length()
	for i in 10:
		bonds.apply_at_part(island, f2, Vector3(0, -50, 0)) # off centre: should torque it
		await physics_frame
	check(island.angular_velocity.length() > spin + 0.2, "a force at one end spins the island (%.2f rad/s)" % island.angular_velocity.length())

	var g1 := box(Vector3(0, 0.5, 60))
	var g2 := box(Vector3(2, 0.5, 60))
	for n in [g1, g2]: world.add_child(n)
	await step(30)
	bonds.bond(g1, g2)
	var island2 := bonds.body_of(g1)
	island2.sleeping = false
	var before := island2.linear_velocity.length()
	for i in 10:
		bonds.apply_at_part(null, g1, Vector3(0, 0, 50)) # null body: resolved by body_of
		await physics_frame
	check(island2.linear_velocity.z > before + 0.1, "a force with no body given moves the island (%.2f m/s)" % island2.linear_velocity.z)
```

- [ ] **Step 2: Run it to see it fail**

Run: `godot --headless --path . --script res://tests/test_articulation.gd`
Expected: script error — `apply_at_part` does not exist.

- [ ] **Step 3: Implement**

```cpp
void BondServer::apply_at_part(RigidBody3D *p_body, RigidBody3D *p_part, const Vector3 &p_force) {
	ERR_FAIL_NULL(p_part);
	RigidBody3D *b = p_body ? p_body : body_of(p_part);
	ERR_FAIL_NULL(b);
	Vector3 at = xform_of(p_part->get_instance_id()).origin;
	Vector3 com = b->get_global_transform().xform(
			b->get_center_of_mass_mode() == RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM ? b->get_center_of_mass() : Vector3());
	b->apply_force(p_force, at - com);
}
```

Bind it. If the test's direction is inverted (Godot's `position` argument being relative to the origin rather than the centre of mass), flip the sign of the offset — the test only asserts that an off-centre force spins and a centred one translates.

- [ ] **Step 4: Rebuild and test**

Run: `addons/tk_build/build.sh && godot --headless --path . --script res://tests/test_articulation.gd && godot --headless --path . --script res://tests/test_bond.gd && godot --headless --path . --script res://tests/test_ultra_hand.gd`
Expected: all `PASS`.

- [ ] **Step 5: Commit**

```bash
git add addons/tk_build/src/bond_server.h addons/tk_build/src/bond_server.cpp tests/test_articulation.gd
git commit -m "feat: apply_at_part — a force at a part's anchor on the body that simulates it"
```

---

### Task 8: Contacts reach the parts

**Files:**
- Modify: `addons/tk_build/src/bond_server.h`
- Modify: `addons/tk_build/src/bond_server.cpp`
- Modify: `tests/test_articulation.gd`

**Interfaces:**
- Consumes: `part_from_hit`, `make_assembly`.
- Produces: signal `part_contact(part: RigidBody3D, other: Node, point: Vector3, normal: Vector3, impulse: Vector3)`. Monitoring is on for an island iff any of its parts has meta `tk_contacts`.

- [ ] **Step 1: Add the test**

```gdscript
	print("contact events")
	var c_a := box(Vector3(0, 4, 70))
	var c_b := box(Vector3(1, 4, 70))
	c_a.set_meta("tk_contacts", true)
	for n in [c_a, c_b]: world.add_child(n)
	await step(2)
	var hits := []
	bonds.part_contact.connect(func(part: RigidBody3D, _other, _p, _n, _i): hits.append(part))
	bonds.bond(c_a, c_b)
	await step(2)
	check(bonds.body_of(c_a).contact_monitor, "an island with a part that opted in monitors contacts")
	await step(90) # falls 4 m onto the floor
	check(hits.has(c_a), "the signal names the part that touched the floor")
	check(not hits.has(null), "every contact maps back to a real part")

	var d_a := box(Vector3(6, 4, 70))
	var d_b := box(Vector3(7, 4, 70))
	for n in [d_a, d_b]: world.add_child(n)
	await step(2)
	var quiet := []
	bonds.part_contact.connect(func(part: RigidBody3D, _o, _p, _n, _i): quiet.append(part))
	bonds.bond(d_a, d_b)
	await step(90)
	check(quiet.is_empty() and not bonds.body_of(d_a).contact_monitor, "no opt-in, no monitoring, no cost")
```

- [ ] **Step 2: Run it to see it fail**

Run: `godot --headless --path . --script res://tests/test_articulation.gd`
Expected: FAIL — no `part_contact` signal.

- [ ] **Step 3: Implement**

`make_assembly`: if any part in `p_ids` has meta `tk_contacts`, `a->set_contact_monitor(true); a->set_max_contacts_reported(4);`. Same for a hub's own body in `regroup`.
`_notification`: add `NOTIFICATION_INTERNAL_PHYSICS_PROCESS`; enable it with `set_physics_process_internal(true)` in `NOTIFICATION_READY`. In it, for every assembly (and hub with monitoring): `PhysicsDirectBodyState3D *st = PhysicsServer3D::body_get_direct_state(body rid)`; if `st` is null or has no contacts, skip; for each contact `i`, `part_from_hit(body, st->get_contact_local_shape(i))`, skip nulls, `emit_signal("part_contact", part, st->get_contact_collider_object(i), st->get_contact_local_position(i), st->get_contact_local_normal(i), st->get_contact_impulse(i))`.
`_bind_methods`: `ADD_SIGNAL(MethodInfo("part_contact", ...))` with the five argument types.

- [ ] **Step 4: Rebuild and test**

Run: `addons/tk_build/build.sh && godot --headless --path . --script res://tests/test_articulation.gd && godot --headless --path . --script res://tests/test_bond.gd && godot --headless --path . --script res://tests/test_ultra_hand.gd`
Expected: all `PASS`.

- [ ] **Step 5: Commit**

```bash
git add addons/tk_build/src/bond_server.h addons/tk_build/src/bond_server.cpp tests/test_articulation.gd
git commit -m "feat: part_contact signal, opt-in per part, mapped through the island's shapes"
```

---

### Task 9: Three sample devices

**Files:**
- Create: `addons/tk_build/devices/device.gd`
- Create: `addons/tk_build/devices/wheel.gd`
- Create: `addons/tk_build/devices/fan.gd`
- Create: `addons/tk_build/devices/stabilizer.gd`
- Modify: `addons/tk_build/src/bond_server.cpp` (add itself to the `bond_server` group)
- Create: `tests/test_devices.gd`
- Modify: `demo/wheel.tscn` (add the device child)

**Interfaces:**
- Consumes: `get_joint`, `apply_at_part`, `body_of`.
- Produces:
  - `class_name TkDevice extends Node` with `var part: RigidBody3D`, `var bonds: BondServer`, `var island: RigidBody3D`, `func tk_tick(dt: float) -> void` (override), and a `_physics_process` that re-resolves `island` and calls `tk_tick`.
  - `class_name Wheel extends TkDevice` — `tk_joint()` + motor.
  - `class_name Fan extends TkDevice` — `@export var force := 40.0`.
  - `class_name Stabilizer extends TkDevice` — `@export var strength := 6.0`.

- [ ] **Step 1: Write the test**

```gdscript
# godot --headless --path . --script res://tests/test_devices.gd
extends SceneTree

var fails := 0

func check(ok: bool, what: String) -> void:
	print(("  ok   " if ok else "  FAIL ") + what)
	if not ok: fails += 1

func part(pos: Vector3, dev: Node) -> RigidBody3D:
	var b := box(pos)
	if dev:
		b.add_child(dev)
	return b

## A part with no device on it.
func plain(pos: Vector3) -> RigidBody3D:
	return box(pos)

func box(pos: Vector3) -> RigidBody3D:
	var b := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	b.add_child(cs)
	b.position = pos
	return b

func step(n: int) -> void:
	for i in n: await physics_frame

func _initialize() -> void:
	var world := Node3D.new()
	root.add_child(world)
	var floor := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor.add_child(fs)
	world.add_child(floor)
	var bonds := BondServer.new()
	world.add_child(bonds)

	print("wheel")
	var car := plain(Vector3(0, 0.5, 0))
	var w: Wheel = load("res://addons/tk_build/devices/wheel.gd").new()
	w.speed = 5.0
	var wheel_part := part(Vector3(1.5, 0.5, 0), w)
	for n in [car, wheel_part]: world.add_child(n)
	await step(2)
	check(bonds.is_hub(wheel_part), "the wheel part is a hub")
	bonds.bond(wheel_part, car)
	bonds.body_of(car).freeze = true
	await step(60)
	check(absf(wheel_part.angular_velocity.z) > 4.0, "the wheel spins up (%.2f rad/s)" % absf(wheel_part.angular_velocity.z))
	bonds.body_of(car).freeze = false

	print("fan")
	var fan_dev: Fan = load("res://addons/tk_build/devices/fan.gd").new()
	fan_dev.force = 300.0
	var rig := plain(Vector3(0, 0.5, 10))
	var fan_part := part(Vector3(0, 0.5, 11), fan_dev)
	for n in [rig, fan_part]: world.add_child(n)
	await step(2)
	bonds.bond(fan_part, rig)
	var island := bonds.body_of(rig)
	island.sleeping = false
	await step(60)
	check(island.linear_velocity.dot(-fan_part.global_basis.z) > 0.05, "the fan pushes the build (%.2f m/s)" % island.linear_velocity.dot(-fan_part.global_basis.z))

	print("stabilizer")
	var st_dev: Stabilizer = load("res://addons/tk_build/devices/stabilizer.gd").new()
	st_dev.strength = 20.0
	var boat := part(Vector3(0, 3, 20), st_dev)
	boat.gravity_scale = 0.0
	world.add_child(boat)
	await step(2)
	boat.global_rotation_degrees = Vector3(0, 0, 30)
	boat.angular_velocity = Vector3.ZERO
	await step(120)
	check(rad_to_deg(boat.global_basis.y.angle_to(Vector3.UP)) < 10.0, "the stabilizer levels the build (%.1f deg off)" % rad_to_deg(boat.global_basis.y.angle_to(Vector3.UP)))

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
```

Simplify the two ternary expressions while writing the file — they are a shorthand for "a plain part with no device".

- [ ] **Step 2: Run it to see it fail**

Run: `godot --headless --path . --script res://tests/test_devices.gd`
Expected: FAIL — the device scripts do not exist.

- [ ] **Step 3: Implement `device.gd`**

```gdscript
class_name TkDevice
extends Node
## A part's behaviour. Put this node under a RigidBody3D part. Joins that part to its build through the
## BondServer found in the "bond_server" group.

var part: RigidBody3D
var bonds: BondServer
var island: RigidBody3D ## the body that simulates the part (the part itself, or its welded island)

func _ready() -> void:
	part = get_parent() as RigidBody3D
	bonds = get_tree().get_first_node_in_group(&"bond_server")


func _physics_process(dt: float) -> void:
	if bonds == null or part == null:
		return
	island = bonds.body_of(part)
	if island:
		tk_tick(dt)


func tk_tick(_dt: float) -> void:
	pass
```

`bond_server.cpp` `_notification(NOTIFICATION_READY)`: `add_to_group("bond_server");` next to `set_process_internal(true)`.

- [ ] **Step 4: Implement `wheel.gd`**

```gdscript
class_name Wheel
extends TkDevice
## A motorised hinge. Declares tk_joint(), so its part keeps its own body and this drives it.

@export var speed := -6.0 ## rad/s about the joint's Z, relative to the build
@export var max_impulse := 40.0

func tk_joint() -> Dictionary:
	return {anchor = Transform3D(), type = "hinge", min = -180.0, max = 180.0, motor_force = max_impulse}

func tk_tick(_dt: float) -> void:
	var j := bonds.get_joint(part)
	if j == null:
		return
	island.sleeping = false
	part.sleeping = false
	j.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, true)
	j.set_param(HingeJoint3D.PARAM_MOTOR_MAX_IMPULSE, max_impulse)
	# Keep driving the same way relative to the build: an upside-down car drives its wheels outward, not in.
	var sign := -1.0 if island.global_basis.y.dot(Vector3.UP) < 0.0 else 1.0
	j.set_param(HingeJoint3D.PARAM_MOTOR_TARGET_VELOCITY, speed * sign)
```

- [ ] **Step 5: Implement `fan.gd`**

```gdscript
class_name Fan
extends TkDevice
## Pushes its build along its local -Z, at its own anchor.

@export var force := 40.0

func tk_tick(_dt: float) -> void:
	if island:
		bonds.apply_at_part(island, part, -part.global_basis.z.normalized() * force)
```

- [ ] **Step 6: Implement `stabilizer.gd`**

```gdscript
class_name Stabilizer
extends TkDevice
## Torques its build's up axis toward world up. TotK's stabilizer, in one line of physics.

@export var strength := 6.0

func tk_tick(_dt: float) -> void:
	if island == null:
		return
	var up := island.global_basis.y.normalized()
	if up.dot(Vector3.UP) > 0.999:
		return
	island.apply_torque(up.cross(Vector3.UP) * strength * island.mass)
```

- [ ] **Step 7: Give the demo wheel a motor**

`demo/wheel.tscn`: add `[node name="Motor" type="Node" parent="."]` with `script = ExtResource("wheel")` pointing at `res://addons/tk_build/devices/wheel.gd`, and add the `[ext_resource]` line. Do not change the mesh or shape transforms — the cylinder already lies on Z, which is the hinge axis.

- [ ] **Step 8: Rebuild and test**

Run: `addons/tk_build/build.sh && godot --headless --path . --script res://tests/test_devices.gd && godot --headless --path . --script res://tests/test_articulation.gd && godot --headless --path . --script res://tests/test_bond.gd && godot --headless --path . --script res://tests/test_ultra_hand.gd`
Expected: all `PASS`.

- [ ] **Step 9: Commit**

```bash
git add addons/tk_build/devices addons/tk_build/src/bond_server.cpp tests/test_devices.gd demo/wheel.tscn
git commit -m "feat: wheel, fan and stabilizer devices — one per way a TotK part can act"
```

---

### Task 10: Keep the benchmark honest, document what exists

**Files:**
- Modify: `tests/bench_1000.gd`
- Modify: `addons/tk_build/README.md`

**Interfaces:**
- Consumes: everything above.
- Produces: nothing.

- [ ] **Step 1: Add the hub mode to the benchmark**

In `tests/bench_1000.gd`, accept `-- hubs` alongside `weld`/`joints`. In that mode: build the cube as `weld` does, then create 4 wheel parts (a `RigidBody3D` with a cylinder shape on Z and a `Wheel` device child from Task 9) at the bottom corners, `bonds.bond()` each to a corner crate, and print the island count with `bonds.get_island_count(grid[Vector3i(0,0,0)])`. Then run the same `drop + settle`, `carry + spin` and `glue one more bond` measurements.

- [ ] **Step 2: Run it**

Run: `godot --headless --fixed-fps 60 --path . --script res://tests/bench_1000.gd -- hubs`
Expected: `1000 parts, ... 5 islands`, settle and carry frame times no worse than the `weld` mode plus ~0.2 ms. Paste the numbers into the README table.

- [ ] **Step 3: Re-run the weld mode to prove nothing regressed**

Run: `godot --headless --fixed-fps 60 --path . --script res://tests/bench_1000.gd -- weld`
Expected: build time within ~1 ms of 7 ms, settle and carry frame times within noise of 0.16 / 0.42 ms. Paste into the README if they moved.

- [ ] **Step 4: Update `addons/tk_build/README.md`**

Add a section under "The shortcut": *Articulated islands* — a part whose child has `tk_joint()` keeps its own body on a `HingeJoint3D`; islands are welded over rigid edges only; a build is capped at `max_islands` (32) bodies; `lead_body` is what the hand holds; `apply_at_part` and `part_contact` are the two things a device gets; the wheel/fan/stabilizer trio covers the three ways a part can act. Move the "Not ported" line about Zonai devices to say they are now content built on `TkDevice`.

- [ ] **Step 5: Commit**

```bash
git add tests/bench_1000.gd addons/tk_build/README.md
git commit -m "bench: 1000 parts with four hinged wheels; document articulated islands"
```

---

## Self-Review

Spec coverage: welded islands (kept, Tasks 1-3), `tk_joint()` declaration (Task 2), joint per (hub, island) pair (Task 3), collision exceptions (Task 4), `max_islands` (Task 5), build vs island + `lead_body` + hand (Task 6), forces at an anchor (Task 7), opt-in contact pump (Task 8), sample devices (Task 9), bench + docs (Task 10). Translation joints are a spec non-goal and have no task, as intended.

Deliberate deviation from the spec: no `tk_attach`/`tk_detach`; devices resolve their island each tick (stated in Global Constraints). Everything else follows the spec's names.

Type consistency: `is_hub`, `get_joint`, `get_joint_count`, `lead_body`, `apply_at_part`, `get_island_count`, `part_contact`, `max_islands` are each defined in exactly one task's Interfaces block and used by name everywhere after it.
