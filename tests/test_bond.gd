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

func shape_count(b: RigidBody3D) -> int:
	var n := 0
	for o in b.get_shape_owners():
		n += b.shape_owner_get_shape_count(o)
	return n

## Swap a part's one box for two smaller ones: the shapes an island must re-copy.
func two_boxes(b: RigidBody3D) -> void:
	var one := b.get_child(0) as CollisionShape3D
	one.shape = BoxShape3D.new()
	one.shape.size = Vector3(0.5, 0.5, 0.5)
	var two := CollisionShape3D.new()
	two.shape = BoxShape3D.new()
	two.shape.size = Vector3(0.5, 0.5, 0.5)
	two.position = Vector3(0.25, 0, 0)
	b.add_child(two)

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
	var rest := bonds.get_parts(a)
	check(rest.size() == 2 and (b in rest) and not (d in rest) and bonds.get_bond_count() == 1 and bonds.body_of(c) == c, "the rest regroups as a+b only, the freed part is its own body")

	print("cap")
	bonds.max_parts = 2
	check(not bonds.bond(a, e) and bonds.get_bond_count() == 1, "a bond that would exceed max_parts is refused")

	print("blueprint pairs")
	var pairs := bonds.get_bond_pairs(rest)
	check(pairs.size() == 1, "get_bond_pairs reports the surviving bond")
	var ends := [rest[pairs[0][0]], rest[pairs[0][1]]] if pairs.size() == 1 else []
	check((a in ends) and (b in ends), "the surviving bond is a-b")

	print("refresh_parts: a part whose shapes and mass changed")
	bonds.max_parts = 1000 # the cap block above left it at 2
	var r := box(Vector3(0, 0.5, 120))
	var s := box(Vector3(1, 0.5, 120))
	for n in [r, s]: world.add_child(n)
	await step(2)
	bonds.bond(r, s)
	var island := bonds.body_of(r)
	two_boxes(r) # 1 shape becomes 2, so the island must end up with 3, not 4
	r.mass = 0.5
	check(bonds.refresh_parts([r]) == 1, "one call refreshes the island")
	check(shape_count(island) == 3, "the island carries the part's two new shapes, with none left over (%d)" % shape_count(island))
	check(is_equal_approx(island.mass, 1.5), "the island mass follows the changed parts (%.2f)" % island.mass)
	var want_com: Vector3 = (bonds.get_part_transform(r).origin * 0.5 + bonds.get_part_transform(s).origin) / 1.5
	check((island.global_transform * island.center_of_mass).distance_to(want_com) < 0.001, "the centre of mass follows the changed parts")
	var live := [r, s]
	var mapped := true
	for i in shape_count(island):
		if not (bonds.part_from_hit(island, i) in live): mapped = false
	check(mapped, "every shape on the island maps back to a live part")

	check(bonds.refresh_parts([r, r, r]) == 1, "the same part listed three times is still one island, rewritten once")
	check(shape_count(island) == 3, "a repeated part does not add its shapes twice (%d)" % shape_count(island))

	print("refresh_parts: a moving build keeps its velocity")
	var many: Array[RigidBody3D] = []
	for i in 100:
		var m := box(Vector3((i % 10) * 2, 50 + (i / 10) * 2, 300))
		world.add_child(m)
		many.append(m)
	await step(2)
	var chain := []
	for i in range(1, 100): chain.append([many[i - 1], many[i]])
	check(bonds.bond_all(chain) == 99, "a 100-part build welds")
	var big := bonds.body_of(many[0])
	big.linear_velocity = Vector3(3, 0, 0)
	big.angular_velocity = Vector3(0, 1, 0)
	var v := big.linear_velocity
	var w := big.angular_velocity
	check(bonds.refresh_parts(many.slice(0, 10)) == 1, "10 parts of one build are one assembly")
	check(big.linear_velocity.distance_to(v) <= 0.01 * v.length() and big.angular_velocity.distance_to(w) <= 0.01 * w.length(),
			"velocity and spin survive the shape rewrite (%s, %s)" % [big.linear_velocity, big.angular_velocity])

	print("refresh_parts: a lone part")
	var lone := box(Vector3(0, 0.5, 150))
	world.add_child(lone)
	await step(2)
	check(bonds.refresh_parts([lone]) == 0, "a part with no assembly refreshes nothing")
	check(bonds.body_of(lone) == lone and shape_count(lone) == 1 and is_equal_approx(lone.mass, 1.0),
			"the lone part is untouched")
	check(PhysicsServer3D.body_get_space(lone.get_rid()).is_valid(), "the lone part is still in the physics space")

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
