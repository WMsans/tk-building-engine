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

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
