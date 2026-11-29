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
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	world.add_child(floor_body)
	var bonds := BondServer.new()
	world.add_child(bonds)

	var a := box(Vector3(0, 0.5, 0))
	var b := box(Vector3(1, 0.5, 0))
	var w := hub(Vector3(2, 1.5, 0)) # in the air: a cube resting on the floor cannot spin about a horizontal axis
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
	check(bonds.get_joint_count() == 0, "a hub that left the tree takes its joint with it")

	print("unbonding a lone part leaves the hub with no joint")
	var h := hub(Vector3(0, 0.5, -3))
	var lone := box(Vector3(1, 0.5, -3))
	world.add_child(h)
	world.add_child(lone)
	await step(2)
	check(bonds.bond(h, lone), "the hub welds to the lone part")
	check(bonds.get_joint_count() == 1, "the hub is jointed to it")
	check(bonds.unbond(lone) == 1 and bonds.get_joint_count() == 0, "unbonding the lone part leaves the hub with no joint")

	print("unbonding one part of an island keeps the hub jointed")
	var h2 := hub(Vector3(0, 0.5, -6))
	var d1 := box(Vector3(1, 0.5, -6))
	var d2 := box(Vector3(2, 0.5, -6))
	for n in [h2, d1, d2]: world.add_child(n)
	await step(2)
	check(bonds.bond_all([[d1, d2], [d2, h2]]) == 2, "the hub welds to the pair")
	check(bonds.get_joint_count() == 1, "the hub is jointed to the island")
	check(bonds.unbond(d1) == 1 and bonds.get_joint_count() == 1, "unbonding a part of the island leaves the hub jointed to the rest")

	print("a hub jointed to an island keeps its joint when the island is rebuilt")
	bonds.unbond(h2) # the joint count is global: start this block from none
	var h3 := hub(Vector3(0, 0.5, -9))
	var c := box(Vector3(1, 0.5, -9))
	var e := box(Vector3(2, 0.5, -9))
	for n in [h3, c, e]: world.add_child(n)
	await step(2)
	check(bonds.bond_all([[h3, c], [c, e]]) == 2, "the hub welds to the pair")
	check(bonds.get_joint_count() == 1, "the hub is jointed to the island")
	e.queue_free() # the island breaks: reweld() gets its parts, not the hub next to them
	await step(4)
	check(bonds.get_joint_count() == 1 and bonds.get_joint(h3) is HingeJoint3D, "the hub keeps exactly one joint")
	var j3 := bonds.get_joint(h3)
	check(j3 != null and j3.node_a == j3.get_path_to(bonds.body_of(c)), "the joint spans the rebuilt island")

	print("a hub between two loose parts")
	bonds.unbond(h3) # the joint count is global: start this block from none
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
	var h4 := hub(Vector3(3.5, 0.5, 41))
	for n in [n1, n2, h4]: world.add_child(n)
	await step(2)
	bonds.bond(n1, n2)
	var before := bonds.get_joint_count()
	check(bonds.bond(h4, n1) and bonds.bond(h4, n2), "the hub bonds to two parts of the same island")
	check(bonds.get_joint_count() == before + 1, "the second bond adds no second joint")
	check(bonds.body_of(n1) == bonds.body_of(n2), "the island is untouched by the hub")

	print("a bond between two hubs is refused")
	var g1 := hub(Vector3(0, 0.5, 14))
	var g2 := hub(Vector3(1, 0.5, 14))
	for n in [g1, g2]: world.add_child(n)
	await step(2)
	var before_hubs := bonds.get_joint_count()
	check(bonds.bond_all([[g1, g2]]) == 0, "two hubs are not bonded to each other")
	check(bonds.body_of(g1) == g1 and bonds.body_of(g2) == g2, "both hubs keep their own body")
	check(bonds.get_joint_count() == before_hubs, "the refused pair adds no joint")

	print("flush against the island")
	var w5 := hub(Vector3(3.5, 0.5, 20))
	world.add_child(w5)
	var c5 := box(Vector3(3.0, 0.5, 20)) # 0.5 m apart: the faces touch
	world.add_child(c5)
	await step(2)
	bonds.bond(w5, c5)
	var j5 := bonds.get_joint(w5)
	check(j5 != null and j5.exclude_nodes_from_collision, "the hub's joint excludes the island from collision")

	print("unbonding drops the joint")
	check(bonds.unbond(w5) == 1, "the flush bond unbonds")
	check(bonds.get_joint(w5) == null, "the hub has no joint left")

	print("unbonding one side of a two-island hub leaves the other jointed")
	var q1 := box(Vector3(0, 0.5, 24))
	var q2 := box(Vector3(0, 0.5, 30))
	var w6 := hub(Vector3(0, 0.5, 27))
	for n in [q1, q2, w6]: world.add_child(n)
	await step(2)
	var before_two := bonds.get_joint_count()
	check(bonds.bond_all([[w6, q1], [w6, q2]]) == 2, "both islands are bonded to the hub")
	check(bonds.get_joint_count() == before_two + 2, "one joint per island")
	check(bonds.unbond(q1) == 1, "unbonding one island drops its bond")
	check(bonds.get_joint_count() == before_two + 1, "the hub still has exactly one joint")
	var j6 := bonds.get_joint(w6)
	check(j6 != null and j6.exclude_nodes_from_collision, "the surviving joint still excludes the island")
	check(j6.node_a == j6.get_path_to(q2) and j6.node_b == j6.get_path_to(w6), "the surviving joint spans the remaining island and the hub")

	print("island budget")
	var s1 := box(Vector3(0, 0.5, 30))
	var s2 := box(Vector3(1, 0.5, 30))
	var hub1 := hub(Vector3(2, 0.5, 30))
	var hub2 := hub(Vector3(3, 0.5, 30))
	for n in [s1, s2, hub1, hub2]: world.add_child(n)
	await step(2)
	var saved := bonds.max_islands
	var bonds_before := bonds.get_bond_count()
	bonds.max_islands = 2
	check(bonds.bond(s1, s2) and bonds.get_island_count(s1) == 1, "two welded parts are one island")
	check(bonds.bond(hub1, s1) and bonds.get_island_count(s1) == 2, "a hub adds a body")
	var joints_before := bonds.get_joint_count()
	check(not bonds.bond(hub2, s1), "the bond that would make a third body is refused")
	check(bonds.get_island_count(s1) == 2 and bonds.get_bond_count() == bonds_before + 2, "the build is left exactly as it was")
	check(bonds.get_joint_count() == joints_before, "the rollback leaves the joints exactly as they were")
	bonds.max_islands = saved

	print("a build across a joint")
	var k1 := box(Vector3(0, 0.5, 60)) # clear of the earlier blocks: z=40 already holds n1/n2/h4
	var k2 := box(Vector3(1, 0.5, 60))
	var k3 := box(Vector3(2, 0.5, 60))
	var kw := hub(Vector3(3, 0.5, 60))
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

	print("force at a part's anchor")
	var f1 := box(Vector3(0, 4, 50))
	var f2 := box(Vector3(2, 4, 50))
	for n in [f1, f2]: world.add_child(n)
	await step(30) # still in the air: the weld takes both
	bonds.bond(f1, f2)
	var island := bonds.body_of(f1)
	island.sleeping = false
	var spin := island.angular_velocity.length()
	for i in 10:
		bonds.apply_at_part(island, f2, Vector3(0, -50, 0)) # off centre: should torque it
		await physics_frame
	check(island.angular_velocity.length() > spin + 0.2, "a force at one end spins the island (%.2f rad/s)" % island.angular_velocity.length())

	var t1 := box(Vector3(0, 4, 60))
	var t2 := box(Vector3(2, 4, 60))
	for n in [t1, t2]: world.add_child(n)
	await step(90) # let them land and settle: the check compares against the pre-force velocity
	bonds.bond(t1, t2)
	var island2 := bonds.body_of(t1)
	island2.sleeping = false
	var before_move := island2.linear_velocity.length()
	for i in 10:
		bonds.apply_at_part(null, t1, Vector3(0, 0, 50)) # null body: resolved by body_of
		await physics_frame
	check(island2.linear_velocity.z > before_move + 0.1, "a force with no body given moves the island (%.2f m/s)" % island2.linear_velocity.z)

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

	print("a lone part that opted in")
	var l_a := box(Vector3(10, 4, 70))
	var l_b := box(Vector3(11, 4, 70))
	l_a.set_meta("tk_contacts", true)
	for n in [l_a, l_b]: world.add_child(n)
	await step(2)
	bonds.bond(l_a, l_b)
	bonds.unbond(l_a) # l_a is on its own again, and it opted in
	var lone_hits := []
	bonds.part_contact.connect(func(part: RigidBody3D, _o, _p, _n, _i): lone_hits.append(part))
	await step(2)
	check(bonds.body_of(l_a) == l_a and l_a.contact_monitor, "a lone part that opted in monitors its own body")
	await step(90) # falls 4 m onto the floor
	check(lone_hits.has(l_a), "the signal names the lone part that touched the floor")

	print("break on impact: a handler unbonds while the pump runs")
	var k_a := box(Vector3(0, 4, 90))
	var k_b := box(Vector3(1, 4, 90))
	var k_c := box(Vector3(0, 4, 94))
	var k_d := box(Vector3(1, 4, 94))
	for n in [k_a, k_b, k_c, k_d]:
		n.set_meta("tk_contacts", true)
		world.add_child(n)
	await step(2)
	var broke := []
	var heard := []
	bonds.part_contact.connect(func(p: RigidBody3D, _o, _pt, _n, _i):
		heard.append(p)
		if broke.is_empty() and (p == k_a or p == k_b):
			broke.append(p)
			bonds.unbond(p)) # the documented break-on-impact use: a handler mutates mid-pump
	bonds.bond(k_a, k_b)
	bonds.bond(k_c, k_d)
	await step(120) # both builds fall 4 m onto the floor
	check(broke.size() == 1, "a handler can unbond its part from inside the signal")
	check(bonds.body_of(k_a) == k_a and bonds.body_of(k_b) == k_b and bonds.get_parts(k_a).size() == 1, "the build split as the handler asked")
	check(heard.has(k_c) or heard.has(k_d), "the other island's contacts still arrived")

	print("a freed part that opted in leaves the pump healthy")
	var m_a := box(Vector3(4, 4, 90))
	var m_b := box(Vector3(5, 4, 90))
	for n in [m_a, m_b]:
		n.set_meta("tk_contacts", true)
		world.add_child(n)
	await step(2)
	bonds.bond(m_a, m_b)
	m_b.queue_free() # opted in, welded, and gone: its id must leave the monitored set
	await step(4)
	var still := []
	bonds.part_contact.connect(func(p: RigidBody3D, _o, _pt, _n, _i): still.append(p))
	await step(120) # m_a is on its own again and falls onto the floor
	check(still.has(m_a), "a part freed while opted in does not stop the pump")

	print("a demoted hub drops its joint")
	var dh := hub(Vector3(0, 1.5, -26))
	var du := box(Vector3(0, 0.5, -26))
	var dv := box(Vector3(1, 0.5, -26))
	var dw := box(Vector3(2, 0.5, -26))
	for n in [dh, du, dv, dw]: world.add_child(n)
	await step(2)
	var joints_then := bonds.get_joint_count()
	# a lone neighbour: its body is the joint's island, so no retired assembly cleans the joint up for us
	check(bonds.bond(dh, du) and bonds.get_joint_count() == joints_then + 1, "the hub is jointed to its lone neighbour")
	var decl := dh.get_child(1)
	check(decl.has_method("tk_joint"), "the second child is the joint declarer")
	decl.free()
	check(not bonds.is_hub(dh), "without its declarer the part is not a hub")
	bonds.bond(dh, dw) # welds the demoted hub in: a joint must not survive on the body du left
	check(bonds.get_joint_count() == joints_then, "the demoted hub's joint is dropped with the others")
	check(bonds.body_of(dh) == bonds.body_of(du) and bonds.is_assembly(bonds.body_of(dh)), "the demoted hub is welded into the island")

	print("limited rotation")
	var lh := hub(Vector3(0, 1.5, -20), -45.0, 45.0)
	var la := box(Vector3(0, 0.5, -20))
	for n in [lh, la]: world.add_child(n)
	await step(2)
	bonds.bond(la, lh)
	var lj := bonds.get_joint(lh)
	check(lj != null and lj.get_flag(HingeJoint3D.FLAG_USE_LIMIT), "a hub with limits gets a limited joint")
	bonds.body_of(la).freeze = true
	lh.sleeping = false
	var start := lh.global_basis
	lj.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, true)
	lj.set_param(HingeJoint3D.PARAM_MOTOR_TARGET_VELOCITY, 5.0)
	lj.set_param(HingeJoint3D.PARAM_MOTOR_MAX_IMPULSE, 1.0) # 20 N.s overpowers the limit: it would stop 15 deg past
	await step(60) # a second at 5 rad/s: a free hinge would turn ~286 deg
	var turned := rad_to_deg(start.x.signed_angle_to(lh.global_basis.x, Vector3.BACK))
	check(absf(turned) > 40.0 and absf(turned) <= 45.5, "the motor drives the hub to its 45 deg limit and no further (%.1f deg)" % turned)
	lj.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, false)

	print("lead_body prefers an island to a hub on a tie")
	var th := hub(Vector3(0, 1.5, -32)) # made before the planks: the lowest instance id in the build
	var e1 := box(Vector3(-1, 1.5, -32))
	var e2 := box(Vector3(1, 1.5, -32))
	for n in [th, e1, e2]: world.add_child(n)
	await step(2)
	check(bonds.bond_all([[th, e1], [th, e2]]) == 2, "a hub between two single-part planks")
	check(bonds.lead_body(th) == e1 and bonds.lead_body(e2) == e1, "the hand carries a plank, not the wheel between them")

	print("refresh_parts keeps the hub's joint and its motor")
	var ra := box(Vector3(0, 0.5, 46))
	var rq := box(Vector3(1, 0.5, 46))
	var rw := hub(Vector3(2, 1.5, 46)) # in the air: a cube resting on the floor cannot spin about a horizontal axis
	for n in [ra, rq, rw]: world.add_child(n)
	await step(2)
	check(bonds.bond_all([[ra, rq], [rq, rw]]) == 2, "the pair welds and the hub hangs off it")
	var joints_at_start := bonds.get_joint_count()
	two_boxes(ra)
	ra.mass = 0.5
	check(bonds.refresh_parts([ra]) == 1, "the island around the hub is refreshed")
	check(bonds.get_joint_count() == joints_at_start, "the joint count is unchanged")
	check(bonds.get_joint(rw) is HingeJoint3D, "the hub is still jointed to its island")
	var risland := bonds.body_of(ra)
	risland.freeze = true
	rw.sleeping = false
	var rj := bonds.get_joint(rw)
	rj.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, true)
	rj.set_param(HingeJoint3D.PARAM_MOTOR_TARGET_VELOCITY, 5.0)
	rj.set_param(HingeJoint3D.PARAM_MOTOR_MAX_IMPULSE, 20.0)
	await step(60)
	check(absf(rw.angular_velocity.z) > 4.0, "the motor still turns the hub after the refresh (%.2f rad/s)" % absf(rw.angular_velocity.z))

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
