# Headless check:  godot --headless --path . --script res://tests/test_ultra_hand.gd
extends SceneTree

var fails := 0

func check(ok: bool, what: String) -> void:
	print(("  ok   " if ok else "  FAIL ") + what)
	if not ok: fails += 1

func box(pos: Vector3, rot_y_deg := 0.0) -> RigidBody3D:
	var b := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	b.add_child(cs)
	b.position = pos
	b.rotation_degrees.y = rot_y_deg
	return b

func hub(pos: Vector3) -> RigidBody3D:
	var b := box(pos)
	b.add_child(load("res://tests/hub.gd").new())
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
	var cam := Camera3D.new()
	world.add_child(cam)
	cam.position = Vector3(0, 0.5, 5)  # looks down -Z at box a
	var a := box(Vector3(0, 0.5, 0), 6.0)  # slightly crooked: the bond should square it up
	var b := box(Vector3(2.0, 0.5, 0))     # 1 m gap, inside bond_distance (3 m)
	world.add_child(a); world.add_child(b)
	var bonds := BondServer.new()
	world.add_child(bonds)
	var hand := UltraHand.new()
	hand.bonds = bonds
	hand.camera = cam
	world.add_child(hand)
	await step(30)

	print("grab / bond")
	check(hand.grab() and hand.get_held() == a, "grab picks the body under the camera ray")
	await step(10)
	var cand: Dictionary = hand.get_bond_candidate()
	check(not cand.is_empty() and cand["other"] == b, "nearest body is the bond candidate (floor ignored)")
	check(hand.bond(), "bond succeeds")
	check(bonds.get_bond_count() == 1 and bonds.get_parts(a).size() == 2 and bonds.is_assembly(bonds.body_of(a)), "both parts welded into one body")
	check(abs(a.global_position.distance_to(b.global_position) - 1.0) < 0.02, "parts are flush (%.3f m apart)" % a.global_position.distance_to(b.global_position))
	var ang := a.global_basis.orthonormalized().get_rotation_quaternion().angle_to(b.global_basis.orthonormalized().get_rotation_quaternion())
	check(rad_to_deg(ang) < 0.5, "crooked part snapped square (%.2f deg)" % rad_to_deg(ang))

	print("carry / release")
	cam.position += Vector3(0, 2, 0)
	await step(60)
	check(a.global_position.y > 2.0 and b.global_position.y > 2.0, "whole assembly follows the hand (y=%.2f, %.2f)" % [a.global_position.y, b.global_position.y])
	hand.rotate_held(Vector3.UP, 1.0)
	await step(60)
	hand.release()
	await step(180)
	check(abs(a.global_position.distance_to(b.global_position) - 1.0) < 0.05, "bond holds after dropping")
	check(bonds.body_of(a).gravity_scale == 1.0, "gravity restored on release")

	print("blueprint (autobuild)")
	var bp: Dictionary = hand.save_blueprint(a)
	check(bp["parts"].size() == 2 and bp["bonds"].size() == 1, "blueprint has 2 parts, 1 bond")
	var built: Array = hand.build_blueprint(bp, Transform3D(Basis(), Vector3(0, 3, -6)), world)
	await step(120)
	check(built.size() == 2 and bonds.get_bond_count() == 2, "rebuilt with its bond")
	check(abs(built[0].global_position.distance_to(built[1].global_position) - 1.0) < 0.05, "rebuilt parts keep their layout")

	print("unbond")
	cam.position = built[0].global_position + Vector3(0, 0, 5)
	cam.look_at(built[0].global_position)
	await step(1)
	check(hand.grab(), "grab rebuilt part")
	check(hand.unbond() == 1 and bonds.get_bond_count() == 1, "unbond removes only that part's bond")
	check(bonds.get_parts(hand.get_held()).size() == 1 and bonds.body_of(hand.get_held()) == hand.get_held(), "held part is its own body again")
	hand.release()

	print("re-hold when the build is rebuilt underneath")
	var p1 := box(Vector3(6, 0.5, 0))
	var p2 := box(Vector3(7, 0.5, 0))
	var h := hub(Vector3(7, 1.5, 0)) # in the air: a hub resting on the floor cannot hang off a joint
	for n in [p1, p2, h]: world.add_child(n)
	await step(2)
	bonds.bond(p1, p2)
	bonds.bond(h, p2) # a hub hangs off the pair, so the pair is the lead island the hand has to carry
	cam.position = h.global_position + Vector3(0, 0, 5)
	cam.look_at(h.global_position)
	await step(1)
	check(hand.grab() and hand.get_held() == h and hand.body == bonds.body_of(p1), "grab the hub part, holding the pair it hangs off")
	var p3 := box(Vector3(5, 0.5, 0))
	world.add_child(p3)
	bonds.bond(p1, p3) # an edit inside the hub's build: its island is rebuilt, and the old body is freed
	await step(1)
	check(hand.is_holding() and hand.body == bonds.lead_body(h), "the hand re-held the rebuilt island")
	hand.release()

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
