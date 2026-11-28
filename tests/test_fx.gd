# Headless check:  godot --headless --path . --script res://tests/test_fx.gd
extends SceneTree
## The build feedback: device switch signal, the hand's bonded signal, UltraHandFx's glow and glue.

var fails := 0

func check(ok: bool, what: String) -> void:
	print(("  ok   " if ok else "  FAIL ") + what)
	if not ok: fails += 1

func box(pos: Vector3) -> RigidBody3D:
	var b := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	b.add_child(cs)
	var m := MeshInstance3D.new()
	m.mesh = BoxMesh.new()
	b.add_child(m)
	b.position = pos
	return b

func mesh_of(b: RigidBody3D) -> MeshInstance3D:
	return b.find_children("*", "MeshInstance3D", true, false)[0]

func step(n: int) -> void:
	for i in n: await physics_frame

func _initialize() -> void:
	var world := Node3D.new()
	root.add_child(world)

	print("device active_changed")
	var dpart := box(Vector3(0, -50, 0))
	var dev := TkDevice.new()
	dpart.add_child(dev)
	world.add_child(dpart)
	var emits: Array = []
	dev.active_changed.connect(func(on: bool) -> void: emits.append(on))
	dev.active = false
	check(emits == [false], "switching off emits once with on == false")
	dev.active = false
	check(emits.size() == 1, "setting the same value again does not emit")
	dev.active = true
	check(emits == [false, true], "switching on emits on == true")
	dpart.queue_free()

	# the hand rig of test_ultra_hand: camera looking down -Z at a, b 1 m to its right
	var floor := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor.add_child(fs)
	world.add_child(floor)
	var cam := Camera3D.new()
	world.add_child(cam)
	cam.position = Vector3(0, 0.5, 5)
	var a := box(Vector3(0, 0.5, 0))
	var b := box(Vector3(2.0, 0.5, 0))
	world.add_child(a); world.add_child(b)
	var bonds := BondServer.new()
	world.add_child(bonds)
	var hand := UltraHand.new()
	hand.bonds = bonds
	hand.camera = cam
	world.add_child(hand)
	await step(30)

	print("hand bonded signal")
	var got: Array = []
	hand.bonded.connect(func(p: RigidBody3D, o: RigidBody3D, pt: Vector3, n: Vector3) -> void: got.append([p, o, pt, n]))
	hand.grab()
	await step(10)
	check(hand.bond(), "bond succeeds")
	check(got.size() == 1 and got[0][0] == a and got[0][1] == b, "bonded fired once with (a, b)")
	check(got.size() == 1 and absf((got[0][2] as Vector3).x - (a.global_position.x + 0.5)) < 0.05,
		"bonded point is on the face between them (x = %.3f)" % (got[0][2].x if got else NAN))

	print("blueprint sheds fx overlays")
	var gm := mesh_of(a)
	gm.material_overlay = StandardMaterial3D.new()
	gm.set_meta(&"tk_fx_overlay", [null])
	var bp: Dictionary = hand.save_blueprint(a)
	var copy := (bp.parts[0].scene as PackedScene).instantiate() as RigidBody3D
	var cm := mesh_of(copy)
	check(cm.material_overlay == null and not cm.has_meta(&"tk_fx_overlay"), "the saved part has no fx overlay or meta")
	check(gm.material_overlay != null, "the live part keeps its overlay")
	copy.free()
	gm.material_overlay = null
	gm.remove_meta(&"tk_fx_overlay")
	hand.release()

	# back to two loose boxes, 1 m apart
	bonds.unbond(a)
	await step(1)
	for p: RigidBody3D in [a, b]:
		p.linear_velocity = Vector3.ZERO
		p.angular_velocity = Vector3.ZERO
	a.global_transform = Transform3D(Basis(), Vector3(0, 0.5, 0))
	b.global_transform = Transform3D(Basis(), Vector3(2, 0.5, 0))
	await step(5)

	print("rim glow")
	var game_overlay := StandardMaterial3D.new() # the game's own overlay on a
	mesh_of(a).material_overlay = game_overlay
	var fx := UltraHandFx.new()
	fx.hand = hand
	world.add_child(fx)
	var glow := fx.held_overlay
	check(glow != null, "a default rim glow material is set")
	check(hand.grab() and hand.get_held() == a, "grab a")
	fx.update_fx(0.016)
	check(mesh_of(a).material_overlay == glow, "the held part glows")
	check(mesh_of(b).material_overlay == null, "a part not held does not")
	hand.release()
	fx.update_fx(0.016)
	check(mesh_of(a).material_overlay == game_overlay and not mesh_of(a).has_meta(&"tk_fx_overlay"),
		"release puts the game's own overlay back, no meta left")
	hand.grab()
	await step(10)
	hand.bond()
	fx.update_fx(0.016)
	check(mesh_of(b).material_overlay == glow, "a part glued on mid-hold glows too")
	hand.unbond()
	fx.update_fx(0.016)
	check(mesh_of(b).material_overlay == null and not mesh_of(b).has_meta(&"tk_fx_overlay"), "a part that left the held build stops glowing")
	check(mesh_of(a).material_overlay == glow, "the held part still glows")
	var target := StandardMaterial3D.new()
	fx.target_overlay = target
	fx.update_fx(0.016)
	check(not hand.get_bond_candidate().is_empty() and mesh_of(b).material_overlay == target, "the bond target gets target_overlay when set")
	hand.release()
	fx.update_fx(0.016)
	check(mesh_of(b).material_overlay == null and mesh_of(a).material_overlay == game_overlay, "no hold, no candidate: both restored")
	fx.target_overlay = null

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
