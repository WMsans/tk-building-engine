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
	var fx_glow := StandardMaterial3D.new()
	gm.material_overlay = fx_glow
	gm.set_meta(&"tk_fx_overlay", [null, fx_glow]) # [the part's own, ours], as UltraHandFx writes it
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
	check(fx.target_overlay != null and fx.target_overlay != glow, "the glue target has its own default tint (TotK shows it)")
	var default_target := fx.target_overlay
	fx.target_overlay = null # the hold checks below look at the held build alone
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
	var target := default_target
	fx.target_overlay = target
	fx.update_fx(0.016)
	check(not hand.get_bond_candidate().is_empty() and mesh_of(b).material_overlay == target, "the bond target gets target_overlay when set")
	hand.release()
	fx.update_fx(0.016)
	check(mesh_of(b).material_overlay == null and mesh_of(a).material_overlay == game_overlay, "no hold, no candidate: both restored")
	fx.target_overlay = null

	print("glue preview")
	fx.set_process(false) # the test drives update_fx itself, with exact steps
	fx.update_fx(10.0) # nothing held: fade any leftover glue out
	bonds.unbond(a)
	for p: RigidBody3D in [a, b]:
		p.linear_velocity = Vector3.ZERO
		p.angular_velocity = Vector3.ZERO
	a.global_transform = Transform3D(Basis(), Vector3(0, 0.5, 0))
	b.global_transform = Transform3D(Basis(), Vector3(2, 0.5, 0))
	await step(5)
	check(hand.grab(), "grab a")
	await step(10)
	fx.update_fx(0.1)
	check(fx.get_glue_alpha() > 0.0 and fx.get_glue_alpha() < 0.1, "the glue fades in over glue_in_time (%.3f after 0.1 s)" % fx.get_glue_alpha())
	check(fx.glue_preview.visible, "the preview shows while a bond is in reach")
	for i in 10: fx.update_fx(0.2)
	check(is_equal_approx(fx.get_glue_alpha(), 1.0), "fully in after glue_in_time")
	var gap: float = hand.get_bond_candidate().from.distance_to(hand.get_bond_candidate().point)
	var st: Variant = fx.glue_preview.get_instance_shader_parameter(&"stretch")
	check(st != null and absf(st - gap / hand.bond_distance) < 0.01, "the goo shader hears how stretched it is (%s for a %.2f m gap)" % [st, gap])
	var span := fx.glue_preview.global_transform.basis.y.length()
	check(absf(span - (gap + 2.0 * fx.glue_embed)) < 0.01,
		"the goo runs glue_embed into both parts, so any surface (face, edge, corner) cuts it (%.3f m)" % span)
	var emb: Variant = fx.glue_preview.get_instance_shader_parameter(&"embed")
	check(emb != null and absf(emb - fx.glue_embed / span) < 0.01, "the shader knows where the surfaces are (%s)" % emb)
	var flat_caps := 0
	for n: Vector3 in fx.glue_mesh.surface_get_arrays(0)[Mesh.ARRAY_NORMAL]:
		if absf(n.y) > 0.99: flat_caps += 1
	check(flat_caps == 0, "the goo is open-ended: no flat caps sitting on the surfaces (%d cap normals)" % flat_caps)
	check(fx.joint_material.next_pass == null, "joint glue draws no see-through pass: glue never shows behind a part")
	check(fx.joint_material != fx.glue_material, "joint glue has its own material (a splat, not the stretching goo)")
	cam.position.x += 1.0 # carry a flush against b: no gap left
	await step(30)
	fx.update_fx(0.016)
	var det := fx.glue_preview.global_transform.basis.determinant()
	check(not hand.get_bond_candidate().is_empty() and is_finite(det) and det != 0.0, "a touching candidate keeps the preview finite (det %f)" % det)

	print("joint glue")
	var joint: Array = []
	hand.bonded.connect(func(_p: RigidBody3D, _o: RigidBody3D, pt: Vector3, _n: Vector3) -> void: joint.append(pt))
	var bonded_ok := hand.bond()
	check(bonded_ok and fx.get_joint_count() == 1, "a bond leaves one glue blob (bond %s, blobs %d)" % [bonded_ok, fx.get_joint_count()])
	hand.release()
	cam.position.x -= 1.0
	var asm := bonds.body_of(a)
	var before := asm.global_transform
	asm.global_transform = Transform3D(Basis(Vector3.UP, 0.5), asm.global_position + Vector3(0, 0, -3))
	await step(2)
	fx.update_fx(0.016)
	var blob: MeshInstance3D = fx.get_children().filter(func(n: Node) -> bool: return n != fx.glue_preview)[0]
	var want: Vector3 = asm.global_transform * before.affine_inverse() * joint[0]
	check(blob.global_position.distance_to(want) < 0.05, "the blob follows the build (%.3f m off)" % blob.global_position.distance_to(want))
	check(blob.visible, "joint glue shows by default (ALWAYS)")
	bonds.unbond(a) # behind the hand's back, as break_on_impact does
	fx.update_fx(0.016)
	check(fx.get_joint_count() == 0, "unbonding removes its blob")
	bonds.bond(a, b)
	fx.add_glue(a, b, (a.global_position + b.global_position) / 2.0, Vector3.RIGHT)
	check(fx.get_joint_count() == 1, "add_glue places a blob for a code-made bond")
	b.queue_free()
	await step(1)
	fx.update_fx(0.016)
	check(fx.get_joint_count() == 0, "a freed part takes its blob with it")
	var c := box(a.global_position + Vector3(0, 1.0, 0))
	world.add_child(c)
	bonds.bond(a, c)
	fx.add_glue(a, c, a.global_position + Vector3(0, 0.5, 0), Vector3.UP)
	fx.joint_visibility = UltraHandFx.JointVisibility.WHILE_HOLDING
	fx.update_fx(0.016)
	blob = fx.get_children().filter(func(n: Node) -> bool: return n != fx.glue_preview and not n.is_queued_for_deletion())[0]
	check(not blob.visible, "WHILE_HOLDING hides joint glue when nothing is held")

	print("review fixes")
	fx.joint_visibility = UltraHandFx.JointVisibility.ALWAYS
	# I1: a game's own overlay written mid-hold survives release and blueprints
	var d := box(Vector3(0, 0.5, 0))
	world.add_child(d)
	await step(5)
	mesh_of(d).material_overlay = game_overlay
	check(hand.grab() and hand.get_held() == d, "grab d")
	fx.update_fx(0.016)
	var burn := StandardMaterial3D.new()
	mesh_of(d).material_overlay = burn # the game's own write while held
	var bpd: Dictionary = hand.save_blueprint(d)
	var dcopy := (bpd.parts[0].scene as PackedScene).instantiate() as RigidBody3D
	check(mesh_of(dcopy).material_overlay == burn, "a blueprint keeps the game's mid-hold overlay")
	dcopy.free()
	hand.release()
	fx.update_fx(0.016)
	check(mesh_of(d).material_overlay == burn and not mesh_of(d).has_meta(&"tk_fx_overlay"),
		"release keeps an overlay the game wrote while it was held")
	# I2: a reweld in one frame (count unchanged) still drops the broken pair's blob
	var p := box(Vector3(20, 0.5, 0)); var q := box(Vector3(21, 0.5, 0)); var r := box(Vector3(22, 0.5, 0))
	for n: Node in [p, q, r]: world.add_child(n)
	await step(2)
	bonds.bond(p, q)
	fx.add_glue(p, q, Vector3(20.5, 0.5, 0), Vector3.RIGHT)
	fx.update_fx(0.016)
	var base := fx.get_joint_count() - 1
	bonds.unbond(q)
	bonds.bond(q, r) # same frame: the bond count is back where it was
	fx.add_glue(q, r, Vector3(21.5, 0.5, 0), Vector3.RIGHT)
	fx.update_fx(0.016)
	check(fx.get_joint_count() == base + 1, "a reweld drops the broken pair's blob, keeps the new one (%d blobs, want %d)" % [fx.get_joint_count(), base + 1])
	# I3: clearing the mesh slots is saved, so a game can turn the effects off
	var off := UltraHandFx.new()
	off.glue_mesh = null
	off.joint_mesh = null
	var ps := PackedScene.new()
	ps.pack(off)
	var back := ps.instantiate() as UltraHandFx
	check(back.glue_mesh == null and back.joint_mesh == null, "empty glue_mesh / joint_mesh slots survive saving")
	back.free(); off.free()

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
