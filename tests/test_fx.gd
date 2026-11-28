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

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
