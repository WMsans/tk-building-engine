# Headless check:  godot --headless --path . --script res://tests/test_device_looks.gd
extends SceneTree
## The demo's device scenes: today's masses kept, a collision shape, the device script, and markings that
## light per instance while the device is on.

var fails := 0

func check(ok: bool, what: String) -> void:
	print(("  ok   " if ok else "  FAIL ") + what)
	if not ok: fails += 1

## The masses of build_hand.gd's DEVICES table before the device scenes (TotK's at 1/100); they must not move.
const MASS := {
	"fan": 3.0, "rocket": 3.0, "balloon": 6.0, "hover stone": 25.0, "spring": 10.0, "time bomb": 3.0, "cannon": 1.0,
	"shock emitter": 1.0, "flame emitter": 1.0, "homing cart": 30.0, "steering stick": 1.0, "break on impact": 1.0,
	"wheel": 2.0,
}

func markings(n: Node) -> Array:
	return n.find_children("Marking*", "MeshInstance3D", true, false)

func energy(m: MeshInstance3D) -> float:
	var mat := m.get_surface_override_material(0) as BaseMaterial3D
	return mat.emission_energy_multiplier if mat else -1.0

func _initialize() -> void:
	var world := Node3D.new()
	root.add_child(world)
	world.add_child(BondServer.new())
	await process_frame
	var x := 0.0
	for d: Dictionary in BuildHand.DEVICES:
		check(d.has("scene") and not d.has("script"), "%s: spawned from a scene" % d.name)
		var b := load(d.scene).instantiate() as RigidBody3D
		check(b != null, "%s: the scene's root is a RigidBody3D" % d.name)
		if b == null:
			continue
		world.add_child(b)
		b.position = Vector3(x, -100, 0)
		x += 3.0
		check(is_equal_approx(b.mass, MASS[d.name]), "%s: mass %.1f kept" % [d.name, b.mass])
		check(not b.find_children("*", "CollisionShape3D", true, false).is_empty(), "%s: has a collision shape" % d.name)
		if d.name != "wheel":
			check(b.find_children("*", "TkDevice", true, false).size() == 1, "%s: carries its device" % d.name)
			check(not markings(b).is_empty(), "%s: has markings" % d.name)
		b.queue_free()

	print("markings light per instance")
	var fan_scene: String = BuildHand.DEVICES.filter(func(d: Dictionary) -> bool: return d.name == "fan")[0].scene
	var f1 := load(fan_scene).instantiate() as RigidBody3D
	var f2 := load(fan_scene).instantiate() as RigidBody3D
	world.add_child(f1); world.add_child(f2)
	f1.position = Vector3(0, -100, 10); f2.position = Vector3(3, -100, 10)
	await process_frame
	var m1: MeshInstance3D = markings(f1)[0]
	var m2: MeshInstance3D = markings(f2)[0]
	check(is_equal_approx(energy(m1), 0.3) and is_equal_approx(energy(m2), 0.3), "both start off (0.3)")
	(f1.find_children("*", "TkDevice", true, false)[0] as TkDevice).active = true
	await process_frame
	check(is_equal_approx(energy(m1), 4.0), "the switched-on fan's markings light (%.2f)" % energy(m1))
	check(is_equal_approx(energy(m2), 0.3), "the other fan's stay off (%.2f)" % energy(m2))
	var stick_scene: String = BuildHand.DEVICES.filter(func(d: Dictionary) -> bool: return d.name == "steering stick")[0].scene
	var s := load(stick_scene).instantiate() as RigidBody3D
	world.add_child(s)
	s.position = Vector3(6, -100, 10)
	await process_frame
	check(is_equal_approx(energy(markings(s)[0]), 4.0), "the steering stick starts on, lit")

	print("balloon stands on its basket")
	var floor := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = BoxShape3D.new()
	(fs.shape as BoxShape3D).size = Vector3(10, 1, 10)
	floor.add_child(fs)
	world.add_child(floor)
	floor.global_position = Vector3(100, 199.5, 100)
	var bal_scene: String = BuildHand.DEVICES.filter(func(d: Dictionary) -> bool: return d.name == "balloon")[0].scene
	var bal := load(bal_scene).instantiate() as RigidBody3D
	world.add_child(bal)
	bal.global_transform = Transform3D(Basis(Vector3.RIGHT, deg_to_rad(12.0)), Vector3(100, 200.3, 100)) # set down a little crooked
	for i in 180: await physics_frame
	check(bal.global_basis.y.y > 0.9, "a resting balloon stays upright (up.y %.2f): its mass sits at the basket, as the old cube's did" % bal.global_basis.y.y)

	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
