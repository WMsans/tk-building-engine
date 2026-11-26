# godot --headless --path . --script res://tests/test_devices.gd
extends SceneTree

var fails := 0

func check(ok: bool, what: String) -> void:
	if ok:
		print("  ok   " + what)
	else:
		print("  FAIL " + what)
		fails += 1

## A part, with `dev` (a device node) under it when one is given.
func part(pos: Vector3, dev: Node = null) -> RigidBody3D:
	var b := box(pos)
	if dev:
		b.add_child(dev)
	return b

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
	var car := part(Vector3(0, 0.5, 0))
	var w: Wheel = load("res://addons/tk_build/devices/wheel.gd").new()
	w.speed = 5.0
	# in the air: a cube with a face on the floor cannot spin about its own Z
	var wheel_part := part(Vector3(1.5, 1.5, 0), w)
	for n in [car, wheel_part]: world.add_child(n)
	await step(2)
	check(bonds.is_hub(wheel_part), "the wheel part is a hub")
	bonds.bond(wheel_part, car)
	bonds.body_of(car).freeze = true
	await step(60)
	check(absf(wheel_part.angular_velocity.z - 5.0) < 0.5, "the wheel spins up (%.2f rad/s)" % wheel_part.angular_velocity.z)
	bonds.body_of(car).freeze = false

	print("fan")
	var fan_dev: Fan = load("res://addons/tk_build/devices/fan.gd").new()
	fan_dev.force = 300.0
	# in the air: on the floor, friction against a thrust vector that follows the build spins it out
	var rig := part(Vector3(0, 3, 10))
	var fan_part := part(Vector3(0, 3, 11), fan_dev)
	for n in [rig, fan_part]: world.add_child(n)
	await step(2)
	bonds.bond(fan_part, rig)
	var island := bonds.body_of(rig)
	island.sleeping = false
	island.gravity_scale = 0.0 # free fall would otherwise reach the floor inside the measured window
	await step(60)
	var push := island.linear_velocity.dot(-fan_part.global_basis.z)
	# force / mass over the measured second: a magnitude band, so the force's size is asserted, not just that it moved
	var expected := fan_dev.force / island.mass * 60.0 / Engine.physics_ticks_per_second
	check(absf(push - expected) < 0.1 * expected, "the fan pushes the build (%.2f m/s, expected ~%.2f)" % [push, expected])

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
