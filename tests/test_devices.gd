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
	var w: Wheel = load("res://addons/tk_build/devices/wheel.gd").new()
	var wheel_part := part(Vector3(-10, 0.5, 0), w) # a lone 1 m box as the wheel: axle along its Z
	world.add_child(wheel_part)
	await step(2)
	check(not bonds.is_hub(wheel_part), "a wheel is a plain part: it welds, it is not a hub")
	await step(60)
	check(wheel_part.global_position.y > 0.53, "its suspension lifts it off the floor (y %.2f; one wheel carries it all and sags g / stiffness)" % wheel_part.global_position.y)
	var roll := Vector3.UP.cross(wheel_part.global_basis.z) # ground normal x axle, as TotK rolls
	check(wheel_part.linear_velocity.dot(roll) > 2.0, "switched on, it drives along its rolling direction (%.2f m/s)" % wheel_part.linear_velocity.dot(roll))
	wheel_part.queue_free()

	print("fan")
	var fan_dev: Fan = load("res://addons/tk_build/devices/fan.gd").new()
	fan_dev.thrust = 150.0 # m/s^2 of the fan's own 1 kg
	fan_dev.max_speed = 1e6 # no fade with speed, so the push over the second is thrust x fan mass / build mass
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
	# TotK's rule: an acceleration of the fan's own mass, shared by the build. A magnitude band, so the size is
	# asserted, not just that it moved
	var expected := fan_dev.thrust * fan_part.mass / island.mass * 60.0 / Engine.physics_ticks_per_second
	check(absf(push - expected) < 0.1 * expected, "the fan pushes the build (%.2f m/s, expected ~%.2f)" % [push, expected])

	print("fan wakes a settled build")
	var lift: Fan = load("res://addons/tk_build/devices/fan.gd").new()
	lift.thrust = 0.0 # no thrust yet: the build has to settle and fall asleep with the fan bolted on
	var sleeper := part(Vector3(20, 0.5, 0))
	var lifter := part(Vector3(20, 1.5, 0), lift)
	lifter.rotation_degrees.x = 90.0 # the fan's -Z then points up
	for n in [sleeper, lifter]: world.add_child(n)
	await step(2)
	bonds.bond(lifter, sleeper)
	var settled := bonds.body_of(sleeper)
	await step(120)
	check(settled.sleeping, "the build settles asleep with the fan bolted to it")
	var y0 := settled.global_position.y
	lift.thrust = 60.0 # 60 m/s^2 of the fan's 1 kg, against the 2 kg build's 19.6 N of gravity
	await step(30)
	check(settled.global_position.y > y0 + 0.5, "the fan lifts a build that was asleep (%.2f m)" % (settled.global_position.y - y0))

	print("a device that enters before the server")
	var late: Fan = load("res://addons/tk_build/devices/fan.gd").new()
	late.thrust = 20.0
	var chassis := part(Vector3(0, 3, 30))
	var blower := part(Vector3(0, 3, 31), late)
	bonds.remove_from_group(&"bond_server") # the device's _ready() finds no server to join
	for n in [chassis, blower]: world.add_child(n)
	await step(2)
	bonds.add_to_group(&"bond_server")
	await step(2)
	bonds.bond(blower, chassis)
	var island_late := bonds.body_of(chassis)
	island_late.gravity_scale = 0.0
	await step(60)
	var push_late := island_late.linear_velocity.dot(-blower.global_basis.z)
	check(late.bonds == bonds and push_late > 1.0, "the device resolves a server that entered later (%.2f m/s)" % push_late)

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
