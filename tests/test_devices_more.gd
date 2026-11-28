# godot --headless --path . --script res://tests/test_devices_more.gd
# One block per device: the rest of the Zonai set after wheel, fan and stabilizer.
extends SceneTree

var fails := 0
var world: Node3D
var bonds: BondServer

func check(ok: bool, what: String) -> void:
	print(("  ok   " if ok else "  FAIL ") + what)
	if not ok: fails += 1

func box(pos: Vector3, mass := 1.0) -> RigidBody3D:
	var b := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	b.add_child(cs)
	b.mass = mass
	b.position = pos
	return b

## A part with `dev` under it, when one is given.
func part(pos: Vector3, dev: Node = null, mass := 1.0) -> RigidBody3D:
	var b := box(pos, mass)
	if dev:
		b.add_child(dev)
	return b

func device(file: String) -> Node:
	return load("res://addons/tk_build/devices/" + file).new()

func step(n: int) -> void:
	for i in n: await physics_frame

func reset() -> void:
	if world:
		world.queue_free()
		await step(2)
	world = Node3D.new()
	root.add_child(world)
	var floor_body := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor_body.add_child(fs)
	world.add_child(floor_body)
	bonds = BondServer.new()
	world.add_child(bonds)
	await step(1)

func add(nodes: Array) -> void:
	for n in nodes: world.add_child(n)

func _initialize() -> void:
	await test_rocket()
	await test_balloon()
	await test_hover_stone()
	await test_spring()
	await test_time_bomb()
	await test_cannon()
	await test_shock_emitter()
	await test_flame_emitter()
	await test_homing_cart()
	await test_steering_stick()
	await test_break_on_impact()
	await test_wheel_cuts_out()
	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)

func test_rocket() -> void:
	print("rocket")
	await reset()
	var r := device("rocket.gd")
	r.thrust = 20.0 # m/s^2 of its own 1 kg
	var p := part(Vector3(0, 3, 0), r)
	p.gravity_scale = 0.0
	p.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	p.linear_damp = 0.0
	add([p])
	await step(2)
	var fwd := -p.global_basis.z
	await step(20) # 0.33 s
	var v := p.linear_velocity.dot(fwd)
	check(v > 5.0, "the rocket thrusts along its -Z (%.2f m/s)" % v)
	await step(120) # 2 s more: no burnout
	check(p.linear_velocity.dot(fwd) > v + 15.0, "it keeps thrusting past 2 s (%.2f m/s)" % p.linear_velocity.dot(fwd))
	r.active = false
	await step(2)
	var v_off := p.linear_velocity.dot(fwd)
	await step(30)
	check(absf(p.linear_velocity.dot(fwd) - v_off) < 0.2, "only switching it off stops the thrust")

func test_balloon() -> void:
	print("balloon")
	await reset()
	var b := device("balloon.gd")
	b.lift = 30.0 # m/s^2 of its own 1 kg, against 9.8 of gravity
	b.heat_rate = 4.0
	var p := part(Vector3(0, 3, 0), b)
	b.active = false # off: only fire heats it
	var f := device("flame_emitter.gd")
	f.active = false
	var burner := part(Vector3(0, 1, 0), f) # below the balloon, pointing up
	burner.rotation_degrees.x = 90.0
	burner.freeze = true
	burner.collision_layer = 0 # it only makes fire here, it must not shove the balloon
	add([p, burner])
	await step(2)
	await step(30)
	check(p.linear_velocity.y < 0.0, "with no fire under it the balloon does not lift (%.2f m/s)" % p.linear_velocity.y)
	p.global_position = Vector3(0, 3, 0)
	p.linear_velocity = Vector3.ZERO
	f.active = true
	await step(45)
	check(p.linear_velocity.y > 2.0, "a flame under it heats it and it lifts (%.2f m/s up)" % p.linear_velocity.y)
	f.active = false
	await step(60)
	check(b.heat < 0.01 and p.linear_velocity.y < 0.0, "the fire out, it cools and sinks")

	# switched on, it heats itself: nothing needs to be under it
	b.active = true
	p.global_position = Vector3(0, 3, 0)
	p.linear_velocity = Vector3.ZERO
	await step(45)
	check(p.linear_velocity.y > 2.0, "switched on with no fire, it lifts by itself (%.2f m/s up)" % p.linear_velocity.y)
	b.active = false

	# the origin is the basket floor, so a burner standing in the basket is above it: it is still under the
	# envelope, and the envelope is what the fire heats (TotK's LiftFireArea)
	f.active = true
	b.heat = 0.0
	p.global_position = Vector3(0, 3, 0)
	p.linear_velocity = Vector3.ZERO
	burner.global_position = Vector3(0, 3.3, 0)
	await step(45)
	check(p.linear_velocity.y > 2.0, "a burner in the basket, above the origin, heats it too (%.2f m/s up)" % p.linear_velocity.y)

	# the shipped tuning carries the smallest cargo the demo has: a 4 kg crate
	await reset()
	var bal := device("balloon.gd")
	var fire := device("flame_emitter.gd")
	var craft := part(Vector3(0, 50, 0), bal, 6.0) # the balloon's own mass
	var crate := box(Vector3(0, 52.5, 0), 4.0)
	var jet := part(Vector3(0, 49, 0), fire)
	jet.rotation_degrees.x = 90.0
	jet.freeze = true
	jet.collision_layer = 0
	bal.active = true
	fire.active = true
	bal.heat = 1.0 # already hot: this measures the lift, not the heating
	add([craft, crate, jet])
	bonds.bond_all([[craft, crate]])
	await step(4)
	var island := bonds.body_of(craft)
	await step(60)
	check(island.linear_velocity.y > 3.0, "a balloon and its burner carry a 4 kg crate (%.2f m/s up after 1 s)" % island.linear_velocity.y)

func test_hover_stone() -> void:
	print("hover stone")
	await reset()
	var h := device("hover_stone.gd")
	var p := part(Vector3(0, 4, 0), h)
	add([p])
	await step(2)
	var start := p.global_transform
	await step(120)
	check(p.global_position.distance_to(start.origin) < 0.3, "the hover stone holds where it was (%.2f m off)" % p.global_position.distance_to(start.origin))
	p.angular_velocity = Vector3(0, 0, 3)
	await step(5)
	var knocked := rad_to_deg(p.global_basis.y.angle_to(start.basis.y))
	await step(120)
	var back := rad_to_deg(p.global_basis.y.angle_to(start.basis.y))
	check(knocked > 5.0 and back < 3.0, "and how it was: knocked %.0f deg, back to %.1f deg" % [knocked, back])
	h.active = false
	await step(30)
	check(p.global_position.y < start.origin.y - 0.3, "switching it off lets the build fall")

func test_spring() -> void:
	print("spring")
	await reset()
	var s := device("spring.gd")
	s.launch = 8.0
	var base := box(Vector3(0, 0.5, 0))
	var spring_part := part(Vector3(1, 0.5, 0), s)
	add([base, spring_part])
	await step(2)
	bonds.bond(spring_part, base) # a build, so the part opts into the island's contacts
	var drop := box(Vector3(1, 2.5, 0))
	add([drop])
	var top := drop.global_position.y
	for i in 150:
		await physics_frame
		top = maxf(top, drop.global_position.y)
	check(top > 3.0, "a body dropped on the spring is launched (peak %.2f m)" % top)

func test_time_bomb() -> void:
	print("time bomb")
	await reset()
	var t := device("time_bomb.gd")
	t.fuse_time = 0.3
	t.radius = 4.0
	t.strength = 20.0
	var bomb := part(Vector3(0, 0.5, 0), t)
	var victim := box(Vector3(2, 0.5, 0))
	add([bomb, victim])
	await step(2)
	var peak := 0.0
	for i in 60:
		await physics_frame
		peak = maxf(peak, victim.linear_velocity.length())
	check(peak > 2.0, "the blast throws a nearby body (peak %.2f m/s)" % peak)
	check(not is_instance_valid(bomb), "the bomb is consumed")

func test_cannon() -> void:
	print("cannon")
	await reset()
	var c := device("cannon.gd")
	c.recoil = 8.0
	c.muzzle_speed = 20.0
	var p := part(Vector3(0, 3, 0), c)
	p.gravity_scale = 0.0
	add([p])
	await step(2)
	check(c.fire(), "the cannon fires")
	await step(2)
	check(p.linear_velocity.dot(p.global_basis.z) > 1.0, "the shot kicks the cannon back (%.2f m/s)" % p.linear_velocity.dot(p.global_basis.z))
	var balls := []
	for n in world.get_children():
		if n is RigidBody3D and n.has_meta("tk_projectile"):
			balls.append(n)
	check(balls.size() == 1, "it spawns one projectile")
	if balls.size() == 1:
		check(balls[0].linear_velocity.dot(-p.global_basis.z) > 10.0, "the projectile leaves along the barrel")
	check(not c.fire(), "it respects its cooldown")

func test_shock_emitter() -> void:
	print("shock emitter")
	await reset()
	var e := device("shock_emitter.gd")
	e.radius = 4.0
	e.interval = 0.1
	var emitter := part(Vector3(0, 0.5, 0), e)
	var near := box(Vector3(2, 0.5, 0))
	near.set_meta("tk_conductive", true)
	var far := box(Vector3(-2, 0.5, 0))
	add([emitter, near, far])
	var hit := {}
	e.shocked.connect(func(body: Node) -> void: hit[body] = true)
	await step(2)
	var peak := 0.0
	for i in 30:
		await physics_frame
		peak = maxf(peak, near.linear_velocity.length())
	check(hit.has(near) and not hit.has(far), "it shocks the conductive body and not the other")
	check(peak < 0.5, "electricity pushes nothing, as TotK's has no physics (%.2f m/s)" % peak)

func test_flame_emitter() -> void:
	print("flame emitter")
	await reset()
	var f := device("flame_emitter.gd")
	f.range = 4.0
	f.angle = 25.0
	var emitter := part(Vector3(0, 2, 0), f)
	emitter.gravity_scale = 0.0
	var ahead := box(Vector3(0, 2, -2))
	ahead.gravity_scale = 0.0
	var behind := box(Vector3(0, 2, 2))
	behind.gravity_scale = 0.0
	add([emitter, ahead, behind])
	var lit := {}
	f.ignited.connect(func(body: Node) -> void: lit[body] = true)
	await step(2)
	await step(30)
	check(lit.has(ahead) and not lit.has(behind), "it sets fire to what is in front of it, not behind")
	check(ahead.linear_velocity.length() < 0.5, "fire pushes nothing, as TotK's has no physics (%.2f m/s)" % ahead.linear_velocity.length())
	check(emitter.is_in_group(&"tk_fire"), "while it burns its part is a fire (what heats a balloon)")

func test_homing_cart() -> void:
	print("homing cart")
	await reset()
	var h := device("homing_cart.gd")
	h.force = 20.0
	h.seek_radius = 20.0
	var cart := part(Vector3(0, 2, 0), h)
	cart.gravity_scale = 0.0
	var target := box(Vector3(0, 2, 6))
	target.freeze = true
	target.collision_layer = 0 # the cart drives into it; the check is the direction, not the crash
	target.collision_mask = 0
	target.add_to_group(&"tk_target")
	add([cart, target])
	await step(2)
	await step(45)
	check(cart.linear_velocity.dot(Vector3(0, 0, 1)) > 2.0, "the cart drives at its target (%.2f m/s)" % cart.linear_velocity.dot(Vector3(0, 0, 1)))

func test_steering_stick() -> void:
	print("steering stick (flying)")
	await reset()
	var s := device("steering_stick.gd")
	var stick := part(Vector3(0, 3, 0), s)
	stick.gravity_scale = 0.0
	var fan := device("fan.gd")
	fan.thrust = 0.0
	fan.active = false
	var other := part(Vector3(1, 3, 0), fan)
	other.gravity_scale = 0.0
	add([stick, other])
	await step(2)
	bonds.bond(stick, other)
	bonds.body_of(stick).gravity_scale = 0.0 # the weld is a new body: it does not inherit the parts' setting
	s.piloted = true
	await step(2)
	check(fan.active, "piloted, it switches the build's devices on")
	s.drive = 1.0
	await step(60)
	var nose := rad_to_deg(asin((-stick.global_basis.z).y))
	print("  forward: nose at %.0f deg" % nose)
	check(nose < -10.0 and nose > -s.max_tilt - 8.0, "forward pitches the nose down, no further than max_tilt")
	s.drive = 0.0
	s.steer = 1.0
	var yaw0 := stick.global_rotation.y
	await step(45)
	var turned := rad_to_deg(angle_difference(yaw0, stick.global_rotation.y))
	var bank := stick.global_basis.x.y # right side up = banked left
	print("  left: turned %.0f deg, right side %.2f up" % [turned, bank])
	check(turned > 20.0 and bank > 0.05, "left stick banks it left and turns it left")
	s.steer = 0.0
	await step(120)
	print("  centred: up.y %.3f" % stick.global_basis.y.y)
	check(stick.global_basis.y.y > 0.97, "centred, it levels itself")
	s.piloted = false
	await step(2)
	check(not fan.active, "left, it switches them off again")

func test_break_on_impact() -> void:
	print("break on impact")
	await reset()
	var b := device("break_on_impact.gd")
	b.impulse_threshold = 1.0
	var upper := part(Vector3(0, 4, 0), b)
	var lower := box(Vector3(1, 4, 0))
	add([upper, lower])
	await step(2)
	check(bonds.bond(upper, lower), "the two parts are welded")
	await step(120) # falls 4 m and lands
	check(bonds.get_bond_count() == 0, "a hard landing breaks the bond")
	check(upper.get_parent() != null and lower.get_parent() != null, "both parts survive the break")

func test_wheel_cuts_out() -> void:
	print("wheel throttle")
	await reset()
	var w := device("wheel.gd")
	var wheel_part := part(Vector3(0, 0.5, 0), w) # a lone 1 m box as the wheel: axle along its Z
	add([wheel_part])
	await step(60)
	var roll := Vector3.UP.cross(wheel_part.global_basis.z) # ground normal x axle, as TotK rolls
	check(wheel_part.linear_velocity.dot(roll) > 2.0, "the wheel drives (%.2f m/s)" % wheel_part.linear_velocity.dot(roll))
	w.active = false
	await step(60) # the brake is the drive at target 0, capped at max_accel (4 m/s^2)
	check(wheel_part.linear_velocity.length() < 0.5, "switched off it brakes, as TotK's ClampMotor holds (%.2f m/s)" % wheel_part.linear_velocity.length())
