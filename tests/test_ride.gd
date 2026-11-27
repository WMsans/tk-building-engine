# godot --headless --path . --script res://tests/test_ride.gd
# The player gets on a build, stands and walks on it, and rides it; cars built the way a player glues them drive.
extends SceneTree

var fails := 0
var world: Node3D
var bonds: BondServer

func check(ok: bool, what: String) -> void:
	print(("  ok   " if ok else "  FAIL ") + what)
	if not ok:
		fails += 1

func step(n: int) -> void:
	for i in n: await physics_frame

## The demo's player (demo/main.tscn): capsule 0.4 x 1.7, floor snap 0.35, player.gd, on layer 2.
func player_body() -> CharacterBody3D:
	var p := CharacterBody3D.new()
	p.collision_layer = 2 # builds mask layer 1 only: they hold the player up but do not take its kinematic push
	p.floor_max_angle = 0.872665
	p.floor_snap_length = 0.35
	var cs := CollisionShape3D.new()
	var cap := CapsuleShape3D.new()
	cap.radius = 0.4
	cap.height = 1.7
	cs.shape = cap
	p.add_child(cs)
	var cam := Camera3D.new()
	cam.name = "Camera3D"
	p.add_child(cam)
	p.set_script(load("res://demo/player.gd"))
	return p

func devices(parts: Array, on: bool) -> void:
	for q in parts:
		for c in q.get_children():
			if c is TkDevice:
				c.active = on

func stick_of(parts: Array) -> SteeringStick:
	for c in (parts[0] as Node).get_children():
		if c is SteeringStick:
			return c
	return null

## build_hand.gd's _spawn_car layout on a `chassis` scene, wheels `half` apart, placed at `at`. Each wheel
## rolls toward its local +X (ground normal x axle), so turned a quarter about up they roll toward -Z, the
## stick's forward. `backwards_left` turns the left pair around; `wheel_turn` turns every wheel further.
func car(chassis_scene: String, y: float, half: Vector2, at := Transform3D(), backwards_left := false,
		with_stick := true, wheel_turn := 0.0) -> Array:
	var chassis := (load(chassis_scene) as PackedScene).instantiate() as RigidBody3D
	chassis.transform = at * Transform3D(Basis(), Vector3(0, y, 0))
	world.add_child(chassis)
	if with_stick:
		chassis.add_child(SteeringStick.new())
	var parts := [chassis]
	var pairs := []
	for x in [-half.x, half.x]:
		for z in [-half.y, half.y]:
			var w := (load("res://demo/wheel.tscn") as PackedScene).instantiate() as RigidBody3D
			var yaw := (-PI / 2.0 if (backwards_left and x < 0) else PI / 2.0) + wheel_turn
			w.transform = at * Transform3D(Basis(Vector3.UP, yaw), Vector3(x, 0.5, z))
			world.add_child(w)
			pairs.append([chassis, w])
			parts.append(w)
	await step(2)
	bonds.bond_all(pairs)
	devices(parts, false)
	await step(90)
	return parts

func flat(v: Vector3) -> Vector2:
	return Vector2(v.x, v.z)

func clear(nodes: Array) -> void:
	for q in nodes:
		q.queue_free()
	await step(2)

func ride(name: String, parts: Array) -> void:
	print(name)
	var chassis: RigidBody3D = parts[0]

	# walk at it and jump on, as a player gets on
	var player := player_body()
	player.position = Vector3(0, 1.0, 3.0) # before add_child: a kinematic body moved after it sweeps whatever it crosses
	world.add_child(player)
	await step(10)
	Input.action_press(&"move_forward")
	Input.action_press(&"jump")
	for i in 60: # let go of forward once over the roof
		await physics_frame
		if i == 20:
			Input.action_release(&"jump")
		if player.global_position.z < chassis.global_position.z + 0.2:
			break
	Input.action_release(&"jump")
	Input.action_release(&"move_forward")
	await step(60)
	print("  got on: player %s, car %s up.y %.3f" % [player.global_position, chassis.global_position, chassis.global_basis.y.y])
	check(player.global_position.y > chassis.global_position.y + 0.4, "the player is on top of it")
	check(chassis.global_basis.y.y > 0.95, "getting on does not tip it")

	var a := chassis.global_position
	await step(120)
	print("  stood 2 s: car moved %.2f m" % flat(chassis.global_position - a).length())
	check(flat(chassis.global_position - a).length() < 0.1, "a parked build does not creep under a standing player")

	a = chassis.global_position
	for dir in [&"move_left", &"move_right"]:
		Input.action_press(dir)
		await step(5)
		Input.action_release(dir)
		await step(20)
	print("  walked: car moved %.2f m, up.y %.3f" % [flat(chassis.global_position - a).length(), chassis.global_basis.y.y])
	check(flat(chassis.global_position - a).length() < 0.1, "walking on it does not shove it")

	devices(parts, true)
	stick_of(parts).drive = 1.0
	a = chassis.global_position
	await step(180)
	var moved := flat(chassis.global_position - a).length()
	print("  drove %.2f m in 3 s; player %s car %s" % [moved, player.global_position, chassis.global_position])
	check(moved > 6.0, "it drives with the player on it")
	check(player.global_position.distance_to(chassis.global_position) < 2.5, "the player rides along")
	check(chassis.global_basis.y.y > 0.95, "it drives upright")
	await clear([player] + parts)

func vehicles() -> void:
	print("the car goes where its wheels roll")
	# the stick faces -Z; every wheel is turned a further quarter, so they all roll toward -X
	var parts := await car("res://demo/crate.tscn", 1.0, Vector2(0.65, 0.55), Transform3D(), false, true, PI / 2.0)
	var chassis: RigidBody3D = parts[0]
	devices(parts, true)
	stick_of(parts).drive = 1.0
	var a := chassis.global_position
	await step(120)
	var d := chassis.global_position - a
	print("  stick faces -Z, wheels roll -X: moved x %.2f z %.2f" % [d.x, d.z])
	check(d.x < -5.0 and absf(d.z) < 1.0, "it drives along its wheels, not along the stick")
	await clear(parts)

	print("a wheel glued on backwards drives backwards")
	parts = await car("res://demo/crate.tscn", 1.0, Vector2(0.65, 0.55), Transform3D(), true)
	chassis = parts[0]
	devices(parts, true)
	stick_of(parts).drive = 1.0
	a = chassis.global_position
	var yaw0 := chassis.global_rotation.y
	await step(120)
	var moved := flat(chassis.global_position - a).length()
	var turned := rad_to_deg(absf(angle_difference(yaw0, chassis.global_rotation.y)))
	print("  left pair turned around: moved %.2f m, turned %.0f deg" % [moved, turned])
	check(moved < 2.0 and turned > 30.0, "left and right pushing opposite ways spin it on the spot, as in TotK")
	await clear(parts)

	print("steering")
	parts = await car("res://demo/crate.tscn", 1.0, Vector2(0.65, 0.55))
	chassis = parts[0]
	devices(parts, true)
	var stick := stick_of(parts)
	stick.drive = 1.0
	await step(60)
	stick.steer = 1.0
	yaw0 = chassis.global_rotation.y
	await step(60)
	turned = rad_to_deg(angle_difference(yaw0, chassis.global_rotation.y))
	var speed := bonds.body_of(chassis).linear_velocity.length()
	print("  turned %.0f deg in 1 s, up.y %.3f, %.1f m/s" % [turned, chassis.global_basis.y.y, speed])
	check(turned > 30.0, "full left stick turns it left (the wheels steer: front left, rear right)")
	check(chassis.global_basis.y.y > 0.95, "it corners upright")
	check(speed > 3.0, "it keeps its speed through the turn")
	stick.steer = 0.0 # throttle still on; grip at its friction limit takes about a second to unwind the turn
	await step(60)
	var w0 := absf(bonds.body_of(chassis).angular_velocity.y)
	print("  stick centred: still turning at %.2f rad/s" % w0)
	check(w0 < 0.3, "centred, the wheels straighten and it drives straight")
	await clear(parts)

	print("no stick")
	parts = await car("res://demo/plank.tscn", 0.9, Vector2(1.2, 0.45), Transform3D(), false, false)
	chassis = parts[0]
	devices(parts, true)
	a = chassis.global_position
	await step(120)
	moved = flat(chassis.global_position - a).length()
	print("  moved %.2f m in 2 s" % moved)
	check(moved > 4.0, "switched-on wheels cruise with no stick, as TotK's do with no controller")
	check(chassis.global_position.y > 0.6, "the suspension holds it up (chassis y %.2f)" % chassis.global_position.y)
	await clear(parts)

	print("brake on a slope")
	var ramp := StaticBody3D.new()
	var rs := CollisionShape3D.new()
	rs.shape = BoxShape3D.new()
	(rs.shape as BoxShape3D).size = Vector3(20, 1, 20)
	ramp.add_child(rs)
	var tilt := Transform3D(Basis(Vector3.RIGHT, deg_to_rad(12.0)), Vector3(40, 3, 0))
	ramp.transform = tilt
	world.add_child(ramp)
	var top := tilt * Transform3D(Basis(), Vector3(0, 0.5, 0))
	parts = await car("res://demo/crate.tscn", 1.0, Vector2(0.65, 0.55), top)
	chassis = parts[0]
	a = chassis.global_position
	await step(120)
	print("  crept %.2f m in 2 s" % (chassis.global_position - a).length())
	check((chassis.global_position - a).length() < 0.2, "switched-off wheels hold a car on a 12 deg slope")
	await clear(parts + [ramp])

## The demo's stick reads the move keys (read_input), as build_hand.gd's car does.
func seat() -> void:
	print("flying into a car")
	var parts: Array = await car("res://demo/crate.tscn", 1.0, Vector2(0.65, 0.55))
	var chassis: RigidBody3D = parts[0]
	var player := player_body()
	player.position = Vector3(0, 1.3, 3.0)
	world.add_child(player)
	player.fly = true
	await step(5)
	Input.action_press(&"move_forward")
	await step(40)
	Input.action_release(&"move_forward")
	player.fly = false
	var gap := player.global_position.z - chassis.global_position.z
	print("  stopped %.2f m from the car's centre" % gap)
	check(gap > 0.8, "a flying player stops at the car instead of passing through it")

	print("the stick is a seat")
	stick_of(parts).read_input = true
	devices(parts, true)
	player.add_to_group(&"tk_rider")
	player.position = Vector3(0, 0.85, 3.0)
	await step(30)
	var a := chassis.global_position
	Input.action_press(&"move_back") # walk away from it
	await step(60)
	Input.action_release(&"move_back")
	await step(30)
	print("  keys from the ground: car moved %.2f m" % flat(chassis.global_position - a).length())
	check(flat(chassis.global_position - a).length() < 0.1, "walking beside a car does not drive it")
	player.velocity = Vector3.ZERO
	player.global_position = chassis.global_position + Vector3(0, 1.4, 0)
	await step(30)
	a = chassis.global_position
	Input.action_press(&"move_forward")
	await step(120)
	Input.action_release(&"move_forward")
	var moved := flat(chassis.global_position - a).length()
	print("  keys on the car: car moved %.2f m, player %.2f m from it" % [moved, flat(player.global_position - chassis.global_position).length()])
	check(moved > 4.0, "on the car, forward drives it")
	check(flat(player.global_position - chassis.global_position).length() < 0.6, "the seated rider is not walked off it")
	await clear([player] + parts)

## A 0.8 m device box, as build_hand.gd's _spawn_device makes one.
func device_box(script: String, mass: float, at: Transform3D) -> RigidBody3D:
	var b := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	cs.shape = BoxShape3D.new()
	(cs.shape as BoxShape3D).size = Vector3(0.8, 0.8, 0.8)
	b.add_child(cs)
	b.mass = mass
	var dev: TkDevice = load(script).new()
	dev.active = script.ends_with("steering_stick.gd")
	b.add_child(dev)
	b.transform = at
	world.add_child(b)
	return b

## build_hand.gd's _spawn_mk2: two fans blowing down side by side, a stick on top of one. TotK masses / 100.
func mk2() -> void:
	print("Mk2: two fans and a stick")
	var fans := []
	for x in [-0.45, 0.45]:
		fans.append(device_box("res://addons/tk_build/devices/fan.gd", 3.0, Transform3D(Basis(Vector3.RIGHT, PI / 2.0), Vector3(x, 0.5, 0))))
	var stick_part := device_box("res://addons/tk_build/devices/steering_stick.gd", 1.0, Transform3D(Basis(), Vector3(0.45, 1.3, 0)))
	var stick: SteeringStick = stick_part.get_child(1)
	stick.read_input = true
	await step(2)
	bonds.bond_all([[fans[0], fans[1]], [fans[1], stick_part]])
	await step(60)
	var body := bonds.body_of(stick_part) # its basis is the first fan's, turned on its side: tilt is read off the stick
	var a := body.global_position
	check(not (fans[0].get_child(1) as TkDevice).active, "parked, its fans are off")

	var player := player_body()
	player.position = Vector3(-0.45, 1.8, 0) # on the left fan, beside the stick
	world.add_child(player)
	player.add_to_group(&"tk_rider")
	await step(180)
	var rose := body.global_position.y - a.y
	print("  rider on: rose %.2f m in 3 s, up.y %.3f, player %.2f m from it" % [rose, stick_part.global_basis.y.y, player.global_position.distance_to(body.global_position)])
	check(stick.piloted and (fans[0].get_child(1) as TkDevice).active, "standing on it pilots it and switches the fans on")
	check(rose > 1.0, "it lifts off")
	check(stick_part.global_basis.y.y > 0.95, "level, it hovers level")

	a = body.global_position
	Input.action_press(&"move_forward")
	await step(120)
	var d := body.global_position - a
	print("  forward 2 s: moved %.2f m along -Z (%.2f sideways), up.y %.3f, player %.2f m from it" % [-d.z, absf(d.x), stick_part.global_basis.y.y, player.global_position.distance_to(body.global_position)])
	check(-d.z > 2.0, "forward tips it nose down and it flies forward")
	# a stick on one fan puts the weight off-centre: it must not hold the Mk2 at a lean that slides it sideways
	check(rad_to_deg(atan2(absf(d.x), -d.z)) < 5.0, "it flies where its nose points (%.1f deg off)" % rad_to_deg(atan2(absf(d.x), -d.z)))
	check(stick_part.global_basis.y.y > 0.75, "it stays within its tilt limit")
	check(player.global_position.distance_to(body.global_position) < 2.0, "the rider stays on")
	Input.action_release(&"move_forward")

	var yaw0 := stick_part.global_rotation.y
	Input.action_press(&"move_left")
	await step(60)
	Input.action_release(&"move_left")
	var turned := rad_to_deg(angle_difference(yaw0, stick_part.global_rotation.y))
	print("  left 1 s: turned %.0f deg" % turned)
	check(turned > 20.0, "left banks it into a left turn")
	await step(120)
	print("  centred 2 s: up.y %.3f" % stick_part.global_basis.y.y)
	check(stick_part.global_basis.y.y > 0.95, "let go, it levels")
	await clear([player, stick_part] + fans)

func _initialize() -> void:
	world = Node3D.new()
	root.add_child(world)
	var floor := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor.add_child(fs)
	world.add_child(floor)
	bonds = BondServer.new()
	world.add_child(bonds)
	await step(2)

	await ride("crate car (the demo's ] key)", await car("res://demo/crate.tscn", 1.0, Vector2(0.65, 0.55)))
	await ride("plank car (a plank with four wheels under it)", await car("res://demo/plank.tscn", 0.9, Vector2(1.2, 0.45)))
	await vehicles()
	await seat()
	await mk2()
	print("FAILS: %d" % fails)
	quit(fails)
