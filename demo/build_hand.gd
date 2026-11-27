class_name BuildHand
extends UltraHand
## Player input for the UltraHand node (project InputMap actions), plus the glue preview line.
## HELP lists the bindings for the HUD: [actions, what they do]; the keys come from the InputMap.

const HELP := [
	[[&"hand_grab"], "grab / release"],
	[[&"hand_pull", &"hand_push"], "pull / push"],
	[[&"hand_yaw_left", &"hand_yaw_right"], "rotate yaw"],
	[[&"hand_pitch_up", &"hand_pitch_down"], "rotate pitch"],
	[[&"hand_bond"], "bond (glue)"],
	[[&"hand_unbond"], "unbond held part"],
	[[&"blueprint_save"], "save held build"],
	[[&"blueprint_build"], "autobuild saved build"],
	[[&"spawn_cube"], "spawn a 1000-part welded cube"],
	[[&"device_toggle"], "switch devices on/off"],
	[[&"move_forward", &"move_left", &"move_back", &"move_right"], "move"],
	[[&"jump", &"descend"], "jump / fly up, fly down"],
	[[&"sprint"], "sprint"],
	[[&"toggle_fly"], "toggle fly"],
	[[&"free_mouse"], "free the mouse"],
]

@export var glue: MeshInstance3D ## its mesh must be an ImmediateMesh
@export var build_parent: Node ## where autobuilt parts go
@export var crate: PackedScene ## the part T stacks into a 10x10x10 cube

## One entry per Zonai device, spawned by its own key. Colours only distinguish them in the demo. `mass` is
## TotK's for the device (SpObj_*_Physical RigidBodyEntityParam), at 1/100 to suit the demo's small parts:
## TotK's devices push with an acceleration of their own mass, so the ratios decide what a build can lift.
const WHEEL := preload("res://demo/wheel.tscn")

const DEVICES := [
	{"name": "fan", "script": "res://addons/tk_build/devices/fan.gd", "action": &"device_1", "color": Color(0.55, 0.75, 1.0), "mass": 3.0},
	{"name": "rocket", "script": "res://addons/tk_build/devices/rocket.gd", "action": &"device_2", "color": Color(0.9, 0.35, 0.25), "mass": 3.0},
	{"name": "balloon", "script": "res://addons/tk_build/devices/balloon.gd", "action": &"device_3", "color": Color(0.85, 0.8, 0.5), "mass": 6.0},
	{"name": "hover stone", "script": "res://addons/tk_build/devices/hover_stone.gd", "action": &"device_4", "color": Color(0.7, 0.7, 0.8), "mass": 25.0},
	{"name": "spring", "script": "res://addons/tk_build/devices/spring.gd", "action": &"device_5", "color": Color(0.5, 0.8, 0.4), "mass": 10.0},
	{"name": "time bomb", "script": "res://addons/tk_build/devices/time_bomb.gd", "action": &"device_6", "color": Color(0.2, 0.2, 0.25), "mass": 3.0},
	{"name": "cannon", "script": "res://addons/tk_build/devices/cannon.gd", "action": &"device_7", "color": Color(0.35, 0.35, 0.4), "mass": 1.0},
	{"name": "shock emitter", "script": "res://addons/tk_build/devices/shock_emitter.gd", "action": &"device_8", "color": Color(0.95, 0.9, 0.3), "mass": 1.0},
	{"name": "flame emitter", "script": "res://addons/tk_build/devices/flame_emitter.gd", "action": &"device_9", "color": Color(0.95, 0.55, 0.2), "mass": 1.0},
	{"name": "homing cart", "script": "res://addons/tk_build/devices/homing_cart.gd", "action": &"device_0", "color": Color(0.6, 0.5, 0.9), "mass": 30.0},
	{"name": "steering stick", "script": "res://addons/tk_build/devices/steering_stick.gd", "action": &"device_minus", "color": Color(0.4, 0.9, 0.7), "mass": 1.0},
	{"name": "wheel", "scene": "res://demo/wheel.tscn", "action": &"device_wheel"},
	{"name": "break on impact", "script": "res://addons/tk_build/devices/break_on_impact.gd", "action": &"device_equal", "color": Color(0.8, 0.3, 0.5), "mass": 1.0},
]

var blueprint := {}
var last_action := ""
var candidate := {} ## this frame's glue target, shared with the HUD
var last_device: RigidBody3D ## the last device spawned: what Z switches when you aim at nothing


func _unhandled_input(e: InputEvent) -> void:
	if Input.mouse_mode != Input.MOUSE_MODE_CAPTURED:
		return
	for d: Dictionary in DEVICES:
		if e.is_action_pressed(d["action"]):
			_spawn_device(_ahead(6.0), d)
			return
	if e.is_action_pressed(&"hand_grab"):
		if is_holding():
			release()
			last_action = "released"
		else:
			last_action = "grabbed" if grab() else "nothing to grab"
	elif e.is_action_pressed(&"hand_pull"): adjust_distance(0.5)
	elif e.is_action_pressed(&"hand_push"): adjust_distance(-0.5)
	elif e.is_action_pressed(&"hand_yaw_left"): rotate_held(Vector3.UP, 1)
	elif e.is_action_pressed(&"hand_yaw_right"): rotate_held(Vector3.UP, -1)
	elif e.is_action_pressed(&"hand_pitch_up"): rotate_held(Vector3.RIGHT, 1)
	elif e.is_action_pressed(&"hand_pitch_down"): rotate_held(Vector3.RIGHT, -1)
	elif e.is_action_pressed(&"hand_bond"): last_action = "bonded" if bond() else "nothing in reach to bond"
	elif e.is_action_pressed(&"hand_unbond"): last_action = "unbonded %d" % unbond()
	elif e.is_action_pressed(&"blueprint_save"):
		if is_holding():
			blueprint = save_blueprint(get_held())
			last_action = "saved a %d-part build" % blueprint["parts"].size()
	elif e.is_action_pressed(&"blueprint_build"):
		if not blueprint.is_empty():
			build_blueprint(blueprint, _ahead(6.0), build_parent)
			last_action = "autobuilt"
	elif e.is_action_pressed(&"spawn_cube"):
		var t := Time.get_ticks_usec()
		_spawn_cube(_ahead(14.0))
		last_action = "1000-part cube welded in %.1f ms" % ((Time.get_ticks_usec() - t) / 1000.0)
	elif e.is_action_pressed(&"spawn_car"):
		_spawn_car(_ahead(7.0))
	elif e.is_action_pressed(&"spawn_mk2"):
		_spawn_mk2(_ahead(5.0))
	elif e.is_action_pressed(&"device_toggle"):
		last_action = _toggle_devices()


func _process(_dt: float) -> void:
	var im := glue.mesh as ImmediateMesh
	im.clear_surfaces()
	candidate = get_bond_candidate()
	if candidate.is_empty():
		return
	im.surface_begin(Mesh.PRIMITIVE_LINES)
	im.surface_add_vertex(candidate.from)
	im.surface_add_vertex(candidate.point)
	im.surface_end()


func _ahead(dist: float) -> Transform3D:
	return Transform3D(Basis(Vector3.UP, camera.global_rotation.y), camera.global_position - camera.global_basis.z * dist + Vector3.UP * 2.0)


func _spawn_device(at: Transform3D, info: Dictionary) -> void:
	var b: RigidBody3D
	if info.has("scene"):
		b = load(info.scene).instantiate()
	else:
		b = RigidBody3D.new()
		b.mass = info.get("mass", 1.0)
		var cs := CollisionShape3D.new()
		var shape := BoxShape3D.new()
		shape.size = Vector3(0.8, 0.8, 0.8)
		cs.shape = shape
		b.add_child(cs)
		var mesh := MeshInstance3D.new()
		var box := BoxMesh.new()
		box.size = Vector3(0.8, 0.8, 0.8)
		var mat := StandardMaterial3D.new()
		mat.albedo_color = info.color
		box.material = mat
		mesh.mesh = box
		b.add_child(mesh)
		var dev: TkDevice = load(info.script).new()
		dev.active = info.name == "steering stick" # the rest wait for a switch, as they do in the game
		b.add_child(dev)
	build_parent.add_child(b)
	b.global_transform = at
	last_device = b
	last_action = "spawned a %s - glue it, then Z" % info.name if info.name == "wheel" else "spawned a %s - Z switches it on" % info.name


## A complete car: crate chassis, four wheels, a stick and a stabilizer. The stick drives (W/S) and steers
## (A/D); the wheels follow it.
func _spawn_car(at: Transform3D) -> void:
	at.origin.y = 1.0 # wheel centres at 0.5: the car rests on a flat floor
	var chassis := crate.instantiate() as RigidBody3D
	build_parent.add_child(chassis)
	chassis.global_transform = at
	var stick := SteeringStick.new()
	stick.read_input = true
	chassis.add_child(stick)
	chassis.add_child(Stabilizer.new())
	var pairs := []
	for x in [-0.65, 0.65]:
		for z in [-0.55, 0.55]:
			var w := WHEEL.instantiate() as RigidBody3D
			build_parent.add_child(w)
			w.global_transform = Transform3D(Basis(Vector3.UP, PI / 2.0), at.origin + Vector3(x, -0.5, z))
			pairs.append([chassis, w])
	bonds.bond_all(pairs)
	last_device = null
	last_action = "spawned a car - W/S drives, A/D steers"


## TotK's Mk2 hover bike: two fans side by side blowing down, and a steering stick on top between them. Stand
## on it and the stick switches the fans on; W/S pitch it to fly forward and back, A/D bank and turn it.
func _spawn_mk2(at: Transform3D) -> void:
	at.origin.y = 0.5
	var fan_info: Dictionary = DEVICES.filter(func(d: Dictionary) -> bool: return d.name == "fan")[0]
	var stick_info: Dictionary = DEVICES.filter(func(d: Dictionary) -> bool: return d.name == "steering stick")[0]
	var fans := []
	for x in [-0.45, 0.45]:
		# a fan pushes along its -Z: turned a quarter about X, that is world up
		_spawn_device(at * Transform3D(Basis(Vector3.RIGHT, PI / 2.0), Vector3(x, 0.0, 0.0)), fan_info)
		fans.append(last_device)
	_spawn_device(at * Transform3D(Basis(), Vector3(0.45, 0.8, 0.0)), stick_info)
	var stick_part := last_device
	for c in stick_part.get_children():
		if c is SteeringStick:
			c.read_input = true
	bonds.bond_all([[fans[0], fans[1]], [fans[1], stick_part]])
	last_device = null
	last_action = "spawned a Mk2 - stand on it to fly (W/S pitch, A/D turn, jump off)"


func _toggle_devices() -> String:
	var p := get_held() if is_holding() else _aimed_part()
	if p == null:
		return "aim at a device, or spawn one first"
	var devs := []
	for q: RigidBody3D in bonds.get_parts(p):
		for c in q.get_children():
			if c is TkDevice:
				devs.append(c)
	if devs.is_empty():
		return "no devices on that build"
	var on := not devs.any(func(d: TkDevice) -> bool: return d.active)
	for d: TkDevice in devs:
		d.active = on
	return "switched %d device(s) %s" % [devs.size(), "on" if on else "off"]


## What Z switches. A ray first; then the part nearest that ray within 2 m, so a small device does not need a
## pixel-perfect hit; finally the device spawned last, wherever it rolled.
func _aimed_part() -> RigidBody3D:
	var from := camera.global_position
	var fwd := -camera.global_basis.z
	var hit := get_world_3d().direct_space_state.intersect_ray(
		PhysicsRayQueryParameters3D.create(from, from + fwd * max_grab_distance))
	if not hit.is_empty():
		var hit_part := bonds.part_from_hit(hit.collider, hit.shape)
		if hit_part:
			return hit_part # a wall or the ground is not a switch, so fall through to the aim assist
	var best: RigidBody3D = null
	var best_off := 2.0
	for q: RigidBody3D in build_parent.get_children():
		var v := q.global_position - from
		var along := v.dot(fwd)
		if along <= 0.0 or along > max_grab_distance:
			continue
		var off := (v - fwd * along).length()
		if off < best_off:
			best_off = off
			best = q
	return best if best else (last_device if is_instance_valid(last_device) else null)


func _spawn_cube(at: Transform3D) -> void:
	var grid := {}
	for x in 10: for y in 10: for z in 10:
		var b := crate.instantiate() as RigidBody3D
		build_parent.add_child(b)
		b.global_transform = at * Transform3D(Basis(), Vector3(x - 4.5, y, z - 4.5))
		grid[Vector3i(x, y, z)] = b
	var pairs := []
	for k: Vector3i in grid:
		for d: Vector3i in [Vector3i(1, 0, 0), Vector3i(0, 1, 0), Vector3i(0, 0, 1)]:
			if grid.has(k + d):
				pairs.append([grid[k], grid[k + d]])
	bonds.bond_all(pairs)
