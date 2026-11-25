class_name BuildHand
extends UltraHand
## Player input for the UltraHand node, plus the glue preview line. The bindings are listed in KEYS, which the HUD shows.

const KEYS := [
	["LMB", "grab / release"],
	["Wheel", "pull / push"],
	["Q / E", "rotate yaw"],
	["R / F", "rotate pitch"],
	["G", "bond (glue)"],
	["X", "unbond held part"],
	["B", "save held build"],
	["N", "autobuild saved build"],
	["T", "spawn a 1000-part welded cube"],
	["WASD", "move   Space jump   Shift sprint"],
	["V", "toggle fly (Space / Ctrl up / down)"],
	["Esc", "free the mouse"],
]

@export var glue: MeshInstance3D ## its mesh must be an ImmediateMesh
@export var build_parent: Node ## where autobuilt parts go
@export var crate: PackedScene ## the part T stacks into a 10x10x10 cube

var blueprint := {}
var last_action := ""
var candidate := {} ## this frame's glue target, shared with the HUD


func _unhandled_input(e: InputEvent) -> void:
	if Input.mouse_mode != Input.MOUSE_MODE_CAPTURED:
		return
	if e is InputEventMouseButton and e.pressed:
		match e.button_index:
			MOUSE_BUTTON_LEFT:
				if is_holding(): release(); last_action = "released"
				else: last_action = "grabbed" if grab() else "nothing to grab"
			MOUSE_BUTTON_WHEEL_UP: adjust_distance(0.5)
			MOUSE_BUTTON_WHEEL_DOWN: adjust_distance(-0.5)
	elif e is InputEventKey and e.pressed and not e.echo:
		match e.keycode:
			KEY_Q: rotate_held(Vector3.UP, 1)
			KEY_E: rotate_held(Vector3.UP, -1)
			KEY_R: rotate_held(Vector3.RIGHT, 1)
			KEY_F: rotate_held(Vector3.RIGHT, -1)
			KEY_G: last_action = "bonded" if bond() else "nothing in reach to bond"
			KEY_X: last_action = "unbonded %d" % unbond()
			KEY_B:
				if is_holding():
					blueprint = save_blueprint(get_held())
					last_action = "saved a %d-part build" % blueprint["parts"].size()
			KEY_N:
				if not blueprint.is_empty():
					build_blueprint(blueprint, _ahead(6.0), build_parent)
					last_action = "autobuilt"
			KEY_T:
				var t := Time.get_ticks_usec()
				_spawn_cube(_ahead(14.0))
				last_action = "1000-part cube welded in %.1f ms" % ((Time.get_ticks_usec() - t) / 1000.0)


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
