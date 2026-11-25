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
	[[&"move_forward", &"move_left", &"move_back", &"move_right"], "move"],
	[[&"jump", &"descend"], "jump / fly up, fly down"],
	[[&"sprint"], "sprint"],
	[[&"toggle_fly"], "toggle fly"],
	[[&"free_mouse"], "free the mouse"],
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
