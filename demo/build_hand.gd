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
	["WASD", "move   Space jump   Shift sprint"],
	["V", "toggle fly (Space / Ctrl up / down)"],
	["Esc", "free the mouse"],
]

@export var glue: MeshInstance3D ## its mesh must be an ImmediateMesh
@export var build_parent: Node ## where autobuilt parts go

var blueprint := {}
var last_action := ""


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
					var cam := get_node(camera_path) as Camera3D
					var at := Transform3D(Basis(Vector3.UP, cam.global_rotation.y), cam.global_position - cam.global_basis.z * 6.0)
					build_blueprint(blueprint, at, build_parent)
					last_action = "autobuilt"


func _process(_dt: float) -> void:
	var im := glue.mesh as ImmediateMesh
	im.clear_surfaces()
	var c := get_bond_candidate()
	if c.is_empty():
		return
	im.surface_begin(Mesh.PRIMITIVE_LINES)
	im.surface_add_vertex(c["from"])
	im.surface_add_vertex(c["to"])
	im.surface_end()
