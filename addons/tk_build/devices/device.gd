class_name TkDevice
extends Node
## A part's behaviour. Put this node under a RigidBody3D part. Joins that part to its build through the
## BondServer found in the "bond_server" group.
##
## `active` gates tk_tick; switching it off calls tk_stop once, so a motor can let go. A device that reacts to
## contacts overrides uses_contacts() and tk_contact(); the part opts into the server's contact pump for it.

signal active_changed(on: bool) ## for a game's art: light up, spin, animate

@export var active := true:
	set(v):
		if v == active:
			return
		active = v
		active_changed.emit(v)

var part: RigidBody3D
var bonds: BondServer
var island: RigidBody3D ## the body that simulates the part (the part itself, or its welded island)
var _running := false
var _shape := SphereShape3D.new()
var _query := PhysicsShapeQueryParameters3D.new()


func _ready() -> void:
	part = get_parent() as RigidBody3D
	if part == null:
		push_error("TkDevice must be a child of a RigidBody3D: %s" % get_path())
		set_physics_process(false)
		return
	bonds = get_tree().get_first_node_in_group(&"bond_server")
	if uses_contacts():
		part.set_meta("tk_contacts", true) # read by BondServer at weld time


func _physics_process(dt: float) -> void:
	if bonds == null:
		bonds = get_tree().get_first_node_in_group(&"bond_server") # the server may enter the tree after this device
		if bonds == null:
			return
	if uses_contacts() and not bonds.part_contact.is_connected(_on_part_contact):
		bonds.part_contact.connect(_on_part_contact)
	island = bonds.body_of(part)
	if island == null:
		return
	if active:
		_running = true
		tk_tick(dt)
	elif _running:
		_running = false
		tk_stop()


## Override to hear part_contact for this device's part.
func uses_contacts() -> bool:
	return false


func tk_tick(_dt: float) -> void:
	pass


## Called once when `active` turns false.
func tk_stop() -> void:
	pass


## Override with uses_contacts() true. `other` is the body that touched this part.
func tk_contact(_other: Node, _point: Vector3, _normal: Vector3, _impulse: Vector3) -> void:
	pass


func _on_part_contact(p: RigidBody3D, other: Node, point: Vector3, normal: Vector3, impulse: Vector3) -> void:
	if active and (p == part or wants_contact(p)):
		tk_contact(other, point, normal, impulse)


## Override to hear contacts of other parts too (e.g. the whole island a part is welded into).
func wants_contact(_p: RigidBody3D) -> bool:
	return false


## Rigid bodies within `radius`, one entry per body, skipping the body this part simulates.
## Each entry is {body = RigidBody3D, part = RigidBody3D}: the part whose shape was hit.
func bodies_within(center: Vector3, radius: float) -> Array:
	_shape.radius = radius
	_query.shape = _shape
	_query.transform = Transform3D(Basis(), center)
	_query.collide_with_bodies = true
	_query.collide_with_areas = false
	var out := []
	var seen := {}
	for hit in part.get_world_3d().direct_space_state.intersect_shape(_query, 64):
		var b := hit.collider as RigidBody3D
		if b == null or b == island or seen.has(b):
			continue
		seen[b] = true
		out.append({body = b, part = bonds.part_from_hit(b, hit.shape)})
	return out


## Push the build with an acceleration of this device's own mass, at the part's anchor. TotK's devices push
## this way (ExecuteRocketMotion and the fan's impulse multiply by the device body's mass), so a heavier device
## pushes harder and every device brings its own weight with its force.
func push_own_mass(accel: Vector3) -> void:
	island.sleeping = false
	bonds.apply_at_part(island, part, accel * part.mass)


## True while a SteeringStick on this build is flying it (its rider is on, or a game set `piloted`).
func is_piloted() -> bool:
	var s: Dictionary = island.get_meta(&"tk_stick", {})
	return s.get("frame", -10) >= Engine.get_physics_frames() - 1 and s.get("piloted", false)
