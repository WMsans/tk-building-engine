class_name Spring
extends TkDevice
## Launches whatever touches it along its local +Y, on a cooldown. TotK's spring is a piston (`PistonSlider`, a
## slider motor between the spring's base and plate), so the push has a reaction: the spring's own build is
## pushed back by the same impulse. A rider (a CharacterBody3D in the `tk_rider` group) standing on it is thrown
## at `rider_speed`.

signal launched(body: RigidBody3D) ## null for a rider

@export var launch := 12.0 ## impulse, N*s
@export var cooldown := 0.2
@export var rider_speed := 14.0 ## m/s up a rider standing on it leaves at

var _cool := 0.0


func uses_contacts() -> bool:
	return true


func tk_tick(dt: float) -> void:
	_cool = maxf(_cool - dt, 0.0)
	if _cool > 0.0:
		return
	for r in get_tree().get_nodes_in_group(&"tk_rider"):
		var c := r as CharacterBody3D
		if c == null or not c.is_on_floor():
			continue
		for k in c.get_slide_collision_count():
			if c.get_slide_collision(k).get_collider() == island:
				_cool = cooldown
				c.velocity += part.global_basis.y.normalized() * rider_speed
				launched.emit(null)
				return


func tk_contact(other: Node, _point: Vector3, _normal: Vector3, _impulse: Vector3) -> void:
	if _cool > 0.0:
		return
	var b := other as RigidBody3D
	if b == null or b == island:
		return
	_cool = cooldown
	b.sleeping = false
	var j := part.global_basis.y.normalized() * launch
	b.apply_central_impulse(j)
	island.sleeping = false
	island.apply_impulse(-j, part.global_position - island.global_position)
	launched.emit(b)
