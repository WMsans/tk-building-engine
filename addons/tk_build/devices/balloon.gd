class_name Balloon
extends TkDevice
## TotK's balloon has no motion of its own: hot air lifts it. Its envelope carries a `LiftFireArea` (a 2 m
## capsule under it); fire there heats it, heated it rises, and it cools when the fire stops. Here a burning
## FlameEmitter pointing up within `fire_area` under the balloon heats it, and the lift is an acceleration of
## the balloon's own mass, as TotK's devices push.

@export var lift := 14.0 ## m/s^2 of the balloon's own mass, fully heated (tuned)
@export var fire_area := Vector2(2.0, 3.0) ## radius, and how far below the balloon a flame counts
@export var heat_rate := 0.5 ## per second, heating and cooling

var heat := 0.0 ## 0..1


func tk_tick(dt: float) -> void:
	heat = move_toward(heat, 1.0 if _fire_below() else 0.0, heat_rate * dt)
	if heat > 0.0:
		push_own_mass(Vector3.UP * lift * heat)


func _fire_below() -> bool:
	for f: Node3D in get_tree().get_nodes_in_group(&"tk_fire"):
		var d := part.global_position - f.global_position
		if d.y > 0.0 and d.y < fire_area.y and Vector2(d.x, d.z).length() < fire_area.x \
				and -f.global_basis.z.normalized().y > 0.5:
			return true
	return false
