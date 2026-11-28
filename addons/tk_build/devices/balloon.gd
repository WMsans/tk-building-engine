class_name Balloon
extends TkDevice
## TotK's balloon has no motion of its own: hot air lifts it. Its envelope carries a `LiftFireArea` (a 2 m
## capsule under it); fire there heats it, heated it rises, and it cools when the fire stops. Here switching it
## on heats it (a burner of its own), and so does a burning FlameEmitter pointing up within `fire_area` under it,
## on or off. The lift is an acceleration of the balloon's own mass, as TotK's devices push.

@export var lift := 40.0 ## m/s^2 of the balloon's own mass, fully heated (tuned: it carries a burner and a 4 kg crate)
@export var fire_area := Vector2(2.0, 3.0) ## radius, and how far below the envelope's centre a flame counts
@export var envelope := 1.4 ## how far above the part origin the envelope's centre is (the origin sits at the basket)
@export var max_rise := 8.0 ## m/s: the lift fades to nothing at this climb speed, so a lone balloon floats up, not off
@export var heat_rate := 0.5 ## per second, heating and cooling

var heat := 0.0 ## 0..1


func _physics_process(dt: float) -> void:
	super(dt) # resolves `island`; it heats and cools on or off, so tk_tick is unused
	if island == null:
		return
	heat = move_toward(heat, 1.0 if active or _fire_below() else 0.0, heat_rate * dt)
	if heat > 0.0: # lifted at the envelope, above the build's mass, so it hangs upright like a real balloon
		island.sleeping = false
		var fade := clampf(1.0 - island.linear_velocity.y / max_rise, 0.0, 1.0)
		island.apply_force(Vector3.UP * lift * heat * fade * part.mass, _envelope_at() - island.global_position)


func _fire_below() -> bool:
	var at := _envelope_at() # a flame anywhere under the envelope counts, glued off-centre under it too
	for f: Node3D in get_tree().get_nodes_in_group(&"tk_fire"):
		var d := at - f.global_position
		if d.y > 0.0 and d.y < fire_area.y and Vector2(d.x, d.z).length() < fire_area.x \
				and -f.global_basis.z.normalized().y > 0.5:
			return true
	return false


func _envelope_at() -> Vector3:
	return bonds.get_part_transform(part) * Vector3(0.0, envelope, 0.0)
