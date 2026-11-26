class_name Stabilizer
extends TkDevice
## Torques its build's up axis toward world up. TotK's stabilizer, in one line of physics.

@export var strength := 6.0
@export var damping := 2.0 ## proportional-only torque oscillates and never settles; this is the brake

func tk_tick(_dt: float) -> void:
	if island == null:
		return
	var up := island.global_basis.y.normalized()
	if up.dot(Vector3.UP) > 0.999: # ~2.5 deg of deadband: the residual tilt is this, not solver slop
		return
	island.sleeping = false # apply_torque is ignored on a sleeping body
	island.apply_torque((up.cross(Vector3.UP) * strength - island.angular_velocity * damping) * island.mass)
