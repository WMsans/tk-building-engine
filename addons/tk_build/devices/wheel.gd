class_name Wheel
extends TkDevice
## A motorised hinge. Declares tk_joint(), so its part keeps its own body and this drives it.

@export var speed := -6.0 ## rad/s about the joint's Z, relative to the build
@export var max_impulse := 40.0

func tk_joint() -> Dictionary:
	return {anchor = Transform3D(), type = "hinge", min = -180.0, max = 180.0, motor_force = max_impulse}

func tk_tick(_dt: float) -> void:
	var j := bonds.get_joint(part)
	if j == null:
		return
	part.sleeping = false
	j.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, true)
	j.set_param(HingeJoint3D.PARAM_MOTOR_MAX_IMPULSE, max_impulse)
	# -speed: Godot's hinge motor turns node_b at minus the target about the joint's Z, and node_b is this hub.
	# No basis-dependent sign: the wheel turns the same way relative to its build, upside down or not.
	j.set_param(HingeJoint3D.PARAM_MOTOR_TARGET_VELOCITY, -speed)
