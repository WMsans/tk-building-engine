class_name HoverStone
extends TkDevice
## TotK's hover stone (`ExecuteFloatingStoneMotion`, decompiled from v1.2.1; our code): switched on, it records
## its pose, and from then on steers its build back to that pose, position and rotation both, so the build
## hangs where and how it was. A force, not a frozen body, so it still collides. TotK's stone weighs 2500 kg;
## here the hold is capped at `max_accel` of the stone's own mass, so a build much heavier than it sags.

@export var stiffness := 4.0 ## 1/s: velocity back toward the recorded pose, per metre or radian off it
@export var response := 8.0 ## 1/s: how fast the build's velocity is brought to that
@export var max_accel := 40.0 ## m/s^2 of the stone's own mass the hold may use

var target := Transform3D()
var _holding := false


func tk_tick(dt: float) -> void:
	if not _holding or island.has_meta(&"tk_held"): # carried by the hand: hold where it is let go
		target = part.global_transform
		_holding = true
		return
	var g := float(ProjectSettings.get_setting("physics/3d/default_gravity", 9.8)) * island.gravity_scale
	var want := (target.origin - part.global_position) * stiffness
	var f := ((want - island.linear_velocity) * response + Vector3.UP * g) * island.mass
	var cap := part.mass * max_accel
	island.sleeping = false
	island.apply_central_force(f.limit_length(cap))
	# rotation: turn back toward the recorded basis, at a rate the stone can afford for this build
	var q := (target.basis * part.global_basis.inverse()).get_rotation_quaternion()
	var w := q.get_axis() * q.get_angle() * stiffness if q.get_angle() > 1e-4 else Vector3.ZERO
	var share := clampf(cap / maxf(f.length(), cap), 0.0, 1.0)
	island.angular_velocity = island.angular_velocity.move_toward(w, response * share * 2.0 * dt)


func tk_stop() -> void:
	_holding = false
