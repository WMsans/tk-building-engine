class_name Cannon
extends TkDevice
## Fires a projectile along its local -Z and takes the recoil. `fire()` is the trigger; auto_fire does it on a timer.

signal fired

@export var muzzle_speed := 25.0
@export var recoil := 8.0 ## impulse, N*s
@export var cooldown := 0.5
@export var auto_fire := false
@export var projectile: PackedScene ## optional; a plain sphere when empty

var _cool := 0.0


func tk_tick(dt: float) -> void:
	_cool = maxf(_cool - dt, 0.0)
	if auto_fire and _cool == 0.0:
		fire()


func fire() -> bool:
	if _cool > 0.0 or island == null or part.get_parent() == null:
		return false
	_cool = cooldown
	var dir := -part.global_basis.z.normalized()
	var ball := (projectile.instantiate() if projectile else _ball()) as RigidBody3D
	if ball == null:
		return false
	part.get_parent().add_child(ball)
	ball.global_transform = Transform3D(part.global_basis.orthonormalized(), part.global_position + dir * 0.6)
	ball.set_meta("tk_projectile", true)
	ball.linear_velocity = dir * muzzle_speed + island.linear_velocity
	island.sleeping = false
	island.apply_central_impulse(-dir * recoil)
	fired.emit(ball)
	return true


func _ball() -> RigidBody3D:
	var b := RigidBody3D.new()
	b.mass = 0.5
	var cs := CollisionShape3D.new()
	var sphere := SphereShape3D.new()
	sphere.radius = 0.15
	cs.shape = sphere
	b.add_child(cs)
	return b
