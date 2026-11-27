class_name TimeBomb
extends TkDevice
## Counts down, then throws every body near it outward and consumes its part.

signal detonated

@export var fuse_time := 3.0
@export var radius := 6.0
@export var strength := 120.0 ## impulse at the centre, falling off to 0 at `radius`
@export var consume := true

var exploded := false
var _age := 0.0


func tk_tick(dt: float) -> void:
	if exploded:
		return
	_age += dt
	if _age >= fuse_time:
		explode()


func explode() -> void:
	if exploded:
		return
	exploded = true
	var at := part.global_position
	for e in bodies_within(at, radius):
		var b: RigidBody3D = e.body
		var d := b.global_position - at
		var dist := clampf(d.length(), 0.5, radius)
		b.sleeping = false
		b.apply_central_impulse(d.normalized() * strength * (1.0 - dist / radius))
	detonated.emit()
	if consume:
		part.queue_free()
