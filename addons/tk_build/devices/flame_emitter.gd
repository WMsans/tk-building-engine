class_name FlameEmitter
extends TkDevice
## TotK's flame emitter has no physics of its own: it sets fire. It pushes nothing; `ignited` reports each body
## that enters its cone, for a game's fire, and while it burns its part is in the `tk_fire` group, which heats
## a Balloon above it.

signal ignited(body: Node)

@export var range := 5.0
@export var angle := 30.0 ## half-angle of the cone, degrees

var _burning := {}


func tk_tick(_dt: float) -> void:
	part.add_to_group(&"tk_fire")
	var fwd := -part.global_basis.z.normalized()
	var cos_limit := cos(deg_to_rad(angle))
	var now := {}
	for e in bodies_within(part.global_position, range):
		var b: Node3D = e.body
		var to := b.global_position - part.global_position
		if to.length() < 0.01 or to.normalized().dot(fwd) < cos_limit:
			continue
		now[b] = true
		if not _burning.has(b):
			ignited.emit(b)
	_burning = now


func tk_stop() -> void:
	part.remove_from_group(&"tk_fire")
	_burning.clear()
