class_name ShockEmitter
extends TkDevice
## TotK's shock emitter has no physics of its own: it electrifies. Every `interval` it reports each body
## within `radius` that carries the `tk_conductive` meta (on the body or the part that was hit), for a game's
## electric damage. It pushes nothing.

signal pulsed
signal shocked(body: Node)

@export var radius := 3.0
@export var interval := 0.5

var _cool := 0.0


func tk_tick(dt: float) -> void:
	_cool -= dt
	if _cool > 0.0:
		return
	_cool = interval
	for e in bodies_within(part.global_position, radius):
		var p: RigidBody3D = e.part
		if (p != null and p.has_meta("tk_conductive")) or e.body.has_meta("tk_conductive"):
			shocked.emit(e.body)
	pulsed.emit()
