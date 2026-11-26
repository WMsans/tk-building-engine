class_name Fan
extends TkDevice
## Pushes its build along its local -Z, at its own anchor.

@export var force := 40.0

func tk_tick(_dt: float) -> void:
	if island:
		bonds.apply_at_part(island, part, -part.global_basis.z.normalized() * force)
