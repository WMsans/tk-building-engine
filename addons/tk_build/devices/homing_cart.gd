class_name HomingCart
extends TkDevice
## Drives horizontally at the nearest node in the `tk_target` group, or at `target` when one is set.

@export var force := 300.0
@export var seek_radius := 50.0
@export var target: Node3D
@export var refresh := 0.25

var _hunt := 0.0


func tk_tick(dt: float) -> void:
	_hunt -= dt
	if _hunt <= 0.0 or not is_instance_valid(target):
		_hunt = refresh
		target = _nearest()
	if target == null:
		return
	var d := target.global_position - part.global_position
	d.y = 0.0
	if d.length() < 0.2:
		return
	bonds.apply_at_part(island, part, d.normalized() * force)


func _nearest() -> Node3D:
	var best: Node3D = null
	var best_d := seek_radius
	for n in get_tree().get_nodes_in_group(&"tk_target"):
		var p := n as Node3D
		if p == null:
			continue
		var d := part.global_position.distance_to(p.global_position)
		if d < best_d:
			best_d = d
			best = p
	return best
