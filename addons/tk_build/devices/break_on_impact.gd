class_name BreakOnImpact
extends TkDevice
## The part tears itself off the build when it lands hard. A contact device.

signal broke

@export var impulse_threshold := 20.0

var _broke := false


func uses_contacts() -> bool:
	return true


## Any part of the island landing counts, not only this part's own shape.
func wants_contact(p: RigidBody3D) -> bool:
	return bonds.body_of(p) == island


func tk_contact(_other: Node, _point: Vector3, _normal: Vector3, impulse: Vector3) -> void:
	if _broke or impulse.length() < impulse_threshold:
		return
	if bonds.unbond(part) > 0:
		_broke = true
		broke.emit()
