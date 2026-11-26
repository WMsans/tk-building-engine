extends Node
## Test double: any child of a part that has tk_joint() makes that part a hub.

@export var min_deg := -180.0
@export var max_deg := 180.0
@export var anchor := Transform3D()

func tk_joint() -> Dictionary:
	return {anchor = anchor, type = "hinge", min = min_deg, max = max_deg, motor_force = 20.0}
