class_name TkDevice
extends Node
## A part's behaviour. Put this node under a RigidBody3D part. Joins that part to its build through the
## BondServer found in the "bond_server" group.

var part: RigidBody3D
var bonds: BondServer
var island: RigidBody3D ## the body that simulates the part (the part itself, or its welded island)

func _ready() -> void:
	part = get_parent() as RigidBody3D
	bonds = get_tree().get_first_node_in_group(&"bond_server")


func _physics_process(dt: float) -> void:
	if bonds == null or part == null:
		return
	island = bonds.body_of(part)
	if island:
		tk_tick(dt)


func tk_tick(_dt: float) -> void:
	pass
