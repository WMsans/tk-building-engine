class_name UltraHandFx
extends Node3D
## What the hand is doing, drawn: a rim glow on the held build (TotK's Ultrahand look), optionally on the
## build it would stick to. Every look is a setting; an empty slot turns that effect off.
## A glowed mesh keeps its own overlay in meta `tk_fx_overlay` ([previous]) until it is put back;
## UltraHand.save_blueprint reads it, so a build saved while held saves no glow.

@export var hand: UltraHand
@export var held_overlay: Material = preload("res://addons/tk_build/ultra_hand_glow.tres")
@export var target_overlay: Material ## the bond target's build; TotK's behaviour unknown, so off by default

var _applied := {} ## GeometryInstance3D -> true, everything currently overlaid
var _key := [] ## what the overlays were computed for: [held, target, bond count]


func _process(dt: float) -> void:
	update_fx(dt)


func update_fx(_dt: float) -> void:
	if hand == null or hand.bonds == null:
		return
	var held := hand.get_held()
	var c := hand.get_bond_candidate()
	var other: RigidBody3D = c.other if not c.is_empty() and target_overlay else null
	var key := [held, other, hand.bonds.get_bond_count(), held_overlay, target_overlay]
	if key != _key:
		_key = key
		_restore_all()
		if held and held_overlay:
			_overlay(held, held_overlay)
		if other:
			_overlay(other, target_overlay)


func _overlay(part: RigidBody3D, mat: Material) -> void:
	for p: RigidBody3D in hand.bonds.get_parts(part):
		for g: GeometryInstance3D in p.find_children("*", "GeometryInstance3D", true, false):
			if not g.has_meta(&"tk_fx_overlay"):
				g.set_meta(&"tk_fx_overlay", [g.material_overlay]) # wrapped: set_meta(k, null) would erase it
			g.material_overlay = mat
			_applied[g] = true


func _restore_all() -> void:
	for g: Object in _applied:
		if is_instance_valid(g) and g.has_meta(&"tk_fx_overlay"):
			g.material_overlay = g.get_meta(&"tk_fx_overlay")[0]
			g.remove_meta(&"tk_fx_overlay")
	_applied.clear()
