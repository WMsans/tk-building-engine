extends Node
## Lights a device's Zonai markings while it runs, as TotK's devices light theirs (SpObj_ZonauLight). Put it
## beside the TkDevice under a part; it lights every `Marking*` mesh under the part. Each part gets its own
## copy of the marking material, so one device switching on does not light the rest.

@export var on_energy := 4.0
@export var off_energy := 0.3
@export var effect: Node3D ## shown while the device runs: the flame's fire, the shock's field

const STRETCH := 0.35 ## how far a spring's plate pops up when it launches

var _mats: Array[BaseMaterial3D] = []


func _ready() -> void:
	var part := get_parent()
	for m: MeshInstance3D in part.find_children("Marking*", "MeshInstance3D", true, false):
		var mat := m.get_active_material(0) as BaseMaterial3D
		if mat == null:
			continue
		mat = mat.duplicate()
		m.set_surface_override_material(0, mat)
		_mats.append(mat)
	var dev: TkDevice = part.find_children("*", "TkDevice", false, false).front()
	if dev:
		dev.active_changed.connect(_light)
		_light(dev.active)
		if dev.has_signal(&"launched"):
			dev.connect(&"launched", _stretch.unbind(1))


func _light(on: bool) -> void:
	for m in _mats:
		m.emission_energy_multiplier = on_energy if on else off_energy
	if effect:
		effect.visible = on


func _stretch() -> void:
	var plate := get_parent().find_child("Front", true, false) as Node3D
	if plate == null:
		return
	if not plate.has_meta(&"rest"):
		plate.set_meta(&"rest", plate.position)
	var rest: Vector3 = plate.get_meta(&"rest")
	var t := create_tween()
	t.tween_property(plate, "position", rest + Vector3.UP * STRETCH, 0.06)
	t.tween_property(plate, "position", rest, 0.3).set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)
