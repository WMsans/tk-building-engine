extends CanvasLayer
## Key bindings (BuildHand.HELP, keys read from the InputMap), the hand's state, and the crosshair. `hand` is set in the scene.

@export var hand: BuildHand

@onready var keys: Label = $Keys
@onready var status: Label = $Status
@onready var devices: Label = $Devices


func _ready() -> void:
	keys.text = "\n".join(BuildHand.HELP.map(func(h: Array) -> String: return "%-16s %s" % [_keys(h[0]), h[1]]))
	var lines := PackedStringArray(["spawn (key)"])
	for d: Dictionary in BuildHand.DEVICES:
		lines.append("%s  %s" % [_keys([d["action"]]), d["name"]])
	lines.append("")
	lines.append("%s  car" % _keys([&"spawn_car"]))
	lines.append("%s  Mk2 (stand on it to fly)" % _keys([&"spawn_mk2"]))
	lines.append("")
	lines.append("%s  switch devices" % _keys([&"device_toggle"]))
	devices.text = "\n".join(lines)


## The keys bound to `actions` in the InputMap, e.g. "W/A/S/D" or "Wheel Up/Wheel Down".
static func _keys(actions: Array) -> String:
	var names := []
	for a: StringName in actions:
		var ev := InputMap.action_get_events(a)
		names.append(ev[0].as_text().replace(" - Physical", "").replace(" (Physical)", "").replace("Mouse ", "").replace("Left Button", "LMB").replace("Minus", "-").replace("Equal", "=").replace("BracketLeft", "[").replace("BracketRight", "]") if ev else "-")
	return "/".join(names)


func _process(_dt: float) -> void:
	var held := hand.get_held()
	status.text = "%d fps   bonds %d   %s\n%s%s" % [
		Engine.get_frames_per_second(), hand.bonds.get_bond_count(),
		"holding %s (%d parts)" % [held.name, hand.bonds.get_parts(held).size()] if held else "hand empty",
		"glue ready - press G\n" if held and not hand.candidate.is_empty() else "",
		hand.last_action]
