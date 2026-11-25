extends CanvasLayer
## Key bindings (from BuildHand.KEYS), the hand's state, and the crosshair. `hand` is set in the scene.

@export var hand: BuildHand

@onready var keys: Label = $Keys
@onready var status: Label = $Status


func _ready() -> void:
	keys.text = "\n".join(BuildHand.KEYS.map(func(k: Array) -> String: return "%-7s %s" % k))


func _process(_dt: float) -> void:
	var held := hand.get_held()
	status.text = "%d fps   bonds %d   %s\n%s%s" % [
		Engine.get_frames_per_second(), hand.bonds.get_bond_count(),
		"holding %s (%d parts)" % [held.name, hand.bonds.get_parts(held).size()] if held else "hand empty",
		"glue ready - press G\n" if held and not hand.candidate.is_empty() else "",
		hand.last_action]
