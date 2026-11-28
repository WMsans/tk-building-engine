# Headless check:  godot --headless --path . --script res://tests/test_device_models.gd
extends SceneTree
## The Blender-made device models (tools/make_device_models.py): markings to light, a `Front` piece that sits
## on the side the device works toward, and a size that keeps the demo's layouts touching.

var fails := 0

func check(ok: bool, what: String) -> void:
	print(("  ok   " if ok else "  FAIL ") + what)
	if not ok: fails += 1

## model -> where `Front`'s centre must be, as [axis, sign, bound]: [2, -1, 0.2] means z < -0.2
const FRONT := {
	"fan": [2, -1, 0.2], "rocket": [2, -1, 0.2], "cannon": [2, -1, 0.2], "flame_emitter": [2, -1, 0.2],
	"steering_stick": [2, -1, 0.05], "spring": [1, 1, 0.2], "balloon": [1, 1, 0.5], "hover_stone": [1, 1, -0.1],
	"time_bomb": [1, 1, 0.2], "shock_emitter": [1, 1, 0.2], "homing_cart": [2, -1, 0.2], "break_on_impact": [],
}

func _initialize() -> void:
	await process_frame # global transforms need the tree running
	for name: String in FRONT:
		var path := "res://demo/devices/models/%s.glb" % name
		var ps := load(path) as PackedScene if ResourceLoader.exists(path) else null
		check(ps != null, "%s: the model exists" % name)
		if ps == null:
			continue
		var m := ps.instantiate() as Node3D
		root.add_child(m)
		var meshes := m.find_children("*", "MeshInstance3D", true, false)
		var markings := meshes.filter(func(n: Node) -> bool: return n.name.begins_with("Marking"))
		var fronts := meshes.filter(func(n: Node) -> bool: return n.name == "Front")
		check(markings.size() >= 1, "%s: has Marking meshes (%d)" % [name, markings.size()])
		check(fronts.size() == 1, "%s: has exactly one Front" % name)
		var box := AABB()
		for i in meshes.size():
			var mi: MeshInstance3D = meshes[i]
			var bb := mi.global_transform * mi.get_aabb()
			box = bb if i == 0 else box.merge(bb)
		var rule: Array = FRONT[name]
		if fronts.size() == 1 and not rule.is_empty():
			var f: MeshInstance3D = fronts[0]
			var c := (f.global_transform * f.get_aabb()).get_center()
			var v: float = c[rule[0]] * rule[1]
			check(v > rule[2], "%s: Front faces the working side (centre %s)" % [name, c])
		if name != "balloon":
			var inside := AABB(Vector3(-0.41, -0.41, -0.41), Vector3(0.82, 0.82, 0.82)).encloses(box)
			check(inside, "%s: fits the 0.8 m cube (%s)" % [name, box])
		if name in ["fan", "steering_stick"]:
			check(box.size.x >= 0.78 and box.size.z >= 0.78, "%s: fills 0.8 m in X and Z (%s)" % [name, box.size])
		m.free()
	print("PASS" if fails == 0 else "%d FAILED" % fails)
	quit(fails)
