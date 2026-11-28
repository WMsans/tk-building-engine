class_name UltraHandFx
extends Node3D
## What the hand is doing, drawn: a rim glow on the held build (TotK's Ultrahand look), optionally on the
## build it would stick to; a stretchy glue preview between the two contact points while a bond is in reach;
## a glue blob left at every joint the hand makes (or add_glue reports). Every look is a setting; an empty
## slot turns that effect off. Timings and the stretch thinning are TotK's BondConnectionEffectParam.
## A glowed mesh keeps its own overlay in meta `tk_fx_overlay` ([previous]) until it is put back;
## UltraHand.save_blueprint reads it, so a build saved while held saves no glow.

@export var hand: UltraHand
@export var held_overlay: Material = preload("res://addons/tk_build/ultra_hand_glow.tres")
## The build the glue would stick to. TotK tints it yellow (its UltraHandVoxelRendererParam colour, 5/5/1.5)
## while the held build glows green.
@export var target_overlay: Material = preload("res://addons/tk_build/ultra_hand_target.tres")

@export_group("Glue preview")
@export var glue_mesh: Mesh = _goo() ## 1 m tall, 1 m wide along Y (the node stretches it); UV2.x numbers the strands
@export var glue_material: Material = preload("res://addons/tk_build/ultra_hand_glue.tres")
@export var glue_radius := 0.13
## How far the goo runs on into each part. The default shader closes each end in a round dollop there, so
## the part's own surface (a face, an edge, a corner) cuts it and decides where the glue visibly starts.
@export var glue_embed := 0.2
@export var glue_in_time := 1.667 ## SkeltalAnimeFrameIn 100, read as frames at 60 fps
@export var glue_out_time := 1.0 ## SkeltalAnimeFrameOut 60
@export_range(0, 1) var stretch_contraction := 0.15 ## StretchContractionRate: thinner when stretched

@export_group("Joint glue")
enum JointVisibility { ALWAYS, WHILE_HOLDING, NEVER }
@export var joint_mesh: Mesh = _sphere()
@export var joint_material: Material = preload("res://addons/tk_build/ultra_hand_joint.tres")
@export var joint_size := 0.3
@export var joint_visibility := JointVisibility.ALWAYS ## TotK's is unknown

var glue_preview := MeshInstance3D.new()
var _glue_alpha := 0.0
var _glue_ends := [Vector3.ZERO, Vector3.ZERO, Vector3.UP] ## from, point, normal of the last candidate
var _joints: Array[Dictionary] = [] ## {node, a, b, local}
var _bond_count := 0

var _applied := {} ## GeometryInstance3D -> true, everything currently overlaid
var _key := [] ## what the overlays were computed for: [held, target, bond count]


func _ready() -> void:
	glue_preview.visible = false
	add_child(glue_preview)
	if hand:
		hand.bonded.connect(add_glue)


func _process(dt: float) -> void:
	update_fx(dt)


## A glue blob at `point` on the joint between `a` and `b`, facing `normal`. It follows `a`, and goes when
## the bond does.
func add_glue(a: RigidBody3D, b: RigidBody3D, point: Vector3, normal: Vector3) -> void:
	var n := MeshInstance3D.new()
	n.mesh = joint_mesh
	n.material_override = joint_material
	add_child(n)
	var world := Transform3D(_basis_y(normal).scaled_local(Vector3(joint_size, joint_size * 0.35, joint_size)), point)
	_joints.append({node = n, a = a, b = b, local = hand.bonds.get_part_transform(a).affine_inverse() * world})
	_bond_count = hand.bonds.get_bond_count()


func get_joint_count() -> int:
	return _joints.size()


func get_glue_alpha() -> float:
	return _glue_alpha


func update_fx(dt: float) -> void:
	if hand == null or hand.bonds == null:
		return
	var held := hand.get_held()
	var c := hand.get_bond_candidate()
	_update_glue(c, dt)
	_update_joints(held != null)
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


func _update_glue(c: Dictionary, dt: float) -> void:
	if c.is_empty():
		_glue_alpha = move_toward(_glue_alpha, 0.0, dt / glue_out_time if glue_out_time > 0.0 else 1.0)
	else:
		_glue_alpha = move_toward(_glue_alpha, 1.0, dt / glue_in_time if glue_in_time > 0.0 else 1.0)
		_glue_ends = [c.from, c.point, c.normal]
	glue_preview.visible = _glue_alpha > 0.0 and glue_mesh != null
	if not glue_preview.visible:
		return
	glue_preview.mesh = glue_mesh
	glue_preview.material_override = glue_material
	var from: Vector3 = _glue_ends[0]
	var gap := from.distance_to(_glue_ends[1])
	var stretch := clampf(gap / hand.bond_distance, 0.0, 1.0)
	var r := glue_radius * _glue_alpha * lerpf(1.0, 1.0 - stretch_contraction, stretch)
	var y: Vector3 = (_glue_ends[1] - from) if gap >= 0.001 else _glue_ends[2]
	# the mesh is 1 m long along Y about its centre: centred on the gap, running glue_embed into each part
	var span := maxf(gap + 2.0 * glue_embed, 0.001)
	glue_preview.global_transform = Transform3D(_basis_y(y).scaled_local(Vector3(2.0 * r, span, 2.0 * r)),
		(from + _glue_ends[1]) / 2.0)
	glue_preview.set_instance_shader_parameter(&"stretch", stretch) # the default goo necks as it stretches
	glue_preview.set_instance_shader_parameter(&"embed", glue_embed / span) # where the surfaces are along it


func _update_joints(holding: bool) -> void:
	var count := hand.bonds.get_bond_count()
	var recheck := count < _bond_count
	_bond_count = count
	# ponytail: polls the bond count, O(blobs) only when it drops; add a BondServer unbonded signal if it shows in a profile
	var show := joint_visibility == JointVisibility.ALWAYS or (joint_visibility == JointVisibility.WHILE_HOLDING and holding)
	for j: Dictionary in _joints.duplicate():
		# validity first: a freed part can't even be assigned to a typed variable
		var gone: bool = not is_instance_valid(j.a) or not is_instance_valid(j.b) \
			or j.a.is_queued_for_deletion() or j.b.is_queued_for_deletion()
		if not gone and recheck:
			var pairs := hand.bonds.get_bond_pairs([j.a, j.b])
			gone = not (pairs.has([0, 1]) or pairs.has([1, 0]))
		if gone:
			(j.node as Node).queue_free()
			_joints.erase(j)
			continue
		var n: MeshInstance3D = j.node
		n.visible = show
		n.global_transform = hand.bonds.get_part_transform(j.a) * (j.local as Transform3D)


## A basis whose Y is along `y` (any length), X and Z picked to be square to it.
static func _basis_y(y: Vector3) -> Basis:
	var u := y.normalized() if y.length() > 1e-6 else Vector3.UP
	var x := u.cross(Vector3.FORWARD if absf(u.dot(Vector3.FORWARD)) < 0.9 else Vector3.RIGHT).normalized()
	return Basis(x, u, x.cross(u))


## The default glue body: a main column and `strands` thin strings, each a 1 m cylinder numbered in UV2.x
## for the goo shader to shape (the strings are sized and placed there).
static func _goo(strands := 2) -> ArrayMesh:
	var c := CylinderMesh.new()
	c.top_radius = 0.5
	c.bottom_radius = 0.5
	c.height = 1.0
	c.radial_segments = 20
	c.rings = 24 # the shader bends it along its length
	c.cap_top = false # open ends: the goo flares onto the surfaces and fades into them, no flat discs
	c.cap_bottom = false
	var a := c.get_mesh_arrays()
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	for s in strands + 1:
		for i: int in a[Mesh.ARRAY_INDEX]:
			st.set_normal(a[Mesh.ARRAY_NORMAL][i])
			st.set_uv(a[Mesh.ARRAY_TEX_UV][i])
			st.set_uv2(Vector2(s, 0.0))
			st.add_vertex(a[Mesh.ARRAY_VERTEX][i])
	return st.commit()


static func _sphere() -> SphereMesh:
	var m := SphereMesh.new()
	m.radius = 0.5
	m.height = 1.0
	return m
