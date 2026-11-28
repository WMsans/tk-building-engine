class_name UltraHand
extends Node3D
## TotK-style Ultrahand for any RigidBody3D. The welding itself (merging bonded parts into one body) is
## the BondServer's job; this node is the hand: grab, carry, rotate, glue, unglue, blueprints.
## Defaults are the game's shipped values (see README). Per-body opt-outs (metadata, any value):
## tk_no_grab (AcceptUltraHand=false), tk_no_bond (IgnoreBondConnection), tk_no_align (IgnoreBondConnectAngleAlign).

signal bonded(part: RigidBody3D, other: RigidBody3D, point: Vector3, normal: Vector3) ## after a weld by bond()

@export var bonds: BondServer
@export var camera: Camera3D
@export var max_grab_distance := 30.0
@export var near_distance := 1.0 ## UltraHandMoveRangeNear
@export var far_distance := 20.0 ## UltraHandMoveRangeFar
@export var move_range_upper := 8.9 ## UltraHandMoveRangeUpper: hold point height above the camera
@export var move_range_lower := -6.1 ## UltraHandMoveRangeLower
@export var bond_distance := 3.0 ## UltraHandBondConnectLength
@export_range(0, 45, 0.5, "degrees") var adjust_normal_angle := 20.0 ## UltraHandAdjustNormalAngle; 0 disables
@export_range(0, 45, 0.5, "degrees") var adjust_axis_angle := 10.0 ## UltraHandAdjustAxisAngle; 0 disables
@export_range(1, 180, 1, "degrees") var rotate_step := 45.0
@export var cancel_distance := 6.0 ## let go when the grab point is stuck this far from the hand...
@export var cancel_time := 0.5 ## ...for this long (seconds)
@export var max_speed := 20.0

var part: RigidBody3D ## the grabbed part
var body: RigidBody3D ## the body simulating it: the part itself, or its welded assembly
var held_island: RigidBody3D ## the part's own island when the hold began: it changing means someone welded or split
var hold_rel: Transform3D ## body relative to the hold frame
var hold_distance := 5.0
var _gravity := 1.0
var _stuck := 0.0


func is_holding() -> bool:
	return part != null


func get_held() -> RigidBody3D:
	return part


func grab() -> bool:
	release()
	var from := camera.global_position
	var hit := get_world_3d().direct_space_state.intersect_ray(
		PhysicsRayQueryParameters3D.create(from, from - camera.global_basis.z * max_grab_distance))
	if hit.is_empty():
		return false
	var p := bonds.part_from_hit(hit.collider, hit.shape)
	if p == null or p.has_meta("tk_no_grab"):
		return false
	hold_distance = clampf(from.distance_to(hit.position), near_distance, far_distance)
	part = p
	_hold()
	return true


func release() -> void:
	_unhold()
	part = null


## `axis` is in the hold frame: UP = world up, RIGHT = the camera's horizontal right.
func rotate_held(axis: Vector3, steps := 1.0) -> void:
	if part:
		hold_rel = Transform3D(Basis(axis.normalized(), deg_to_rad(rotate_step * steps))) * hold_rel


func adjust_distance(delta: float) -> void:
	hold_distance = clampf(hold_distance + delta, near_distance, far_distance)


func get_bond_candidate() -> Dictionary:
	return bonds.find_bond(body, bond_distance) if part else {}


## Glue the held build to the nearest body in reach: snap it flush and square, then weld.
func bond() -> bool:
	if part == null:
		return false
	var c := bonds.find_bond(body, bond_distance)
	if c.is_empty():
		return false
	if not (c.part.has_meta("tk_no_align") or c.other.has_meta("tk_no_align")):
		var n: Vector3 = c.normal
		if adjust_normal_angle > 0.0: # lay the part's nearest face flat on the target surface
			var pb := bonds.get_part_transform(c.part).basis.orthonormalized()
			var face := Vector3.ZERO
			for j in 3:
				var a := pb[j] * (-1.0 if pb[j].dot(n) > 0.0 else 1.0)
				if face == Vector3.ZERO or a.dot(-n) > face.dot(-n):
					face = a
			c = _try_align(c, Basis(Quaternion(face, -n)), adjust_normal_angle)
		if adjust_axis_angle > 0.0: # nearly square to the target part: make it square
			var pb := bonds.get_part_transform(c.part).basis.orthonormalized()
			var ob := bonds.get_part_transform(c.other).basis.orthonormalized()
			var s: Variant = _nearest_axis_basis(ob.transposed() * pb)
			if s != null:
				c = _try_align(c, ob * (s as Basis) * pb.transposed(), adjust_axis_angle)
	body.global_transform = Transform3D(Basis(), c.travel) * body.global_transform # close the gap exactly
	_unhold()
	var ok := bonds.bond(c.part, c.other)
	_hold()
	if ok:
		bonded.emit(c.part, c.other, c.point, c.normal)
	return ok


## Detach the grabbed part from everything it is glued to (TotK's shake).
func unbond() -> int:
	if part == null:
		return 0
	_unhold()
	var n := bonds.unbond(part)
	_hold()
	return n


## Autobuild: the build containing `p` as packed part scenes, layout relative to `p`, and bond pairs.
func save_blueprint(p: RigidBody3D) -> Dictionary:
	var ps := bonds.get_parts(p)
	var root_inv := bonds.get_part_transform(p).affine_inverse()
	var out := []
	for q: RigidBody3D in ps:
		var dup := q.duplicate() as RigidBody3D
		if q == body:
			dup.gravity_scale = _gravity
		dup.transform = Transform3D()
		_own(dup, dup)
		for g: GeometryInstance3D in dup.find_children("*", "GeometryInstance3D", true, false):
			if g.has_meta(&"tk_fx_overlay"): # UltraHandFx's glow ([the part's own, ours]): save the part's own
				var m: Array = g.get_meta(&"tk_fx_overlay")
				if g.material_overlay == m[1]:
					g.material_overlay = m[0]
				g.remove_meta(&"tk_fx_overlay")
		var scene := PackedScene.new()
		scene.pack(dup)
		dup.free()
		out.append({scene = scene, transform = root_inv * bonds.get_part_transform(q)})
	return {parts = out, bonds = bonds.get_bond_pairs(ps)}


func build_blueprint(bp: Dictionary, at: Transform3D, parent: Node) -> Array[RigidBody3D]:
	var made: Array[RigidBody3D] = []
	for d: Dictionary in bp.parts:
		var b := (d.scene as PackedScene).instantiate() as RigidBody3D
		parent.add_child(b)
		b.global_transform = at * (d.transform as Transform3D)
		made.append(b)
	bonds.bond_all(bp.bonds.map(func(pair: Array) -> Array: return [made[pair[0]], made[pair[1]]]))
	return made


func _physics_process(dt: float) -> void:
	if part == null:
		return
	if not is_instance_valid(part):
		release()
		return
	# Someone welded or split the build: its island changed, or (for a hub, whose own body never changes) the
	# assembly it was hanging off was retired by the regroup. The retired body stays a valid object for one more
	# frame, and its RID has left the space, so it must be caught here. O(1) either way, no build walk.
	if bonds.body_of(part) != held_island or not is_instance_valid(body) or body.is_queued_for_deletion():
		_unhold()
		_hold()
	var frame := _frame()
	var target := frame * hold_rel
	var cur := body.global_transform
	# Stuck check at the grab point, which rotations pivot about: a big build turning doesn't trip it.
	# Must stay out of range for cancel_time (TotK warns first: UltraHandCancelNoticeRange), so a fast mouse
	# flick that the build simply hasn't caught up with yet doesn't drop it.
	if (cur * hold_rel.affine_inverse()).origin.distance_to(frame.origin) > cancel_distance:
		_stuck += dt
		if _stuck > cancel_time:
			release()
			return
	else:
		_stuck = 0.0
	var delta := target * cur.affine_inverse()
	var com := cur.origin + PhysicsServer3D.body_get_direct_state(body.get_rid()).center_of_mass
	var q := delta.basis.get_rotation_quaternion()
	if q.w < 0.0:
		q = -q
	body.sleeping = false
	body.linear_velocity = ((delta * com - com) / dt).limit_length(max_speed)
	body.angular_velocity = q.get_axis() * (q.get_angle() / dt) if q.get_angle() > 1e-5 else Vector3.ZERO


func _frame() -> Transform3D:
	var c := camera.global_transform
	var at := c.origin - c.basis.z.normalized() * hold_distance
	at.y = clampf(at.y, c.origin.y + move_range_lower, c.origin.y + move_range_upper)
	# Yaw only: looking up or down moves the hold point but never tilts the held build (as in TotK).
	return Transform3D(Basis(Vector3.UP, camera.global_rotation.y), at)


func _hold() -> void:
	body = bonds.lead_body(part) # the build's biggest island: grabbing a wheel lifts the car
	held_island = bonds.body_of(part)
	_gravity = body.gravity_scale
	body.gravity_scale = 0.0
	body.set_meta(&"tk_held", true) # a hover stone re-records its pose while carried
	hold_rel = _frame().affine_inverse() * body.global_transform
	_stuck = 0.0


func _unhold() -> void:
	if is_instance_valid(body):
		body.gravity_scale = _gravity
		body.remove_meta(&"tk_held")
	body = null
	held_island = null


## Rotate the held body about the contact part's origin when within `limit` degrees; keep it only if the
## same target is still in contact afterwards.
func _try_align(c: Dictionary, rot: Basis, limit: float) -> Dictionary:
	var angle := rot.get_rotation_quaternion().get_angle()
	if angle < 1e-4 or angle >= deg_to_rad(limit):
		return c
	var pivot := bonds.get_part_transform(c.part).origin
	var t := Transform3D(rot, pivot - rot * pivot)
	body.global_transform = t * body.global_transform
	var again := bonds.find_bond(body, bond_distance)
	if not again.is_empty() and again.other == c.other:
		return again
	body.global_transform = t.affine_inverse() * body.global_transform
	return c


## The signed axis permutation nearest to `m`, or null when ambiguous (two columns pick one axis).
static func _nearest_axis_basis(m: Basis) -> Variant:
	var out := Basis()
	var used := 0
	for j in 3:
		var v := m[j]
		var k := v.abs().max_axis_index()
		if used & (1 << k):
			return null
		used |= 1 << k
		var u := Vector3.ZERO
		u[k] = -1.0 if v[k] < 0.0 else 1.0
		out[j] = u
	return out if out.determinant() > 0.0 else null


static func _own(n: Node, owner_node: Node) -> void:
	for c in n.get_children():
		c.owner = owner_node
		_own(c, owner_node)
