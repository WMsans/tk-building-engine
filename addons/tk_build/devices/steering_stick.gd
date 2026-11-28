class_name SteeringStick
extends TkDevice
## TotK's steering stick (decompiled from v1.2.1; our code). It is a seat: while ridden it hands the rider's
## `drive` and `steer` to its build and switches the build's other devices on, and off again when the rider
## gets off. It pushes nothing itself:
## - on the ground, Wheels read the two and drive and steer themselves (see Wheel);
## - otherwise it flies the build the way TotK's vehicle controller does (`ExecuteControlCombinedVehicle`):
##   it commands turn rates, not forces. `drive` pitches the nose (forward dips it, so tilted fans and rockets
##   pull the build along), `steer` banks it (roll toward the turn and yaw into it), and a critically damped
##   spring levels the build back toward upright. Each axis chases its rate in proportion to how far the stick
##   is pushed, and pitch stops at `max_tilt`.
## `forward` (this part's -Z) is the build's front. A game sets `drive`, `steer` and `piloted`; `read_input`
## wires them to the move keys and a `tk_rider` standing on the build, for the demo.

@export var drive := 0.0 ## -1..1, forward
@export var steer := 0.0 ## -1..1, +1 turns left
@export var piloted := false ## set by a game, or by read_input while a rider stands on the build
@export var read_input := false ## the move keys, while a `tk_rider` stands on the build
@export var max_pitch_rate := 1.2 ## rad/s at full stick (tuned: TotK's per-axis rates are set at runtime)
@export var max_roll_rate := 1.0 ## rad/s
@export var max_yaw_rate := 1.5 ## rad/s
@export var strength := 6.0 ## 1/s: how hard each axis chases its rate, times how far the stick is pushed
@export var level := 9.0 ## 1/s^2: the spring back toward upright about the pitch axis; damped critically, as TotK's is
@export var level_roll := 64.0 ## 1/s^2: the same about the roll axis, stiffer: with no roll input, an off-centre
## weight (a stick on one fan) would hold the build at a lean, and the lean pushes it sideways (tuned: TotK sets
## its level spring at runtime)
@export var max_tilt := 35.0 ## degrees of nose up or down the stick will pitch to
@export var max_angular_accel := 29.0 ## rad/s^2, TotK's cap

var _was_piloted := false


func tk_tick(dt: float) -> void:
	if read_input:
		piloted = _ridden()
		drive = Input.get_axis(&"move_back", &"move_forward") if piloted else 0.0
		steer = Input.get_axis(&"move_right", &"move_left") if piloted else 0.0
	if piloted != _was_piloted:
		_was_piloted = piloted
		_switch_devices(piloted)
	island.set_meta(&"tk_stick", {frame = Engine.get_physics_frames(), forward = -part.global_basis.z.normalized(),
		drive = drive, steer = steer, piloted = piloted})
	if not piloted or island.get_meta(&"tk_wheels_down", -10) >= Engine.get_physics_frames() - 1:
		return # parked, or on its wheels: they drive and steer it
	_fly(dt)


func _fly(dt: float) -> void:
	var up := Vector3.UP
	var fwd := -part.global_basis.z.normalized()
	var flat := fwd - up * fwd.dot(up)
	if flat.length() < 0.1:
		return # pointing straight up or down: no heading to pitch about
	flat = flat.normalized()
	var right := flat.cross(up) # the pitch axis: level, across the heading
	var w := island.angular_velocity
	# pitch: forward dips the nose, a negative turn about right; no further than max_tilt either way
	var nose := rad_to_deg(asin(clampf(fwd.dot(up), -1.0, 1.0)))
	var pitch_rate := -drive * max_pitch_rate
	if (nose < -max_tilt and pitch_rate < 0.0) or (nose > max_tilt and pitch_rate > 0.0):
		pitch_rate = 0.0
	var a := right * absf(drive) * strength * (pitch_rate - w.dot(right))
	# steer banks: roll toward the turn (left is a negative turn about forward) and yaw into it
	a += flat * absf(steer) * strength * (-steer * max_roll_rate - w.dot(flat))
	a += up * absf(steer) * strength * (steer * max_yaw_rate - w.dot(up))
	# level: a critically damped spring from the build's up to world up, its damping on tilt rates only
	var su := part.global_basis.y.normalized()
	var tilt := su.cross(up)
	if tilt.length() > 1e-4:
		tilt = tilt.normalized() * acos(clampf(su.dot(up), -1.0, 1.0))
	a += right * (tilt.dot(right) * level - w.dot(right) * 2.0 * sqrt(level))
	a += flat * (tilt.dot(flat) * level_roll - w.dot(flat) * 2.0 * sqrt(level_roll))
	island.sleeping = false
	island.angular_velocity += a.limit_length(max_angular_accel) * dt


## TotK's stick switches the build's devices with its seat: on when ridden, off when left.
func _switch_devices(on: bool) -> void:
	for q: RigidBody3D in bonds.get_parts(part):
		for c in q.get_children():
			if c is TkDevice and c != self:
				c.active = on


## TotK's stick is a seat (RidableParam): it takes the move keys only while a CharacterBody3D in the `tk_rider`
## group stands on this build, so walking around a parked car does not drive it. It marks that rider with the
## `tk_seated` meta (this physics frame), so the rider's own controller can leave the keys to the build.
func _ridden() -> bool:
	for r in get_tree().get_nodes_in_group(&"tk_rider"):
		var c := r as CharacterBody3D
		if c and c.is_on_floor():
			for k in c.get_slide_collision_count():
				if c.get_slide_collision(k).get_collider() == island:
					c.set_meta(&"tk_seated", Engine.get_physics_frames())
					return true
	return false
