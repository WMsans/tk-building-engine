class_name Wheel
extends TkDevice
## A wheel built the way TotK's `ExecuteFastWheelMotion` drives its Zonai wheel (decompiled from v1.2.1; our
## code). The part is welded into its build like any other part. Each tick a ray down from the wheel's centre
## finds the ground, and while it touches, three forces stand in for TotK's three ground constraints:
## - drive (`LinearMotor`): toward the target speed along the wheel's OWN rolling direction, ground normal x
##   axle. Every wheel rolls its own way, as in TotK: a wheel glued on backwards drives backwards. The demo
##   mesh's cowl marks the front;
## - grip (`SideGrip`): damps sideways slip at 22/s per kg of load, as the game does;
## - suspension (`SliderSus`): a spring-damper that holds the build up, scaled by its mass.
## TotK steers by turning each wheel's constraint frame, not the build: wheels ahead of the build's mass
## centre turn toward the steer, wheels behind it turn away, less so near the centre, and outer wheels run
## faster than inner ones. Drive and grip push at the axle (TotK's motor sits on the wheel's mount), capped
## by `friction` x load.
##
## Throttle: with no SteeringStick on the build, a switched-on wheel runs at `speed`, as TotK's does with no
## controller. A stick's throttle runs it from `speed` up to `max_speed`, or backwards. Off, TotK switches the
## three constraints off and the non-rolling puck skids to a stop; here the drive brakes to 0 to the same end.

@export var speed := 7.0 ## m/s a switched-on wheel cruises at, and a stick's lightest throttle
@export var max_speed := 12.0 ## m/s at full stick
@export var max_steer := 30.0 ## degrees a wheel's frame turns at full steer
@export var steer_full_at := 1.0 ## m ahead of or behind the mass centre where a wheel gets the full angle
@export var differential := 0.3 ## at full steer, outer wheels run (1 + this x m off the centre line) x faster
@export var radius := 0.5 ## of the wheel's own collision cylinder
@export var travel := 0.3 ## suspension travel beyond `radius`: the ray reaches radius + travel
@export var stiffness := 40.0 ## spring, per unit of build mass (1/s^2): four wheels sag ~6 cm, two ~12 cm
@export var damping := 5.0 ## spring damper, per unit of build mass (1/s)
@export var drive_response := 3.0 ## 1/s: how hard the drive chases its target speed, per kg it carries
@export var max_accel := 4.0 ## m/s^2 the drive may give the load it carries: TotK's motor force is capped too
@export var grip := 22.0 ## 1/s: sideways slip damping per kg it carries (TotK's SideGrip value)
@export var friction := 1.0 ## drive + grip never exceed this x the load on the wheel

var _ray := PhysicsRayQueryParameters3D.new()
@onready var _mesh: Node3D = get_parent().get_node_or_null(^"Mesh")


func _physics_process(dt: float) -> void:
	super(dt) # resolves `island`; tk_tick is unused, the wheel works on and off
	if island:
		_roll(dt)


func _roll(dt: float) -> void:
	var g := float(ProjectSettings.get_setting("physics/3d/default_gravity", 9.8)) * island.gravity_scale
	var axle := part.global_basis.z.normalized()
	var down := (Vector3.DOWN - axle * Vector3.DOWN.dot(axle))
	if down.length() < 0.3:
		return # lying flat: a wheel on its face is not a wheel
	down = down.normalized()
	var reach := radius + travel
	var from := part.global_position
	_ray.from = from
	_ray.to = from + down * reach
	_ray.exclude = [island.get_rid()]
	_ray.collision_mask = island.collision_mask
	var hit := part.get_world_3d().direct_space_state.intersect_ray(_ray)
	if hit.is_empty():
		return
	var p: Vector3 = hit.position
	var n: Vector3 = hit.normal
	var state := PhysicsServer3D.body_get_direct_state(island.get_rid())
	var v := state.get_velocity_at_local_position(p - island.global_position)
	var ground := hit.collider as RigidBody3D
	if ground:
		v -= ground.linear_velocity + ground.angular_velocity.cross(p - ground.global_position)

	var compress := reach - from.distance_to(p)
	var spring := island.mass * (stiffness * compress - damping * v.dot(-down))
	if spring <= 0.0:
		return
	var load_kg := spring / g
	island.set_meta(&"tk_wheels_down", Engine.get_physics_frames()) # the stick leaves steering to the wheels

	# the wheel's own rolling direction (TotK: contact normal x the mount's axle)
	var roll := n.cross(axle).normalized()
	var target := 0.0
	var stick: Dictionary = island.get_meta(&"tk_stick", {})
	if stick.get("frame", -10) >= Engine.get_physics_frames() - 1:
		var throttle: float = stick.drive
		var steer: float = stick.steer
		if active and throttle != 0.0:
			target = signf(throttle) * lerpf(speed, max_speed, absf(throttle))
		if steer != 0.0:
			# the stick says which way is front; the mass centre says which wheels are ahead of it
			var fwd: Vector3 = stick.forward
			var off := p - (island.global_position + state.center_of_mass)
			# +steer is left: front wheels' frames turn left about the ground normal, rear wheels' right
			roll = roll.rotated(n, deg_to_rad(max_steer) * steer * clampf(off.dot(fwd) / steer_full_at, -1.0, 1.0))
			# and the outer side, the right on a left turn, runs faster
			var right := fwd.cross(n).normalized()
			target *= 1.0 + differential * absf(steer) * clampf(off.dot(right) * signf(steer), -1.0, 1.0)
	elif active:
		target = speed
	var side := n.cross(roll)
	var push := clampf((target - v.dot(roll)) * drive_response, -max_accel, max_accel) * load_kg
	var f := (roll * push - side * v.dot(side) * load_kg * grip).limit_length(friction * spring)

	island.sleeping = false
	island.apply_force(-down * spring, p - island.global_position)
	island.apply_force(f, from - island.global_position)
	if _mesh:
		_mesh.rotate_object_local(Vector3.UP, -v.dot(roll) / radius * dt)
