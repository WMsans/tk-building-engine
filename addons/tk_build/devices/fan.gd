class_name Fan
extends TkDevice
## TotK's fan (`ExecuteWindGeneratorApplyImpulse`, decompiled from v1.2.1; our code). Thrust is an acceleration
## of the fan's own mass along its axis (here -Z), fading to nothing as the fan nears `max_speed` along that
## axis; air drag across the axis grows with the square of that sideways speed. On a piloted build the push
## moves 90% of the way toward the build's mass centre (at most 2.5 m), as TotK's does, so a flown build is
## steered by its stick rather than tumbled by an off-centre fan.
## Not ported: TotK also cuts thrust for airflow blocked by the fan's own build, and pins a lone powered fan
## lying on the ground with a ground damper.

@export var thrust := 16.0 ## m/s^2 of the fan's own mass at a standstill (tuned: TotK sets it at runtime)
@export var max_speed := 12.0 ## m/s along the axis at which the thrust is gone (tuned)
@export var pilot_pull := 0.9 ## how far toward the mass centre a piloted build's fan pushes (TotK: 0.9)
@export var drag := 0.5 ## sideways drag per (m/s)^2, capped at 100 m/s^2 (TotK's values)


func tk_tick(_dt: float) -> void:
	var axis := -part.global_basis.z.normalized()
	var state := PhysicsServer3D.body_get_direct_state(island.get_rid())
	var at := part.global_position
	var v := state.get_velocity_at_local_position(at - island.global_position)
	var along := v.dot(axis)
	var side := v - axis * along
	var accel := axis * thrust * (1.0 - clampf(along / max_speed, 0.0, 1.0)) - (side * side.length() * drag).limit_length(100.0)
	if accel.length_squared() < 1e-8:
		return # no power, no wind: TotK's fan returns here too, and a still build may sleep
	if is_piloted():
		at += ((island.global_position + state.center_of_mass) - at).limit_length(2.5) * pilot_pull
	island.sleeping = false
	island.apply_force(accel * part.mass, at - island.global_position)
