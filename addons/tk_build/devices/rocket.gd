class_name Rocket
extends TkDevice
## TotK's rocket (`ExecuteRocketMotion`): for its burn it pushes with an acceleration of its own mass along its
## axis (here -Z). After that it is dead weight.

@export var thrust := 60.0 ## m/s^2 of the rocket's own mass (tuned: TotK sets it at runtime)
@export var burn_time := 2.0

var burned := false
var _burned_for := 0.0


func tk_tick(dt: float) -> void:
	if burned:
		return
	_burned_for += dt
	if _burned_for >= burn_time:
		burned = true
		return
	push_own_mass(-part.global_basis.z.normalized() * thrust)
