class_name Rocket
extends TkDevice
## TotK's rocket (`ExecuteRocketMotion`) minus the burnout: while `active` it pushes with an acceleration of its
## own mass along its axis (here -Z), for as long as it is switched on.

@export var thrust := 60.0 ## m/s^2 of the rocket's own mass (tuned: TotK sets it at runtime)


func tk_tick(_dt: float) -> void:
	push_own_mass(-part.global_basis.z.normalized() * thrust)
