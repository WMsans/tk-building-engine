class_name FlyWalkController
extends CharacterBody3D
## First-person body: walking, flying and mouse look. Knows nothing about voxels; emits `fell_out` below
## `fall_limit` and lets the owner decide where to put it back.
## Input actions (project InputMap): move_*, jump (up when flying), descend, sprint, toggle_fly, free_mouse.

signal fell_out

@export var fall_limit := -20.0

var active := true ## held still while false (main waits for ground collision before spawning)
var fly := false

@onready var cam: Camera3D = $Camera3D


func _unhandled_input(e: InputEvent) -> void:
	if e is InputEventMouseMotion and Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		rotate_y(-e.relative.x * 0.0025)
		cam.rotation.x = clampf(cam.rotation.x - e.relative.y * 0.0025, -1.5, 1.5)
	elif e is InputEventMouseButton and e.pressed and Input.mouse_mode != Input.MOUSE_MODE_CAPTURED:
		Input.mouse_mode = Input.MOUSE_MODE_CAPTURED
		get_viewport().set_input_as_handled() # the click that grabs the mouse must not dig
	elif e.is_action_pressed(&"free_mouse"):
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
	elif e.is_action_pressed(&"toggle_fly"):
		fly = not fly


func _physics_process(dt: float) -> void:
	if not active:
		return
	var dir := Input.get_vector(&"move_left", &"move_right", &"move_forward", &"move_back")
	var speed := 14.0 if Input.is_action_pressed(&"sprint") else 7.0
	if fly:
		velocity = cam.global_basis * Vector3(dir.x, 0, dir.y) * speed * 2.0
		velocity.y += Input.get_axis(&"descend", &"jump") * speed * 2.0
		# move_and_slide, not a position write: builds ignore the player's push, so only its own sweep stops it
		move_and_slide()
		velocity = Vector3.ZERO
		return
	if get_meta(&"tk_seated", -10) >= Engine.get_physics_frames() - 1:
		dir = Vector2.ZERO # riding a steering stick: the move keys drive the build (jump still gets off)
	var wish := global_basis * Vector3(dir.x, 0, dir.y).limit_length() * speed
	velocity.x = move_toward(velocity.x, wish.x, 60.0 * dt)
	velocity.z = move_toward(velocity.z, wish.z, 60.0 * dt)
	velocity.y -= 24.0 * dt
	if is_on_floor() and Input.is_action_pressed(&"jump"):
		velocity.y = 9.0
	move_and_slide()
	if position.y < fall_limit:
		velocity = Vector3.ZERO
		fell_out.emit()
