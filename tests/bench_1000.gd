# 1000-part build benchmark: a 10x10x10 cube of 1 m crates, every neighbour bonded (2700 bonds), dropped
# from 5 m, then carried and spun by the hand.
#   godot --headless --fixed-fps 60 --path . --script res://tests/bench_1000.gd -- weld     (BondServer: one compound body)
#   godot --headless --fixed-fps 60 --path . --script res://tests/bench_1000.gd -- hubs     (welded, plus four hinged wheels)
#   godot --headless --fixed-fps 60 --path . --script res://tests/bench_1000.gd -- joints   (naive: 1000 bodies + 2700 fixed joints)
extends SceneTree

const N := 10

func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	var mode: String = args[0] if args.size() > 0 else "weld"
	var world := Node3D.new()
	root.add_child(world)
	var floor := StaticBody3D.new()
	var fs := CollisionShape3D.new()
	fs.shape = WorldBoundaryShape3D.new()
	floor.add_child(fs)
	world.add_child(floor)
	var cam := Camera3D.new()
	world.add_child(cam)
	var bonds := BondServer.new()
	world.add_child(bonds)
	var hand := UltraHand.new()
	hand.bonds = bonds
	hand.camera = cam
	hand.cancel_distance = 50.0
	world.add_child(hand)

	var shape := BoxShape3D.new()
	var grid := {}
	for x in N: for y in N: for z in N:
		var b := RigidBody3D.new()
		var cs := CollisionShape3D.new()
		cs.shape = shape
		b.add_child(cs)
		b.position = Vector3(x, y + 5.5, z)
		world.add_child(b)
		grid[Vector3i(x, y, z)] = b
	await physics_frame

	var t0 := Time.get_ticks_usec()
	var made := 0
	var pairs := []
	var wheel_parts: Array[RigidBody3D] = []
	for k: Vector3i in grid:
		for d: Vector3i in [Vector3i(1, 0, 0), Vector3i(0, 1, 0), Vector3i(0, 0, 1)]:
			if not grid.has(k + d):
				continue
			made += 1
			if mode == "joints":
				var j := Generic6DOFJoint3D.new()
				grid[k].add_child(j)
				j.node_a = j.get_path_to(grid[k])
				j.node_b = j.get_path_to(grid[k + d])
			else:
				pairs.append([grid[k], grid[k + d]])
	if mode != "joints":
		made = bonds.bond_all(pairs) # what Autobuild does
	if mode == "hubs": # four hinged wheels off the bottom corners: five islands, four joints
		bonds.max_parts = grid.size() + 4 # the cap counts a whole build, and this one grows to 1004 parts
		var wheel_shape := CylinderShape3D.new() # a cylinder's axis is Y: turned a quarter about X it spins about Z
		wheel_shape.radius = 0.5
		wheel_shape.height = 0.2
		var wheel_script: Script = load("res://tests/hub.gd") # the Wheel device welds now; this measures hinged hubs
		# Four separate bond() calls, each rewelding the whole 1004-part build (~3.2 ms, the glue row in the README):
		# the +12 ms over `weld` is those four reweld passes, not the hinged wheels.
		for c: Vector3i in [Vector3i(0, 0, 0), Vector3i(N - 1, 0, 0), Vector3i(0, 0, N - 1), Vector3i(N - 1, 0, N - 1)]:
			var w := RigidBody3D.new()
			var wcs := CollisionShape3D.new()
			wcs.shape = wheel_shape
			wcs.rotation_degrees = Vector3(90, 0, 0)
			w.add_child(wcs)
			w.add_child(wheel_script.new())
			# beside the corner, clear of the cube in x and 0.1 m off the floor once settled: a wheel that never
			# touches anything measures the joint and the motor, not traction
			w.position = (grid[c] as Node3D).position + Vector3(-1.05 if c.x == 0 else 1.05, 0.1, 0)
			world.add_child(w)
			bonds.bond(w, grid[c])
			wheel_parts.append(w)
		for w: RigidBody3D in wheel_parts: # motored, as the hinged Wheel device drove them
			var j := bonds.get_joint(w)
			j.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, true)
			j.set_param(HingeJoint3D.PARAM_MOTOR_MAX_IMPULSE, 40.0)
			j.set_param(HingeJoint3D.PARAM_MOTOR_TARGET_VELOCITY, 6.0)
		made = bonds.get_bond_count() # the four wheels are bonds too
	print("%s: %d parts, %d bonds, built in %.1f ms" % [mode, grid.size() + wheel_parts.size(), made, (Time.get_ticks_usec() - t0) / 1000.0])
	if mode == "hubs": # printed, never asserted: the reader has to check the islands, joints and rad/s lines below
		print("  %d islands, %d joints" % [bonds.get_island_count(grid[Vector3i(0, 0, 0)]), bonds.get_joint_count()])

	var drop := await measure(240)
	var a: RigidBody3D = grid[Vector3i(0, 0, 0)]
	print("  drop + settle: frame %.2f ms (max %.2f)   max sag %.3f m   cube bottom y=%.2f" % [drop.x, drop.y, sag(grid), a.global_position.y])
	if mode == "hubs": # the joints and motors ran: a still wheel here would mean the hubs were welded instead
		print("  wheels at %.1f rad/s" % wheel_parts[0].angular_velocity.z)

	cam.global_position = Vector3(0.5, 0.5, -5) # facing the cube's front corner column
	cam.look_at(Vector3(0.5, 0.5, 0))
	var grabbed := hand.grab()
	for i in 4:
		hand.rotate_held(Vector3.UP, 1)
	cam.global_position += Vector3(0, 4, 0)
	var carry := await measure(240)
	print("  carry + spin (grabbed=%s): frame %.2f ms (max %.2f)   max sag %.3f m   cube bottom y=%.2f" % [grabbed, carry.x, carry.y, sag(grid), a.global_position.y])
	if mode != "joints": # interactive edits on a 1000-part build: glue one more crate on, then shake it off
		hand.release()
		var extra := RigidBody3D.new()
		var cs := CollisionShape3D.new()
		cs.shape = shape
		extra.add_child(cs)
		world.add_child(extra)
		bonds.max_parts += 1
		var t := Time.get_ticks_usec()
		var ok := bonds.bond(extra, a)
		var t_bond := (Time.get_ticks_usec() - t) / 1000.0
		t = Time.get_ticks_usec()
		var n := bonds.unbond(extra)
		print("  one more bond onto the build: %.1f ms (%s)   unbond it: %.1f ms (%d)" % [t_bond, ok, (Time.get_ticks_usec() - t) / 1000.0, n])
	quit()


## Wall time per frame. Run with --fixed-fps 60 so the engine never waits: a frame then costs exactly its
## physics step + scripts + the BondServer's visual sync (Performance's physics monitor only refreshes once a second).
func measure(frames: int) -> Vector2:
	var total := 0.0
	var worst := 0.0
	await physics_frame
	var last := Time.get_ticks_usec()
	for i in frames:
		await physics_frame
		var now := Time.get_ticks_usec()
		var t := (now - last) / 1000.0
		last = now
		total += t
		worst = maxf(worst, t)
		if OS.has_environment("BENCH_TRACE") and (i < 6 or i % 40 == 0):
			print("    frame %d: %.2f ms" % [i, t])
	return Vector2(total / frames, worst)


## Largest deviation of a neighbour distance from 1 m: how far the "rigid" build bends.
func sag(grid: Dictionary) -> float:
	var worst := 0.0
	for k: Vector3i in grid:
		for d: Vector3i in [Vector3i(1, 0, 0), Vector3i(0, 1, 0), Vector3i(0, 0, 1)]:
			if grid.has(k + d):
				worst = maxf(worst, absf((grid[k] as Node3D).global_position.distance_to((grid[k + d] as Node3D).global_position) - 1.0))
	return worst
