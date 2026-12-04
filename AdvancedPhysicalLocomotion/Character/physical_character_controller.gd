class_name APLPhysicalCharacter
extends Node3D

## Physical UAL character controller.
## The UAL AnimationPlayer supplies reference poses; real RigidBody3D segments
## and PD joint torques produce the rendered pose and perform contacts.

const MODEL_PATH := "res://Animation/Universal Animation Library[Standard]/UAL1_Standard.glb"
const UAL2_MODEL_PATH := "res://Animation/Universal Animation Library 2[Standard]/UAL2_Standard.glb"
const BALANCE_SCRIPT := preload("res://AdvancedPhysicalLocomotion/Balance/balance_controller.gd")
const STEP_SCRIPT := preload("res://AdvancedPhysicalLocomotion/Locomotion/footstep_planner.gd")
const SURFACE_SCRIPT := preload("res://AdvancedPhysicalLocomotion/Environment/surface_detector.gd")
const ARM_IK_SCRIPT := preload("res://AdvancedPhysicalLocomotion/IK/arm_ik.gd")
const GRIP_SCRIPT := preload("res://AdvancedPhysicalLocomotion/Climbing/grip_manager.gd")

@export var physics_settings: APLPhysicsSettings
@export var locomotion_settings: APLLocomotionSettings

var model: Node
var skeleton: Skeleton3D
var animation_player: AnimationPlayer
var physical_skeleton: APLPhysicalSkeleton
var muscles: APLMuscleController
var joints: APLJointController

var locomotion_state := "idle"
var fallen := false
var ragdoll_active := false
var reference_animation := "Idle"
var vertical_velocity := 0.0
var planar_velocity := Vector3.ZERO

var _desired_bases: Dictionary = {}
var _fallback_settings := false
var _floor_ray: RayCast3D
var _front_ray: RayCast3D
var _recovery_timer := 0.0
var _balance
var _step_planner
var _grip_manager
var _left_floor_ray: RayCast3D
var _right_floor_ray: RayCast3D
var _left_ground_lock := Vector3.ZERO
var _right_ground_lock := Vector3.ZERO
var _left_lock_active := false
var _right_lock_active := false
var _start_position := Vector3.ZERO
var _test_elapsed := 0.0
var _move_test := false
var _test_reported := false
var _test_start_com := Vector3.ZERO
var _test_peak_speed := 0.0
var _push_test := false
var _push_test_done := false
var _push_test_elapsed := 0.0
var _home_com := Vector3.ZERO
var _crouch_test := false
var _crouch_test_done := false
var _crouch_test_elapsed := 0.0
var _spawn_guard := 2.0
var _prev_com := Vector3.ZERO
var _com_velocity := Vector3.ZERO
var _step_state := {"active": false, "side": &"", "target": Vector3.ZERO,
	"elapsed": 0.0, "duration": 0.34}
var _step_cooldown := 0.0
var _corrective_steps := 0
var _last_balance_margin := 0.0
var _balance_test := false
var _balance_test_elapsed := 0.0
var _balance_test_done := false
var _balance_test_reported := false


func _ready() -> void:
	_setup_input()
	_move_test = OS.get_cmdline_args().has("--apl-move-test") or OS.get_cmdline_user_args().has("--apl-move-test")
	_push_test = OS.get_cmdline_args().has("--apl-push-test") or OS.get_cmdline_user_args().has("--apl-push-test")
	_crouch_test = OS.get_cmdline_args().has("--apl-crouch-test") or OS.get_cmdline_user_args().has("--apl-crouch-test")
	_balance_test = OS.get_cmdline_args().has("--apl-balance-test") or OS.get_cmdline_user_args().has("--apl-balance-test")
	_start_position = global_position
	if _move_test:
		print("[APL move-test] started")
	physics_settings = physics_settings if physics_settings != null else load("res://AdvancedPhysicalLocomotion/Configuration/physics_settings.tres")
	locomotion_settings = locomotion_settings if locomotion_settings != null else load("res://AdvancedPhysicalLocomotion/Configuration/locomotion_settings.tres")
	if physics_settings == null:
		physics_settings = APLPhysicsSettings.new()
	if locomotion_settings == null:
		locomotion_settings = APLLocomotionSettings.new()

	var packed := load(MODEL_PATH) as PackedScene
	if packed == null:
		push_error("[APL] UAL1 model could not be loaded")
		return
	model = packed.instantiate()
	add_child(model)
	skeleton = _find_skeleton(model)
	animation_player = _find_animation_player(model)
	_load_ual2_animation_library()
	if skeleton == null:
		push_error("[APL] UAL1 Skeleton3D not found")
		return

	_floor_ray = RayCast3D.new()
	_floor_ray.name = "FloorRay"
	_floor_ray.target_position = Vector3(0.0, -1.5, 0.0)
	_floor_ray.collide_with_areas = false
	add_child(_floor_ray)
	_front_ray = RayCast3D.new()
	_front_ray.name = "FrontRay"
	_front_ray.target_position = Vector3(0.0, 0.0, -1.2)
	_front_ray.collide_with_areas = false
	add_child(_front_ray)

	_left_floor_ray = RayCast3D.new()
	_left_floor_ray.name = "LeftFloorRay"
	_left_floor_ray.target_position = Vector3(0.0, -1.25, 0.0)
	_left_floor_ray.collide_with_areas = false
	add_child(_left_floor_ray)
	_right_floor_ray = RayCast3D.new()
	_right_floor_ray.name = "RightFloorRay"
	_right_floor_ray.target_position = Vector3(0.0, -1.25, 0.0)
	_right_floor_ray.collide_with_areas = false
	add_child(_right_floor_ray)

	physical_skeleton = APLPhysicalSkeleton.new()
	physical_skeleton.name = "PhysicalSkeleton"
	add_child(physical_skeleton)
	physical_skeleton.build(skeleton, physics_settings, global_transform)

	muscles = APLMuscleController.new()
	muscles.setup(physics_settings)
	joints = APLJointController.new()
	joints.setup(physical_skeleton, muscles)
	_balance = BALANCE_SCRIPT.new()
	_step_planner = STEP_SCRIPT.new()
	_grip_manager = GRIP_SCRIPT.new()
	_home_com = _center_of_mass()

	_animation("Idle")
	_play_animation("Idle")
	print("[APL] ready: 16 physical segments, 15 PD joints, UAL1 animations")


func _setup_input() -> void:
	for action in ["move_forward", "move_backward", "move_left", "move_right",
			"move_sprint", "jump", "crouch", "recover"]:
		if not InputMap.has_action(action):
			InputMap.add_action(action)
	var keycodes := {
		"move_forward": KEY_W,
		"move_backward": KEY_S,
		"move_left": KEY_A,
		"move_right": KEY_D,
		"move_sprint": KEY_SHIFT,
		"jump": KEY_SPACE,
		"crouch": KEY_CTRL,
		"recover": KEY_R,
	}
	for action in keycodes:
		if InputMap.action_get_events(action).is_empty():
			var event := InputEventKey.new()
			event.physical_keycode = keycodes[action]
			InputMap.action_add_event(action, event)

	var azerty_events := {
		"move_forward": KEY_Z,
		"move_backward": KEY_S,
		"move_left": KEY_Q,
		"move_right": KEY_D,
	}
	for action in azerty_events:
		var event := InputEventKey.new()
		event.physical_keycode = azerty_events[action]
		InputMap.action_add_event(action, event)


func _process(delta: float) -> void:
	if skeleton == null:
		return
	_update_reference_pose(delta)


func _physics_process(delta: float) -> void:
	if physical_skeleton == null or not physical_skeleton.is_built():
		return
	Engine.physics_ticks_per_second = physics_settings.physics_ticks_per_second

	if _push_test:
		_push_test_elapsed += delta
		if _push_test_elapsed >= 1.0 and not _push_test_done:
			_push_test_done = true
			apply_push(Vector3.RIGHT, 4.2)
		if _push_test_elapsed >= 2.5:
			print("[APL push-test] fallen=%s ragdoll=%s state=%s com=(%.3f, %.3f, %.3f)" % [
				str(fallen), str(ragdoll_active), locomotion_state,
				_center_of_mass().x, _center_of_mass().y, _center_of_mass().z
			])
			get_tree().quit()

	if _crouch_test:
		_crouch_test_elapsed += delta
		if _crouch_test_elapsed >= 1.0 and not _crouch_test_done:
			_crouch_test_done = true
			_toggle_crouch()
		if _crouch_test_elapsed >= 2.5:
			var pelvis := physical_skeleton.get_pelvis()
			print("[APL crouch-test] state=%s fallen=%s ragdoll=%s pelvis_y=%.3f tilt=%.3f com=(%.3f, %.3f, %.3f)" % [
				locomotion_state, str(fallen), str(ragdoll_active),
				pelvis.global_position.y - global_position.y if pelvis != null else -1.0,
				pelvis.global_transform.basis.y.dot(Vector3.UP) if pelvis != null else -1.0,
				_center_of_mass().x, _center_of_mass().y, _center_of_mass().z
			])
			get_tree().quit()

	if _balance_test:
		_balance_test_elapsed += delta
		if _balance_test_elapsed >= 1.0 and not _balance_test_done:
			_balance_test_done = true
			apply_velocity_kick(Vector3.RIGHT, 3.5)
		if _balance_test_elapsed >= 3.5 and not _balance_test_reported:
			_balance_test_reported = true
			print("[APL balance-test] fallen=%s ragdoll=%s corrective_steps=%d margin=%.3f state=%s" % [
				str(fallen), str(ragdoll_active), _corrective_steps,
				_last_balance_margin, locomotion_state
			])
			get_tree().quit()

	if _move_test:
		_test_elapsed += delta
		if _test_elapsed <= delta:
			_test_start_com = _center_of_mass()
		Input.action_press("move_forward")
		Input.action_press("move_sprint")
		if _test_elapsed > 3.0:
			Input.action_release("move_forward")
			Input.action_release("move_sprint")
		if _test_elapsed > 4.0 and not _test_reported:
			_test_reported = true
			var com := _center_of_mass()
			print("[APL move-test] traveled=%.3f m peak=%.3f m/s stop=%.3f m/s com=(%.3f, %.3f, %.3f)" % [
				_test_start_com.distance_to(com), _test_peak_speed, planar_velocity.length(), com.x, com.y, com.z
			])
			get_tree().quit()

	var input_dir := Vector3(
		Input.get_action_strength("move_right") - Input.get_action_strength("move_left"),
		0.0,
		Input.get_action_strength("move_backward") - Input.get_action_strength("move_forward")
	)
	var wasd_speed := locomotion_settings.walk_speed
	if Input.is_action_pressed("move_sprint"):
		wasd_speed = locomotion_settings.sprint_speed
	elif input_dir.length() > 0.25:
		wasd_speed = locomotion_settings.run_speed

	planar_velocity = planar_velocity.move_toward(input_dir.normalized() * wasd_speed,
		locomotion_settings.acceleration * delta)
	if input_dir.length() <= 0.05:
		planar_velocity = planar_velocity.move_toward(Vector3.ZERO,
			locomotion_settings.deceleration * delta)
	_test_peak_speed = maxf(_test_peak_speed, planar_velocity.length())

	var pelvis := physical_skeleton.get_pelvis()
	if Input.is_action_just_pressed("jump") and not fallen:
		if locomotion_state == "crouch" or locomotion_state == "crawl":
			_try_stand_up()
		elif _floor_ray.is_colliding():
			pelvis.queue_virtual_force(Vector3.UP * locomotion_settings.jump_impulse_velocity * pelvis.mass)
	if Input.is_action_just_pressed("crouch") and locomotion_settings.crouch_pelvis_height > 0.0:
		_toggle_crouch()
	if Input.is_action_just_pressed("recover"):
		recovery_request()

	_apply_locomotion_references(delta)
	_apply_support_and_balance(delta)
	joints.step_pd_torques(_desired_bases, {}, delta)

	_update_locomotion_state(input_dir)
	_spawn_guard = maxf(_spawn_guard - delta, 0.0)
	if _spawn_guard <= 0.0:
		_check_fall_recovery(delta)


func _update_reference_pose(delta: float) -> void:
	_desired_bases.clear()
	if animation_player == null or skeleton == null:
		return
	for i in skeleton.get_bone_count():
		var world_pose := skeleton.global_transform * skeleton.get_bone_global_pose(i)
		_desired_bases[i] = world_pose.basis


func _apply_locomotion_references(delta: float) -> void:
	var pelvis := physical_skeleton.get_pelvis()
	if pelvis == null:
		return
	var speed := planar_velocity.length()
	if not fallen:
		var velocity_error := planar_velocity - Vector3(pelvis.linear_velocity.x, 0.0, pelvis.linear_velocity.z)
		pelvis.queue_virtual_force(velocity_error * physics_settings.total_body_mass * 8.0)
		if planar_velocity.length() < 0.05:
			var home_error := Vector3(_home_com.x - _center_of_mass().x, 0.0,
				_home_com.z - _center_of_mass().z)
			pelvis.queue_virtual_force(home_error * physics_settings.total_body_mass * 10.0)
		var facing := Vector3.BACK
		if planar_velocity.length_squared() > 0.01:
			facing = planar_velocity.normalized()
			var target_yaw := atan2(-facing.x, -facing.z)
			var delta_yaw := wrapf(target_yaw - rotation.y, -PI, PI)
			pelvis.queue_muscle_torque(Vector3.UP * clampf(delta_yaw * 420.0, -260.0, 260.0))
			rotation.y = wrapf(rotation.y + delta_yaw * minf(delta * 6.0, 1.0), -PI, PI)

	_front_ray.global_position = pelvis.global_position + Vector3(0.0, 0.5, 0.0)
	_front_ray.target_position = global_transform.basis * Vector3(0.0, 0.0, -locomotion_settings.wall_detect_distance)
	if _front_ray.is_colliding() and speed >= locomotion_settings.wall_run_min_speed:
		locomotion_state = "wall_run"
		pelvis.queue_virtual_force(Vector3.UP * 125.0)
		_play_animation("Sprint")
	elif _front_ray.is_colliding() and speed >= locomotion_settings.walk_speed:
		locomotion_state = "climb"
		var wall_point: Vector3 = _front_ray.get_collision_point()
		var hand_l := physical_skeleton.get_segment(&"hand_l")
		var hand_r := physical_skeleton.get_segment(&"hand_r")
		var surface := SURFACE_SCRIPT.analyze(get_world_3d(), pelvis.global_position,
			Vector3.BACK.rotated(Vector3.UP, rotation.y), pelvis.get_rid(),
			locomotion_settings.wall_detect_distance)
		if surface["hit"] and String(surface["kind"]) == "wall":
			var wall_normal: Vector3 = surface["normal"]
			_grip_manager.set_grip(&"hand_l", wall_point + Vector3(-0.11, 0.22, 0.03), wall_normal)
			_grip_manager.set_grip(&"hand_r", wall_point + Vector3(0.11, 0.22, 0.03), wall_normal)
		if hand_l != null:
			var shoulder_l := physical_skeleton.get_segment(&"upperarm_l")
			var elbow_l := physical_skeleton.get_segment(&"lowerarm_l")
			if shoulder_l != null and elbow_l != null:
				var ik_l: Dictionary = ARM_IK_SCRIPT.solve_two_bone(
					shoulder_l.global_position, elbow_l.global_position,
					hand_l.global_position, wall_point + Vector3(-0.11, 0.22, 0.03),
					0.274, 0.273)
				hand_l.queue_virtual_force((ik_l["hand"] - hand_l.global_position) * 360.0
					+ Vector3.UP * 210.0)
		if hand_r != null:
			var shoulder_r := physical_skeleton.get_segment(&"upperarm_r")
			var elbow_r := physical_skeleton.get_segment(&"lowerarm_r")
			if shoulder_r != null and elbow_r != null:
				var ik_r: Dictionary = ARM_IK_SCRIPT.solve_two_bone(
					shoulder_r.global_position, elbow_r.global_position,
					hand_r.global_position, wall_point + Vector3(0.11, 0.22, 0.03),
					0.274, 0.273)
				hand_r.queue_virtual_force((ik_r["hand"] - hand_r.global_position) * 360.0
					+ Vector3.UP * 210.0)
		pelvis.queue_virtual_force(Vector3.UP * 260.0)
		_play_animation("ClimbUp_1m")

	if absf(speed) > 0.1:
		var desired_clip := "Walk"
		if speed > locomotion_settings.run_speed * 0.95:
			desired_clip = "Jog_Fwd"
		if speed > locomotion_settings.sprint_speed * 0.95:
			desired_clip = "Sprint"
		if locomotion_state == "crouch":
			desired_clip = "Crouch_Fwd"
		if locomotion_state == "crawl":
			desired_clip = "Roll"
		_play_animation(desired_clip)
	else:
		if locomotion_state == "crouch":
			_play_animation("Crouch_Idle")
		elif locomotion_state == "crawl":
			_play_animation("Slide")
		else:
			_play_animation("Idle")


func _apply_support_and_balance(delta: float) -> void:
	var left_foot := physical_skeleton.get_segment(&"foot_l")
	var right_foot := physical_skeleton.get_segment(&"foot_r")
	var pelvis := physical_skeleton.get_pelvis()
	if pelvis == null:
		return

	_update_foot_locks(left_foot, right_foot)

	var com := _center_of_mass()
	if delta > 0.0:
		var instant := (com - _prev_com) / delta
		_com_velocity = _com_velocity.lerp(Vector3(instant.x, 0.0, instant.z), 0.4)
	_prev_com = com
	var balance: Dictionary = BALANCE_SCRIPT.analyze(com, _com_velocity, left_foot,
		right_foot, physics_settings, _facing())
	_last_balance_margin = float(balance["margin"])
	var correction: Vector3 = balance["correction"]
	pelvis.queue_virtual_force(Vector3(correction.x * 900.0, 0.0, correction.z * 900.0))

	_step_cooldown = maxf(_step_cooldown - delta, 0.0)
	_update_corrective_step(balance)
	_apply_step_forces(delta)

	var pelvis_upright := APLPDController.compute_joint_torque(
		pelvis.global_transform.basis,
		Basis.IDENTITY,
		pelvis.angular_velocity,
		Vector3.ZERO,
		pelvis.mass,
		1200.0,
		160.0,
		800.0,
		delta
	)
	pelvis.queue_muscle_torque(pelvis_upright["torque"])
	var chest := physical_skeleton.get_segment(&"chest")
	if chest != null:
		var chest_upright := APLPDController.compute_joint_torque(
			chest.global_transform.basis,
			Basis.IDENTITY,
			chest.angular_velocity,
			pelvis.angular_velocity,
			chest.mass,
			900.0,
			120.0,
			600.0,
			delta
		)
		chest.queue_muscle_torque(chest_upright["torque"])

	var foot_support_force := physics_settings.max_leg_support_force
	if left_foot != null and left_foot.has_ground_contact:
		var target := left_foot.global_position + Vector3(0.0, 0.025, 0.0)
		left_foot.queue_virtual_force(Vector3.UP * foot_support_force * 0.12)
	if right_foot != null and right_foot.has_ground_contact:
		right_foot.queue_virtual_force(Vector3.UP * foot_support_force * 0.12)

	var desired_pelvis_height := locomotion_settings.stand_pelvis_height
	if locomotion_state == "crouch":
		desired_pelvis_height = locomotion_settings.crouch_pelvis_height
	elif locomotion_state == "crawl":
		desired_pelvis_height = locomotion_settings.crawl_pelvis_height
	var height_error := desired_pelvis_height - (pelvis.global_position.y - global_position.y)
	pelvis.queue_virtual_force(Vector3.UP * clampf(height_error * physics_settings.leg_support_kp,
		-physics_settings.max_leg_support_force * 0.35,
		physics_settings.max_leg_support_force * 0.35))

	_apply_grip_forces(delta)


func _update_foot_locks(left_foot: APLBodySegment, right_foot: APLBodySegment) -> void:
	var left_origin := skeleton.global_transform * skeleton.get_bone_global_pose(
		skeleton.find_bone(&"foot_l")).origin
	var right_origin := skeleton.global_transform * skeleton.get_bone_global_pose(
		skeleton.find_bone(&"foot_r")).origin
	_left_floor_ray.global_position = left_origin + Vector3(0.0, 0.55, 0.0)
	_right_floor_ray.global_position = right_origin + Vector3(0.0, 0.55, 0.0)

	var stepping := bool(_step_state["active"]) and physical_skeleton != null \
		and physical_skeleton.get_segment(_step_state["side"]) != null
	var stepping_side: StringName = _step_state["side"] if stepping else &""
	if stepping_side != &"foot_l":
		_update_one_foot_lock(left_foot, _left_floor_ray, _left_ground_lock,
			_left_lock_active)
	if stepping_side != &"foot_r":
		_update_one_foot_lock(right_foot, _right_floor_ray, _right_ground_lock,
			_right_lock_active)


func _update_one_foot_lock(foot: APLBodySegment, ray: RayCast3D,
		lock_position: Vector3, lock_active: bool) -> void:
	if foot == null:
		return
	if ray.is_colliding():
		var point: Vector3 = ray.get_collision_point()
		if not lock_active and absf(point.y - foot.global_position.y) < 0.20:
			if foot == physical_skeleton.get_segment(&"foot_l"):
				_left_ground_lock = point
				_left_lock_active = true
			else:
				_right_ground_lock = point
				_right_lock_active = true
			lock_active = true
		if lock_active:
			lock_position = _left_ground_lock if foot == physical_skeleton.get_segment(&"foot_l") else _right_ground_lock
			var position_error := lock_position - foot.global_position
			var velocity_error := foot.linear_velocity
			var lock_force := position_error * 900.0 - velocity_error * 180.0
			foot.queue_virtual_force(lock_force)

	if not ray.is_colliding():
		if foot == physical_skeleton.get_segment(&"foot_l"):
			_left_lock_active = false
		else:
			_right_lock_active = false


func _facing() -> Vector3:
	if planar_velocity.length_squared() > 0.04:
		return Vector3(planar_velocity.x, 0.0, planar_velocity.z).normalized()
	var forward := -global_transform.basis.z
	forward.y = 0.0
	return forward.normalized() if forward.length_squared() > 0.0001 else Vector3.BACK


## Requests a corrective step when the capture point leaves the support
## region and no step is already in flight. During fast locomotion the
## reference gait already repositions the supports, so stepping is limited
## to sub-run speeds and grounded states.
func _update_corrective_step(balance: Dictionary) -> void:
	if _step_state["active"] or not bool(balance["needs_step"]):
		return
	if fallen or ragdoll_active:
		return
	if locomotion_state == "climb" or locomotion_state == "wall_run":
		return
	var speed := planar_velocity.length()
	if speed >= locomotion_settings.run_speed:
		return
	var margin := float(balance["margin"])
	var threshold := physics_settings.support_margin
	if speed >= 0.5:
		threshold *= 2.5
	if margin < threshold:
		return
	if _step_cooldown > 0.0 or _spawn_guard > 0.0:
		return
	_start_corrective_step(balance)


func _start_corrective_step(balance: Dictionary) -> void:
	var side: StringName = balance["step_side"]
	if side == &"":
		return
	var foot := physical_skeleton.get_segment(side)
	if foot == null:
		return
	var capture: Vector3 = balance["capture_point"]
	var capture_ground := Vector3(capture.x, foot.global_position.y, capture.z)
	var target := STEP_SCRIPT.plan_step_target(side, foot.global_position,
		capture_ground, _facing(), planar_velocity.length(), locomotion_settings)

	var query := PhysicsRayQueryParameters3D.create(
		target + Vector3(0.0, 0.5, 0.0), target + Vector3(0.0, -1.2, 0.0))
	var excluded: Array[RID] = []
	for segment_name in physical_skeleton.segments:
		excluded.append((physical_skeleton.segments[segment_name] as APLBodySegment).get_rid())
	query.exclude = excluded
	var hit := get_world_3d().direct_space_state.intersect_ray(query)
	if hit.is_empty():
		return
	target.y = hit.position.y

	_step_state = {"active": true, "side": side, "target": target,
		"elapsed": 0.0, "duration": locomotion_settings.step_duration}
	_corrective_steps += 1
	_step_cooldown = locomotion_settings.step_duration + 0.12
	if side == &"foot_l":
		_left_lock_active = false
	else:
		_right_lock_active = false


## Drives the stepping foot along an arc: horizontal spring-damper toward the
## planned target plus a sinusoidal lift. The foot lock stays released until
## the step completes, then the standard ground lock re-engages on contact.
func _apply_step_forces(delta: float) -> void:
	if not bool(_step_state["active"]):
		return
	var side: StringName = _step_state["side"]
	var foot := physical_skeleton.get_segment(side)
	if foot == null:
		_step_state["active"] = false
		return
	_step_state["elapsed"] = float(_step_state["elapsed"]) + delta
	var progress := clampf(float(_step_state["elapsed"])
		/ maxf(float(_step_state["duration"]), 0.05), 0.0, 1.0)
	var lift := sin(progress * PI) * locomotion_settings.step_height
	var target: Vector3 = _step_state["target"]
	var desired := target + Vector3(0.0, lift + 0.04, 0.0)
	var force := APLPDController.compute_linear_force(
		foot.global_position, desired, foot.linear_velocity, Vector3.ZERO,
		2600.0, 320.0, physics_settings.max_leg_support_force * 0.5)
	foot.queue_virtual_force(force)
	if side == &"foot_l":
		_left_lock_active = false
	else:
		_right_lock_active = false
	if progress >= 1.0:
		_step_state["active"] = false


## Applies (or clears) the active hand grips as real constraint forces.
func _apply_grip_forces(delta: float) -> void:
	if locomotion_state != "climb":
		if _grip_manager.has_any_grip():
			_grip_manager.clear_all()
		return
	for hand_name in [&"hand_l", &"hand_r"]:
		var hand := physical_skeleton.get_segment(hand_name)
		if hand == null:
			continue
		var res: Dictionary = _grip_manager.update(hand_name, hand,
			locomotion_settings, delta)
		if bool(res["active"]):
			hand.queue_virtual_force(res["force"])


func _center_of_mass() -> Vector3:
	var com := Vector3.ZERO
	var mass := 0.0
	for segment_name in physical_skeleton.segments:
		var segment := physical_skeleton.segments[segment_name] as APLBodySegment
		com += segment.global_position * segment.mass
		mass += segment.mass
	return com / maxf(mass, 0.001)


func _check_fall_recovery(delta: float) -> void:
	var pelvis := physical_skeleton.get_pelvis()
	if pelvis == null:
		return
	var com := _center_of_mass()
	var left_foot := physical_skeleton.get_segment(&"foot_l")
	var right_foot := physical_skeleton.get_segment(&"foot_r")
	var support_count := int(left_foot != null and left_foot.has_ground_contact) + int(right_foot != null and right_foot.has_ground_contact)
	var com_height := com.y - global_position.y
	var pelvis_y_axis: Vector3 = pelvis.global_transform.basis.y
	var should_fall := com_height < 0.05 \
		or pelvis_y_axis.dot(Vector3.UP) < -0.75
	if should_fall and not ragdoll_active:
		print("[APL balance] fall com_height=%.3f tilt=%.3f" % [com_height,
			pelvis_y_axis.dot(Vector3.UP)])
		ragdoll_active = true
		fallen = true
		muscles.set_fallen_mode(true, 0.0)
		_play_animation("Death01")
		_recovery_timer = physics_settings.fall_recovery_delay
	elif ragdoll_active:
		_recovery_timer -= delta
		if _recovery_timer <= 0.0:
			recovery_request()


func recovery_request() -> void:
	if not fallen and not ragdoll_active:
		return
	muscles.set_fallen_mode(true, 0.5)
	_play_animation("LayToIdle")
	await get_tree().create_timer(locomotion_settings.leg_reach * 0.5 + 0.8).timeout
	if physical_skeleton == null:
		return
	var spawn := global_transform
	physical_skeleton.snap_to_bone_world_transforms(_reference_bone_world_transforms())
	ragdoll_active = false
	fallen = false
	muscles.set_fallen_mode(false)
	_play_animation("Idle")


func _reference_bone_world_transforms() -> Dictionary:
	var result := {}
	if skeleton == null:
		return result
	for i in skeleton.get_bone_count():
		result[i] = skeleton.global_transform * skeleton.get_bone_global_pose(i)
	return result


func _toggle_crouch() -> void:
	if locomotion_state == "idle" or locomotion_state == "walk" or locomotion_state == "sprint":
		locomotion_state = "crouch"
		_play_animation("Crouch_Idle")
	elif locomotion_state == "crouch":
		locomotion_state = "crawl"
		_play_animation("Roll")
	elif locomotion_state == "crawl":
		locomotion_state = "idle"
		_play_animation("Idle")


func _try_stand_up() -> void:
	var origin := global_position + Vector3(0.0, locomotion_settings.crouch_headroom_required, 0.0)
	var query := PhysicsRayQueryParameters3D.create(origin,
		origin + Vector3(0.0, locomotion_settings.stand_headroom_required
			- locomotion_settings.crouch_headroom_required, 0.0))
	var excluded: Array[RID] = []
	for segment_name in physical_skeleton.segments:
		excluded.append((physical_skeleton.segments[segment_name] as APLBodySegment).get_rid())
	query.exclude = excluded
	var hit := get_world_3d().direct_space_state.intersect_ray(query)
	if hit.is_empty():
		locomotion_state = "idle"
		_play_animation("LayToIdle")
	else:
		_play_animation("Crouch_Idle")


func _update_locomotion_state(input_dir: Vector3) -> void:
	if fallen:
		locomotion_state = "fallen"
	elif locomotion_state == "climb" or locomotion_state == "wall_run":
		return
	elif locomotion_state != "crouch" and locomotion_state != "crawl":
		locomotion_state = "sprint" if planar_velocity.length() > locomotion_settings.run_speed else (
			"walk" if input_dir.length() > 0.05 else "idle"
		)


func _play_animation(animation_name: String) -> void:
	if animation_player == null:
		return
	var current := animation_player.current_animation
	if current == animation_name and animation_player.is_playing():
		return
	if animation_player.has_animation(animation_name):
		animation_player.play(animation_name)
	else:
		var ual2_name := "UAL2/" + animation_name
		if animation_player.has_animation(ual2_name):
			animation_player.play(ual2_name)
	reference_animation = animation_name


func _animation(animation_name: String) -> void:
	reference_animation = animation_name


## Injects a pure velocity perturbation (test / external impacts).
## The balance system must then recover with a real corrective step or fall.
func apply_velocity_kick(direction: Vector3, speed: float) -> void:
	var pelvis := physical_skeleton.get_pelvis() if physical_skeleton != null else null
	if pelvis == null:
		return
	pelvis.linear_velocity += direction.normalized() * speed


func apply_push(direction: Vector3, strength: float = 1.0) -> void:
	var pelvis := physical_skeleton.get_pelvis()
	if pelvis != null:
		pelvis.queue_virtual_force(direction.normalized() * strength * 220.0)
		if strength > 3.0:
			ragdoll_active = true
			fallen = true
			muscles.set_fallen_mode(true, 0.0)


func get_debug_dictionary() -> Dictionary:
	var com := _center_of_mass() if physical_skeleton != null and physical_skeleton.is_built() else global_position
	return {
		"state": locomotion_state,
		"reference": reference_animation,
		"speed": planar_velocity.length(),
		"com": com,
		"fallen": fallen,
		"ragdoll": ragdoll_active,
		"balance_margin": _last_balance_margin,
		"corrective_steps": _corrective_steps,
		"stepping": bool(_step_state["active"]),
		"grip_l": _grip_manager != null and _grip_manager.left_grip != null,
		"grip_r": _grip_manager != null and _grip_manager.right_grip != null,
	}


func _find_skeleton(node: Node) -> Skeleton3D:
	if node is Skeleton3D:
		return node
	for child in node.get_children():
		var found := _find_skeleton(child)
		if found != null:
			return found
	return null


func _load_ual2_animation_library() -> void:
	if animation_player == null:
		return
	var packed := load(UAL2_MODEL_PATH) as PackedScene
	if packed == null:
		return
	var ual2 := packed.instantiate()
	add_child(ual2)
	var source_player := _find_animation_player(ual2)
	if source_player == null:
		ual2.queue_free()
		return
	var target_library := AnimationLibrary.new()
	for library_name in source_player.get_animation_library_list():
		var source_library := source_player.get_animation_library(library_name)
		for animation_name in source_library.get_animation_list():
			var animation := source_library.get_animation(animation_name)
			if animation != null and not target_library.has_animation(animation_name):
				target_library.add_animation(animation_name, animation)
	animation_player.add_animation_library("UAL2", target_library)
	ual2.queue_free()


func _find_animation_player(node: Node) -> AnimationPlayer:
	if node is AnimationPlayer:
		return node
	for child in node.get_children():
		var found := _find_animation_player(child)
		if found != null:
			return found
	return null
