class_name APLFootstepPlanner
extends RefCounted
## Procedural footstep generation for the physical character.
##
## Pure math module: it never touches the physics world directly. The caller
## (main controller) raycasts the resulting targets to validate the ground and
## then drives the foot segments with contact-consistent forces. Steps are
## generated from the real velocity, the capture point produced by
## APLBalanceController, the facing direction and the configured gait timing,
## so rotations and stops naturally reorganize the supports instead of
## pivoting on glued feet.


## Nominal support targets for both feet given a desired motion. Used by the
## locomotion layer to preview where the feet should end up.
static func desired_support_points(
	pelvis_position: Vector3,
	facing: Vector3,
	speed: float,
	settings: APLLocomotionSettings
) -> Dictionary:
	var right := facing.cross(Vector3.UP).normalized()
	var forward_amount := clampf(speed * settings.step_duration * 0.5, 0.05,
		settings.max_stride_length)
	var left_target := pelvis_position - right * 0.11 + facing * forward_amount
	var right_target := pelvis_position + right * 0.11 + facing * forward_amount
	left_target.y = 0.0
	right_target.y = 0.0
	return {"left": left_target, "right": right_target}


## Target for a single (usually corrective) step.
## - Starts from the nominal gait target for that foot (forward offset from
##   speed, stance width from facing).
## - Blends toward the capture point so the foot lands under the predicted
##   center of mass, which is what actually stops a fall.
## - Clamps the horizontal displacement to the maximum stride so the knee
##   chain can physically reach it.
## The returned Y is the foot's current ground plane; the caller overrides it
## with a ground raycast before applying any force.
static func plan_step_target(
	side: StringName,
	foot_position: Vector3,
	capture_point: Vector3,
	facing: Vector3,
	speed: float,
	settings: APLLocomotionSettings,
	capture_weight: float = 0.65
) -> Vector3:
	var right := facing.cross(Vector3.UP).normalized()
	var forward_amount := clampf(speed * settings.step_duration * 0.5, 0.08,
		settings.max_stride_length)
	var side_sign := -1.0 if side == &"foot_l" else 1.0
	var base := foot_position + facing * forward_amount + right * side_sign * 0.12
	base = base.lerp(capture_point, clampf(capture_weight, 0.0, 1.0))

	var offset := base - foot_position
	offset.y = 0.0
	if offset.length() > settings.max_stride_length:
		offset = offset.normalized() * settings.max_stride_length
	return foot_position + offset
