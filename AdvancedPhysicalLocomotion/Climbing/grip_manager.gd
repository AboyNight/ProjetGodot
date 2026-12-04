class_name APLGripManager
extends RefCounted
## Active physical hand grips.
##
## A grip is a world-space anchor on a real surface (position + normal
## measured by APLSurfaceDetector). While a grip is active the manager
## computes a spring-damper force pulling the owning hand segment toward the
## anchor, so the character physically hangs / pulls on the geometry instead
## of being teleported onto it. The force is clamped to the configured pull
## limit and the grip breaks when the hand is dragged too far from the anchor
## or the transmitted force exceeds the break threshold: the character can
## physically lose its hold.


## Maximum hand-to-anchor distance before the grip tears open (meters).
const GRIP_BREAK_DISTANCE := 0.45

var left_grip: Variant = null
var right_grip: Variant = null


## Establishes (or refreshes) a grip anchor for one hand.
func set_grip(hand_name: StringName, point: Vector3, normal: Vector3) -> void:
	var grip := {
		"point": point,
		"normal": normal.normalized() if normal.length_squared() > 0.0001 else Vector3.UP,
		"force": 0.0,
		"age": 0.0,
	}
	if hand_name == &"hand_l":
		left_grip = grip
	else:
		right_grip = grip


func clear_grip(hand_name: StringName) -> void:
	if hand_name == &"hand_l":
		left_grip = null
	else:
		right_grip = null


func clear_all() -> void:
	left_grip = null
	right_grip = null


func has_any_grip() -> bool:
	return left_grip != null or right_grip != null


func grip_force(hand_name: StringName) -> float:
	var grip: Variant = left_grip if hand_name == &"hand_l" else right_grip
	return float(grip["force"]) if grip != null else 0.0


## Computes the grip constraint force for one hand for this physics tick.
## Returns {"active": bool, "force": Vector3, "broke": bool}.
## - "active": a live grip exists and its force must be queued on the hand.
## - "broke": the grip existed but exceeded a break condition and was cleared;
##   the character physically lost its hold.
func update(hand_name: StringName, hand: APLBodySegment,
		loco_settings: APLLocomotionSettings, dt: float) -> Dictionary:
	var grip: Variant = left_grip if hand_name == &"hand_l" else right_grip
	if grip == null or hand == null:
		return {"active": false, "force": Vector3.ZERO, "broke": false}

	grip["age"] = float(grip["age"]) + dt
	var anchor: Vector3 = grip["point"]
	var distance := hand.global_position.distance_to(anchor)
	if distance > GRIP_BREAK_DISTANCE:
		clear_grip(hand_name)
		return {"active": false, "force": Vector3.ZERO, "broke": true}

	var kp := loco_settings.hand_grip_spring * 1400.0
	var kd := 140.0
	var force := APLPDController.compute_linear_force(
		hand.global_position, anchor, hand.linear_velocity, Vector3.ZERO,
		kp, kd, loco_settings.max_pull_force)
	if force.length() >= loco_settings.max_pull_force:
		clear_grip(hand_name)
		return {"active": false, "force": Vector3.ZERO, "broke": true}

	grip["force"] = force.length()
	return {"active": true, "force": force, "broke": false}
