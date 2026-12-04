class_name APLBalanceController
extends RefCounted
## Dynamic balance analysis for the active ragdoll.
##
## Computes, every physics tick:
##  - the support region built from the foot ground contacts (point or segment),
##  - the ground projection of the center of mass,
##  - the capture point: COM + COM velocity x CAPTURE_TIME, the classical
##    biomechanical predictor of where the body will end up if no step is taken,
##  - the margin between the capture point and the support region.
##
## When the capture point leaves the support region the controller asks for a
## corrective step (side chosen toward the fall direction) instead of relying
## only on raw pelvis forces. The fall itself is never scripted: it happens
## when the physical recovery possibilities are exhausted (see the main
## controller fall check).

const CAPTURE_TIME := 0.22


static func analyze(com: Vector3, com_velocity: Vector3,
		left_foot: APLBodySegment, right_foot: APLBodySegment,
		settings: APLPhysicsSettings, facing: Vector3 = Vector3.BACK) -> Dictionary:
	var support_points: Array[Vector3] = []
	if left_foot != null and left_foot.has_ground_contact:
		support_points.append(left_foot.ground_contact_point)
	if right_foot != null and right_foot.has_ground_contact:
		support_points.append(right_foot.ground_contact_point)
	if support_points.is_empty():
		return {
			"stable": false,
			"support_count": 0,
			"support_center": com,
			"capture_point": com,
			"margin": -1.0,
			"needs_step": false,
			"step_side": &"",
			"correction": Vector3.ZERO,
		}

	var center := Vector3.ZERO
	for point in support_points:
		center += point
	center /= float(support_points.size())

	var capture := com + com_velocity * CAPTURE_TIME
	var capture_ground := Vector3(capture.x, center.y, capture.z)
	var margin := _support_margin(capture_ground, support_points)
	var needs_step := margin > settings.support_margin
	var right_axis := facing.cross(Vector3.UP)
	right_axis.y = 0.0
	if right_axis.length_squared() > 0.0001:
		right_axis = right_axis.normalized()
	var step_side := _choose_step_side(capture_ground, center, right_axis,
		left_foot, right_foot)

	var com_ground := Vector3(com.x, center.y, com.z)
	var correction := (center - com_ground) * settings.balance_correction_gain
	var stable := margin <= settings.support_margin
	return {
		"stable": stable,
		"support_count": support_points.size(),
		"support_center": center,
		"capture_point": capture,
		"margin": margin,
		"needs_step": needs_step,
		"step_side": step_side,
		"correction": correction,
	}


## Distance from a ground point to the support region formed by the contacts.
## One contact: distance to the point. Two contacts: distance to the segment,
## which is the bi-pedal support polygon reduced to its base line.
static func _support_margin(point: Vector3, support_points: Array[Vector3]) -> float:
	if support_points.size() == 1:
		return point.distance_to(support_points[0])
	var a := support_points[0]
	var b := support_points[1]
	var ab := b - a
	var ab_len_sq := ab.length_squared()
	var t := 0.0
	if ab_len_sq > 0.0001:
		t = clampf((point - a).dot(ab) / ab_len_sq, 0.0, 1.0)
	var closest := a + ab * t
	return point.distance_to(closest)


## Falls to the right -> plant the right foot under the capture point.
## Falls to the left -> plant the left foot. Near-vertical fall direction:
## use whichever foot currently lacks ground contact as the candidate.
static func _choose_step_side(capture: Vector3, center: Vector3,
		right_axis: Vector3, left_foot: APLBodySegment,
		right_foot: APLBodySegment) -> StringName:
	if left_foot == null and right_foot == null:
		return &""
	var lateral := (capture - center).dot(right_axis)
	if absf(lateral) < 0.02:
		if right_foot == null or not right_foot.has_ground_contact:
			return &"foot_l"
		return &"foot_r"
	return &"foot_r" if lateral > 0.0 else &"foot_l"
