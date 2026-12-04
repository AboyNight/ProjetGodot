class_name APLPDController
extends RefCounted
## Inertia-scaled Proportional-Derivative (PD) torque & force controller.
## Computes corrective joint torques: tau = I * (Kp * angle_error * axis - Kd * rel_angular_vel)
## clamped to physical muscle torque limits.


## Computes world-space corrective torque to drive [param current_basis] toward [param target_basis].
## Uses the exact 3x3 reduced inertia tensor I_eff = (I_parent^-1 + I_child^-1)^-1 when provided,
## guaranteeing decoupled, critically damped stability across bending and twist axes.
## Returns a Dictionary with keys: "torque" (Vector3), "angle_error" (float rad), "saturated" (bool).
static func compute_joint_torque(
	current_basis: Basis,
	target_basis: Basis,
	current_ang_vel: Vector3,
	parent_ang_vel: Vector3,
	effective_inertia: Variant,
	kp: float,
	kd: float,
	max_torque: float,
	dt: float = 1.0 / 120.0
) -> Dictionary:
	var q_curr := current_basis.orthonormalized().get_rotation_quaternion()
	var q_targ := target_basis.orthonormalized().get_rotation_quaternion()
	var q_err := q_targ * q_curr.inverse()
	if q_err.w < 0.0:
		q_err = -q_err

	var w_clamped := clampf(q_err.w, -1.0, 1.0)
	var half_angle := acos(w_clamped)
	var angle := 2.0 * half_angle
	var err_vec := Vector3.ZERO
	var sin_half := sin(half_angle)
	if sin_half > 0.0001 and angle > 0.0001:
		err_vec = Vector3(q_err.x, q_err.y, q_err.z) / sin_half * angle

	# Enforce explicit integration stability limits
	var safe_kd := minf(kd, 0.72 / maxf(dt, 0.001))
	var safe_kp := minf(kp, 0.25 / maxf(dt * dt, 0.00001))

	var rel_ang_vel := current_ang_vel - parent_ang_vel
	var ang_accel := err_vec * safe_kp - rel_ang_vel * safe_kd
	var raw_torque: Vector3
	if effective_inertia is Basis:
		raw_torque = (effective_inertia as Basis) * ang_accel
	else:
		raw_torque = ang_accel * float(effective_inertia)

	var mag := raw_torque.length()
	var saturated := false
	if max_torque > 0.0 and mag > max_torque:
		raw_torque = raw_torque * (max_torque / mag)
		saturated = true
	elif max_torque <= 0.0:
		raw_torque = Vector3.ZERO

	return {
		"torque": raw_torque,
		"angle_error": angle,
		"saturated": saturated,
	}


## Linear spring-damper force helper (Virtual Model Control / grip / support).
static func compute_linear_force(
	current_pos: Vector3,
	target_pos: Vector3,
	current_vel: Vector3,
	target_vel: Vector3,
	kp: float,
	kd: float,
	max_force: float
) -> Vector3:
	var force := (target_pos - current_pos) * kp + (target_vel - current_vel) * kd
	var mag := force.length()
	if max_force <= 0.0:
		return Vector3.ZERO
	if mag > max_force:
		force = force * (max_force / mag)
	return force
