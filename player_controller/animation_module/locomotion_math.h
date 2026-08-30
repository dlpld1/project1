#ifndef LOCOMOTION_MATH_H
#define LOCOMOTION_MATH_H

#include "core/math/math_funcs.h"
#include "core/math/vector2.h"
#include "core/math/vector3.h"

// Rotates world-space XZ velocity into the mesh's local facing frame.
//
// FIX: this must be the exact mathematical inverse of the rotation
// PlayerController actually applies elsewhere - Basis(Vector3::UP,
// p_mesh_yaw), used both to rotate _mesh_root in _rotate_mesh() and to
// build the movement wish vector in _on_physics_process(). The previous
// version used cos(-yaw)/sin(-yaw) with a sign combination that looked
// plausible but wasn't actually that inverse - working through the algebra,
// composing "build velocity from input via Basis(UP,yaw)" with "extract
// blend direction via the old formula" left a residual dependency on
// 2*yaw instead of canceling to a fixed (right, forward) pair. Concretely:
// at a 90-degree mesh yaw, pure forward input resolved to a BACKWARD blend
// value - which is exactly why strafe/walk animations looked like they
// depended on which way the camera/mesh was facing.
//
// The correct inverse is a straightforward projection onto the same
// right/forward basis vectors Basis(Vector3::UP, yaw) actually produces:
//   right   = ( cos(yaw), 0, -sin(yaw))  == Basis(UP,yaw).get_column(0)
//   forward = (-sin(yaw), 0, -cos(yaw))  == -Basis(UP,yaw).get_column(2)
// strafe = velocity . right, forward = velocity . forward - i.e. exactly
// the two lines below. Verified algebraically: for velocity built purely
// from Basis(UP,yaw)-based wish input, this now returns (right_input,
// forward_input) for every value of yaw, with no residual yaw dependence.
//
// Result: x = strafe speed (+ = right), y = forward speed (+ = forward), both
// in m/s. Feed this straight into an AnimationNodeBlendSpace2D's blend_position
// parameter - no normalization needed, since your Walk/Run blend spaces should
// have their sample points placed at the actual walk_speed / sprint_speed
// magnitudes (see the "Godot editor setup" notes).
inline Vector2 compute_blend_direction(const Vector3 &p_velocity, float p_mesh_yaw) {
	const float s = Math::sin(p_mesh_yaw);
	const float c = Math::cos(p_mesh_yaw);

	const float strafe = p_velocity.x * c - p_velocity.z * s;
	const float forward = -(p_velocity.x * s + p_velocity.z * c);

	return Vector2(strafe, forward);
}

// Signed shortest-path difference from p_from_deg to p_to_deg, wrapped to
// [-180, 180]. Used to compare camera yaw against mesh yaw for turn-in-place.
inline float angle_difference_deg(float p_from_deg, float p_to_deg) {
	float diff = Math::fmod(p_to_deg - p_from_deg + 180.0f, 360.0f);
	if (diff < 0.0f) {
		diff += 360.0f;
	}
	return diff - 180.0f;
}

// Which discrete turn-in-place clip a signed angle delta should trigger.
// NONE means "below threshold, don't bother with a discrete turn."
enum class TurnBucket : uint8_t {
	NONE,
	LEFT_90,
	LEFT_180,
	RIGHT_90,
	RIGHT_180,
};

// Thresholds are tunable - 100 deg to START a turn (avoids flickering right at
// 90), 150 deg to escalate to the 180 clip instead of 90.
// NOTE: the left/right sign convention here assumes positive turn_delta_deg
// means "camera is to the left of body facing." If your turns come out
// mirrored in-game, flip the > 0.0f branch below rather than second-guessing
// your yaw axis elsewhere - this is the one place that assumption lives.
inline TurnBucket classify_turn(float p_delta_deg) {
	const float a = Math::abs(p_delta_deg);
	if (a < 100.0f) {
		return TurnBucket::NONE;
	}
	const bool is_180 = a > 150.0f;
	if (p_delta_deg > 0.0f) {
		return is_180 ? TurnBucket::LEFT_180 : TurnBucket::LEFT_90;
	}
	return is_180 ? TurnBucket::RIGHT_180 : TurnBucket::RIGHT_90;
}

#endif // LOCOMOTION_MATH_H
