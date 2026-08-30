#include "weapon_aim_ik.h"

#include "core/config/engine.h"
#include "core/math/math_funcs.h"
#include "core/object/class_db.h"
#include "scene/main/node.h"

namespace {
// Defined locally rather than relying on the engine's Math_PI macro -
// its exact header/location has proven build-fragile in this checkout
// (same reasoning player_controller.cpp uses for its own local kPi/kTau).
constexpr float kPi = 3.14159265358979323846f;
} //namespace

void WeaponAimIk::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_aim_target", "world_pos"), &WeaponAimIk::set_aim_target);
	ClassDB::bind_method(D_METHOD("set_aiming", "aiming"), &WeaponAimIk::set_aiming);
	ClassDB::bind_method(D_METHOD("get_current_weight"), &WeaponAimIk::get_current_weight);

	ClassDB::bind_method(D_METHOD("get_skeleton_path"), &WeaponAimIk::get_skeleton_path);
	ClassDB::bind_method(D_METHOD("set_skeleton_path", "path"), &WeaponAimIk::set_skeleton_path);
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "skeleton_path",
						 PROPERTY_HINT_NODE_PATH_VALID_TYPES, "Skeleton3D"),
			"set_skeleton_path", "get_skeleton_path");

	ClassDB::bind_method(D_METHOD("get_upper_arm_bone"), &WeaponAimIk::get_upper_arm_bone);
	ClassDB::bind_method(D_METHOD("set_upper_arm_bone", "b"), &WeaponAimIk::set_upper_arm_bone);
	ADD_PROPERTY(PropertyInfo(Variant::STRING_NAME, "upper_arm_bone"), "set_upper_arm_bone", "get_upper_arm_bone");

	ClassDB::bind_method(D_METHOD("get_forearm_bone"), &WeaponAimIk::get_forearm_bone);
	ClassDB::bind_method(D_METHOD("set_forearm_bone", "b"), &WeaponAimIk::set_forearm_bone);
	ADD_PROPERTY(PropertyInfo(Variant::STRING_NAME, "forearm_bone"), "set_forearm_bone", "get_forearm_bone");

	ClassDB::bind_method(D_METHOD("get_hand_bone"), &WeaponAimIk::get_hand_bone);
	ClassDB::bind_method(D_METHOD("set_hand_bone", "b"), &WeaponAimIk::set_hand_bone);
	ADD_PROPERTY(PropertyInfo(Variant::STRING_NAME, "hand_bone"), "set_hand_bone", "get_hand_bone");

	ClassDB::bind_method(D_METHOD("get_blend_speed"), &WeaponAimIk::get_blend_speed);
	ClassDB::bind_method(D_METHOD("set_blend_speed", "v"), &WeaponAimIk::set_blend_speed);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "blend_speed", PROPERTY_HINT_RANGE, "1,30,0.1"), "set_blend_speed", "get_blend_speed");
}

void WeaponAimIk::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY:
			_on_ready();
			break;
		case NOTIFICATION_PROCESS:
			_on_process(get_process_delta_time());
			break;
	}
}

void WeaponAimIk::_on_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	if (!_skeleton_path.is_empty()) {
		_skeleton = Object::cast_to<Skeleton3D>(get_node_or_null(_skeleton_path));
	}
	if (!_skeleton) {
		ERR_PRINT("WeaponAimIk: could not resolve Skeleton3D - check 'Skeleton Path' in the Inspector.");
	}
	set_process(true);
}

void WeaponAimIk::_resolve_bones() {
	if (!_skeleton) {
		return;
	}
	_upper_idx = _skeleton->find_bone(_upper_arm_bone);
	_forearm_idx = _skeleton->find_bone(_forearm_bone);
	_hand_idx = _skeleton->find_bone(_hand_bone);
	_bones_resolved = true;
	if (_upper_idx < 0 || _forearm_idx < 0 || _hand_idx < 0) {
		ERR_PRINT("WeaponAimIk: one or more bone names failed to resolve - check the Inspector fields against your skeleton.");
	}
}

void WeaponAimIk::_on_process(double p_dt) {
	if (!_skeleton) {
		return;
	}
	if (!_bones_resolved) {
		_resolve_bones();
	}
	if (_upper_idx < 0 || _forearm_idx < 0 || _hand_idx < 0) {
		return;
	}

	const float dt = (float)p_dt;

	// Exponential blend toward target weight - same clamped-t shape as
	// every other smoothing in this codebase (never a raw lerp with an
	// unclamped step).
	const float t = MIN(_blend_speed * dt, 1.0f);
	_weight += (_weight_target - _weight) * t;
	if (_weight < 0.001f) {
		return; // fully blended out - skip the IK solve entirely, it's free
	}

	// Analytic two-bone IK (law of cosines), solved in world space then
	// converted back to each bone's local rotation. Cheaper and more
	// stable than an iterative FABRIK solve for a fixed 2-link chain.
	const Transform3D upper_global = _skeleton->get_bone_global_pose(_upper_idx);
	const Transform3D forearm_global = _skeleton->get_bone_global_pose(_forearm_idx);
	const Transform3D hand_global = _skeleton->get_bone_global_pose(_hand_idx);

	const Vector3 shoulder_pos = (_skeleton->get_global_transform() * upper_global).origin;
	const float upper_len = (forearm_global.origin - upper_global.origin).length();
	const float forearm_len = (hand_global.origin - forearm_global.origin).length();
	const float chain_len = upper_len + forearm_len;

	Vector3 to_target = _aim_target_world - shoulder_pos;
	const float dist = MIN(to_target.length(), chain_len * 0.999f); // clamp inside reach, avoid NaN from acos
	if (dist < 0.001f) {
		return;
	}
	to_target /= dist; // normalize in place, one sqrt already paid for above

	// Elbow bend angle via law of cosines - standard two-bone analytic IK,
	// no per-frame allocation, 2 acos calls total.
	const float cos_elbow = CLAMP((upper_len * upper_len + forearm_len * forearm_len - dist * dist) / (2.0f * upper_len * forearm_len), -1.0f, 1.0f);
	const float elbow_angle = Math::acos(cos_elbow);
	const float cos_shoulder = CLAMP((upper_len * upper_len + dist * dist - forearm_len * forearm_len) / (2.0f * upper_len * dist), -1.0f, 1.0f);
	const float shoulder_lift = Math::acos(cos_shoulder);

	// Pole vector: world up, projected off the aim axis - keeps the elbow
	// pointing down/back rather than solving to an arbitrary roll. Good
	// enough for a rifle/pistol aim pose; swap for a dedicated pole target
	// node if you need per-weapon elbow steering.
	const Vector3 world_down(0.0f, -1.0f, 0.0f);
	Vector3 pole = world_down - to_target * world_down.dot(to_target);
	if (pole.length_squared() < 0.0001f) {
		pole = Vector3(0.0f, 0.0f, -1.0f);
	}
	pole.normalize();

	const Vector3 bend_axis = to_target.cross(pole).normalized();

	// Explicit axis-angle Basis constructions - written out with named
	// intermediates rather than chained inline casts, since Basis has
	// several single-Vector3-argument-adjacent constructors (axis-angle,
	// Euler, scale) that are easy to ambiguously invoke by accident with a
	// bare function-style cast.
	const Basis shoulder_lift_rot(bend_axis, shoulder_lift);
	const Basis aim_basis = Basis::looking_at(to_target, pole);
	const Basis shoulder_rot = shoulder_lift_rot * aim_basis;
	const Basis elbow_rot(bend_axis, elbow_angle - kPi);

	const Transform3D target_upper(shoulder_rot, upper_global.origin);
	const Transform3D target_forearm(shoulder_rot * elbow_rot, forearm_global.origin);

	// Blend against the animated pose by _weight - this is what makes
	// aiming fade in/out instead of popping, and what lets this coexist
	// with whatever the AnimationTree is already driving the arm to.
	_skeleton->set_bone_global_pose_override(_upper_idx, upper_global.interpolate_with(target_upper, _weight), 1.0f, true);
	_skeleton->set_bone_global_pose_override(_forearm_idx, forearm_global.interpolate_with(target_forearm, _weight), 1.0f, true);
}
