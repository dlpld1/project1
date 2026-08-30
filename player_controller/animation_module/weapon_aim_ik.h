#pragma once

#include "core/math/vector3.h"
#include "core/object/class_db.h"
#include "core/string/string_name.h"
#include "scene/3d/node_3d.h"
#include "scene/3d/skeleton_3d.h"

// Two-bone IK (upper arm -> forearm -> hand) aimed at a world-space target.
//
// REWORKED: this used to subclass SkeletonModifier3D and override
// _process_modification() to hook into the engine's own per-frame skeleton
// modifier pass. That virtual's exact signature turned out to be
// build-fragile (mismatched/renamed across 4.x point releases, at least in
// this checkout) and isn't worth chasing further - this codebase already
// has a proven, version-agnostic pattern for exactly this "plain node that
// touches a skeleton every frame" job: PlayerCamera drives itself entirely
// off NOTIFICATION_PROCESS rather than any specialized base-class hook, and
// HeadLookFootIkModifier/RagdollController are resolved by PlayerController
// via plain NodePath rather than any engine-managed modifier stack. This
// class now follows that same shape - a bare Node3D, resolves its own
// Skeleton3D via NodePath in _on_ready, updates in _on_process. Attach it
// anywhere under the character (does not need to be a Skeleton3D child).
class WeaponAimIk : public Node3D {
	GDCLASS(WeaponAimIk, Node3D)

	NodePath _skeleton_path;
	StringName _upper_arm_bone = "mixamorig1_RightArm";
	StringName _forearm_bone = "mixamorig1_RightForeArm";
	StringName _hand_bone = "mixamorig1_RightHand";

	Skeleton3D *_skeleton = nullptr;

	// Cached bone indices - resolved ONCE when the skeleton is available,
	// never re-looked-up by name per frame (StringName->index is a
	// dictionary lookup; avoid it on the hot path same as everywhere else
	// in this codebase).
	int _upper_idx = -1;
	int _forearm_idx = -1;
	int _hand_idx = -1;
	bool _bones_resolved = false;

	Vector3 _aim_target_world;
	float _weight = 0.0f; // 0-1, current blend-in amount
	float _weight_target = 0.0f;
	float _blend_speed = 8.0f; // 1/sec, exponential blend-in/out rate

	void _resolve_bones();
	void _on_ready();
	void _on_process(double p_dt);

protected:
	static void _bind_methods();

public:
	WeaponAimIk() {}
	~WeaponAimIk() {}

	void _notification(int p_what);

	// Call every frame with the world-space point to aim at (e.g. a
	// forward raycast from the camera, or a locked-on enemy's position).
	// Weight is NOT applied instantly - see set_aiming().
	void set_aim_target(const Vector3 &p_world_pos) { _aim_target_world = p_world_pos; }

	// Smoothly blends the whole arm-IK effect in/out, so drawing/holstering
	// a weapon doesn't snap the arm - same exponential-approach shape used
	// for camera zoom/position elsewhere in this codebase.
	void set_aiming(bool p_aiming) { _weight_target = p_aiming ? 1.0f : 0.0f; }
	float get_current_weight() const { return _weight; }

	NodePath get_skeleton_path() const { return _skeleton_path; }
	void set_skeleton_path(const NodePath &p) { _skeleton_path = p; }
	void set_upper_arm_bone(const StringName &v) {
		_upper_arm_bone = v;
		_bones_resolved = false;
	}
	StringName get_upper_arm_bone() const { return _upper_arm_bone; }
	void set_forearm_bone(const StringName &v) {
		_forearm_bone = v;
		_bones_resolved = false;
	}
	StringName get_forearm_bone() const { return _forearm_bone; }
	void set_hand_bone(const StringName &v) {
		_hand_bone = v;
		_bones_resolved = false;
	}
	StringName get_hand_bone() const { return _hand_bone; }
	void set_blend_speed(float v) { _blend_speed = v; }
	float get_blend_speed() const { return _blend_speed; }
};
