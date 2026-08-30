#include "head_look_foot_ik_modifier.h"

#include "core/config/engine.h"
#include "core/math/quaternion.h"
#include "core/math/transform_3d.h"
#include "scene/resources/3d/world_3d.h"
#include "servers/physics_3d/physics_server_3d.h"

namespace {
// Alphas at or below this are treated as "off" - lets every job early-out
// with a single float compare instead of doing IK/blend math for an
// imperceptible result.
constexpr float kAlphaEpsilon = 0.0001f;
} //namespace

void HeadLookFootIkModifier::_bind_methods() {
	// Nothing exposed to scripting on purpose - this is driven entirely from
	// PlayerController via set_look()/set_hand_ik_target()/set_spine_rotation(),
	// plain C++ calls, not Godot properties. foot_ik_enabled / foot_ray_length
	// are left as C++-only getters/setters for the same reason; expose them
	// with ADD_PROPERTY here if you want them tunable from the Inspector
	// instead.
}

void HeadLookFootIkModifier::set_look(float p_yaw_deg, float p_pitch_deg) {
	_look_yaw_deg = p_yaw_deg;
	_look_pitch_deg = p_pitch_deg;
}

void HeadLookFootIkModifier::set_hand_ik_target(bool p_left, const Vector3 &p_target_world, float p_alpha) {
	if (p_left) {
		_hand_l_target_world = p_target_world;
		_hand_l_alpha = p_alpha;
	} else {
		_hand_r_target_world = p_target_world;
		_hand_r_alpha = p_alpha;
	}
}

void HeadLookFootIkModifier::set_spine_rotation(const Vector3 &p_euler_deg, float p_alpha) {
	_spine_rotation_euler_deg = p_euler_deg;
	_spine_rotation_alpha = p_alpha;
}

void HeadLookFootIkModifier::_cache_bones(Skeleton3D *p_sk) {
	_bone_head = p_sk->find_bone(BONE_HEAD);
	_bone_hips = p_sk->find_bone(BONE_HIPS);
	_bone_l_upleg = p_sk->find_bone(BONE_L_UPLEG);
	_bone_l_leg = p_sk->find_bone(BONE_L_LEG);
	_bone_l_foot = p_sk->find_bone(BONE_L_FOOT);
	_bone_r_upleg = p_sk->find_bone(BONE_R_UPLEG);
	_bone_r_leg = p_sk->find_bone(BONE_R_LEG);
	_bone_r_foot = p_sk->find_bone(BONE_R_FOOT);

	_bone_spine1 = p_sk->find_bone(BONE_SPINE_1);
	_bone_spine2 = p_sk->find_bone(BONE_SPINE_2);
	_bone_spine3 = p_sk->find_bone(BONE_SPINE_3);

	_bone_l_arm = p_sk->find_bone(BONE_L_ARM);
	_bone_l_forearm = p_sk->find_bone(BONE_L_FOREARM);
	_bone_l_hand = p_sk->find_bone(BONE_L_HAND);
	_bone_r_arm = p_sk->find_bone(BONE_R_ARM);
	_bone_r_forearm = p_sk->find_bone(BONE_R_FOREARM);
	_bone_r_hand = p_sk->find_bone(BONE_R_HAND);

	if (_bone_head == -1) {
		ERR_PRINT("HeadLookFootIkModifier: could not find bone '" + String(BONE_HEAD) + "' - head look disabled.");
	}
	if (_bone_l_upleg == -1 || _bone_l_leg == -1 || _bone_l_foot == -1 ||
			_bone_r_upleg == -1 || _bone_r_leg == -1 || _bone_r_foot == -1) {
		ERR_PRINT("HeadLookFootIkModifier: could not find one or more leg bones - check the BONE_* constants against your rig. Foot IK disabled.");
	}
	_legs_valid = _bone_l_upleg != -1 && _bone_l_leg != -1 && _bone_l_foot != -1 &&
			_bone_r_upleg != -1 && _bone_r_leg != -1 && _bone_r_foot != -1;

	if (_bone_hips == -1 || _bone_spine1 == -1 || _bone_spine2 == -1 || _bone_spine3 == -1) {
		ERR_PRINT("HeadLookFootIkModifier: could not find pelvis/spine bones - check BONE_SPINE_* against your rig. Spine rotation disabled.");
	}
	_spine_valid = _bone_hips != -1 && _bone_spine1 != -1 && _bone_spine2 != -1 && _bone_spine3 != -1;

	if (_bone_l_arm == -1 || _bone_l_forearm == -1 || _bone_l_hand == -1) {
		ERR_PRINT("HeadLookFootIkModifier: could not find left arm bones - check BONE_L_ARM/FOREARM/HAND against your rig. Left hand IK disabled.");
	}
	_l_arm_valid = _bone_l_arm != -1 && _bone_l_forearm != -1 && _bone_l_hand != -1;

	if (_bone_r_arm == -1 || _bone_r_forearm == -1 || _bone_r_hand == -1) {
		ERR_PRINT("HeadLookFootIkModifier: could not find right arm bones - check BONE_R_ARM/FOREARM/HAND against your rig. Right hand IK disabled.");
	}
	_r_arm_valid = _bone_r_arm != -1 && _bone_r_forearm != -1 && _bone_r_hand != -1;
}

void HeadLookFootIkModifier::_process_modification(double p_delta) {
	// FIX: this is almost certainly the source of the frozen "ghost"
	// instance (id=1670608131640, capsule_y=-0.4854, never changing) that
	// showed up throughout this whole debugging session. SkeletonModifier3D
	// runs inside the EDITOR's own scene view too, not just during actual
	// gameplay - with the scene open in an editor tab while Play is
	// running, both the editor's live (unmoving, unanimated) copy and the
	// real running game's copy tick every frame, in the same process,
	// printing to the same console. WeaponAimIk already guards against
	// this; this class never did.
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}

	Skeleton3D *sk = get_skeleton();
	if (!sk) {
		return;
	}
	if (!_cache_ready) {
		_cache_bones(sk);
		_cache_ready = true;
	}

	_apply_head_look(sk);

	// FIX: spine rotation now runs BEFORE foot IK, not after. Spine
	// rotation writes to Hips, which is the PARENT of UpLeg (foot IK's own
	// root bone) - rotating Hips changes UpLeg's effective global
	// orientation. Foot IK used to run first and solve its whole reach
	// against whatever Hips orientation existed at that point, then spine
	// rotation would rotate Hips again immediately after in the same
	// frame - throwing the already-solved leg out of alignment relative
	// to the target it just reached. Since spine look-follow is active
	// almost continuously (any time the camera isn't dead-center on the
	// body, which is nearly always), this mismatch was live nearly all
	// the time. Running spine first means foot IK always solves against
	// the FINAL hip orientation for this frame.
	if (_spine_valid && _spine_rotation_alpha > kAlphaEpsilon) {
		_apply_spine_rotation(sk);
	}

	if (_foot_ik_enabled && _legs_valid) {
		_apply_foot_ik(sk, (float)p_delta);
	}

	// Hand IK still runs last - unaffected by the reorder above, its
	// targets are absolute world positions regardless of spine/leg order.
	if ((_l_arm_valid && _hand_l_alpha > kAlphaEpsilon) || (_r_arm_valid && _hand_r_alpha > kAlphaEpsilon)) {
		_apply_hand_ik(sk);
	}
}

void HeadLookFootIkModifier::_apply_head_look(Skeleton3D *p_sk) {


	if (_bone_head == -1) {
		return;
	}
	// additive rotation on top of whatever AnimationTree already wrote for
	// this frame - same idea as ALS's own additive look-sweep clips, just
	// done as a direct bone rotation instead of a blended animation.
	const Basis yaw(Vector3(0, 1, 0), Math::deg_to_rad(_look_yaw_deg));
	const Basis pitch(Vector3(1, 0, 0), Math::deg_to_rad(_look_pitch_deg));
	const Quaternion extra = (yaw * pitch).get_rotation_quaternion();

	// CHANGED: no longer composes on top of whatever AnimationTree wrote
	// for this bone - the head bone is now owned completely by yaw+pitch
	// here, every frame. It used to be additive-on-top specifically
	// because nothing else touched the head bone; that stopped being true
	// once the Look additive layer (Look_*_Sweep clips) started animating
	// it too, and composing two independently-sourced rotations on the
	// same bone every frame is what caused the yaw-snap/pitch-instability -
	// see the fix notes in this file.
	p_sk->set_bone_pose_rotation(_bone_head, extra);
}

void HeadLookFootIkModifier::_apply_foot_ik(Skeleton3D *p_sk, float p_dt) {

Node3D *skel_parent_dbg = Object::cast_to<Node3D>(p_sk->get_parent());
	const float capsule_y_dbg = skel_parent_dbg ? skel_parent_dbg->get_global_transform().origin.y : -999.0f;

	Ref<World3D> world = p_sk->get_world_3d();
	if (world.is_null()) {
		return;
	}
	PhysicsDirectSpaceState3D *space = world->get_direct_space_state();
	if (!space) {
		return;
	}

	const Transform3D skel_xform = p_sk->get_global_transform();

	bool l_hit = false, r_hit = false;

		// NEW: real curve-driven foot lock, using actual authored FootLock_L/R
	// data extracted directly from ALS's source clips (no data for this
	// existed anywhere importable through Godot's or Blender's FBX
	// importers - see AlsCurveData). Engage/disengage is EDGE-DETECTED:
	// the instant a lock engages, capture the foot's current world
	// position once and hold it there - exactly the "hold a fixed point,
	// let the two-bone IK naturally stretch/bend as the hip keeps moving"
	// approach the idle-turn foot-lock attempt used earlier, except this
	// time the engage/disengage timing comes from real per-frame authored
	// data instead of a heuristic - which is what made that earlier
	// attempt unreliable and this one trustworthy.
	const bool l_should_lock = Math::abs(_curve_lock_l) > 0.5f;
	const bool r_should_lock = Math::abs(_curve_lock_r) > 0.5f;

	const Vector3 l_foot_world_now = (skel_xform * p_sk->get_bone_global_pose(_bone_l_foot)).origin;
	const Vector3 r_foot_world_now = (skel_xform * p_sk->get_bone_global_pose(_bone_r_foot)).origin;

	if (l_should_lock && !_l_curve_locked) {
		_l_locked_world = l_foot_world_now;
	}
	if (r_should_lock && !_r_curve_locked) {
		_r_locked_world = r_foot_world_now;
	}
	_l_curve_locked = l_should_lock;
	_r_curve_locked = r_should_lock;

	// FIX (floats forever): "hold last value on a miss" fixed the flight-
	// phase bob, but a foot that NEVER gets a real hit again (capsule
	// position + ray length combo puts the real ground outside the search
	// window) had nothing to ever recover toward - it just froze at
	// whatever correction was last valid, permanently. Now: hold through
	// a SHORT miss (covers a real running flight phase), but once a foot
	// has gone _stale_reset_time with no hit at all, stop trusting the
	// held value and ease it back toward 0 (the animated pose) instead -
	// so a genuinely bad/out-of-range raycast degrades gracefully back to
	// "just trust the animation" rather than staying stuck floating.
	auto sample_offset = [&](int p_foot, float &r_current, float &r_time_since_hit, bool &r_hit_out, const char *p_label) {
		const Vector3 foot_world = (skel_xform * p_sk->get_bone_global_pose(p_foot)).origin;

		PhysicsDirectSpaceState3D::RayParameters params;
		params.from = foot_world + Vector3(0.0f, _foot_ray_length * 0.5f, 0.0f);
		params.to = foot_world - Vector3(0.0f, _foot_ray_length, 0.0f);
		params.collision_mask = _ground_collision_mask;
		if (_self_rid.is_valid()) {
			params.exclude.insert(_self_rid);
		}

		PhysicsDirectSpaceState3D::RayResult result;
		const bool hit = space->intersect_ray(params, result);
		r_hit_out = hit;

		if (hit) {
			r_time_since_hit = 0.0f;
			float raw_offset = result.position.y - foot_world.y;
			raw_offset = CLAMP(raw_offset, -_max_foot_correction, _max_foot_correction);
			r_current = Math::move_toward(r_current, raw_offset, _foot_offset_smoothing * p_dt);
		} else {
			r_time_since_hit += p_dt;
			if (r_time_since_hit > _stale_reset_time) {
				// Gone too long with no real ground data - stop holding,
				// ease back toward the animated pose instead of staying
				// frozen forever.
				r_current = Math::move_toward(r_current, 0.0f, _foot_offset_smoothing * p_dt);
			}
			// else: brief miss, hold r_current unchanged - normal flight phase.
		}
	};

	sample_offset(_bone_l_foot, _current_l_foot_offset, _l_time_since_hit, l_hit, "L");
	sample_offset(_bone_r_foot, _current_r_foot_offset, _r_time_since_hit, r_hit, "R");

	const bool l_grounded = _l_time_since_hit <= _ground_grace_period;
	const bool r_grounded = _r_time_since_hit <= _ground_grace_period;
	const bool both_grounded = l_grounded && r_grounded;
	const bool either_stale = _l_time_since_hit > _stale_reset_time || _r_time_since_hit > _stale_reset_time;

	// Same graceful-degradation logic applied to the shared pelvis offset:
	// hold through a brief non-grounded window, but if either foot has
	// gone stale, stop holding and ease the pelvis back toward flat too.
	float pelvis_target = _current_pelvis_offset; // default: hold
	if (both_grounded) {
		pelvis_target = MIN(MIN(_current_l_foot_offset, _current_r_foot_offset), 0.0f);
	} else if (either_stale) {
		pelvis_target = 0.0f;
	}
	_current_pelvis_offset = Math::move_toward(_current_pelvis_offset, pelvis_target, _pelvis_offset_smoothing * p_dt);

if (_bone_hips != -1) {
		// FIX (runaway pelvis drift): AnimationTree may only animate Hips'
		// ROTATION, not its position - very common in mocap that has no
		// dedicated position track on this bone. If so,
		// get_bone_pose_position() never reflects a fresh animated value;
		// it just reads back whatever WE wrote last frame. Adding
		// _current_pelvis_offset onto that every frame then compounds
		// indefinitely instead of applying a clean, bounded correction -
		// this is what was driving pelvis toward -1.0 and beyond over
		// time, unrelated to any real ground signal. Fix: cache the TRUE
		// base position once (before this modifier has ever touched it),
		// and always set an ABSOLUTE value (base + offset) instead of
		// incrementally modifying whatever's currently there.
		if (!_hips_base_cached) {
			_hips_base_local_y = p_sk->get_bone_pose_position(_bone_hips).y;
			_hips_base_cached = true;
		}
		Vector3 hips_local_pos = p_sk->get_bone_pose_position(_bone_hips);
		hips_local_pos.y = _hips_base_local_y + _current_pelvis_offset;
		p_sk->set_bone_pose_position(_bone_hips, hips_local_pos);
		p_sk->force_update_all_bone_transforms();
	}

	auto solve_foot = [&](int p_upleg, int p_leg, int p_foot, float p_smoothed_offset, bool p_hit, bool p_curve_locked, const Vector3 &p_locked_world) {
		if (p_curve_locked) {
			// Real authored lock active - ignore the raycast entirely,
			// target stays exactly where it was when the lock engaged.
			_apply_two_bone_ik(p_sk, p_upleg, p_leg, p_foot, p_locked_world);
			return;
		}
		if (!p_hit) {
			return;
		}
		const Vector3 foot_world = (skel_xform * p_sk->get_bone_global_pose(p_foot)).origin;
		Vector3 target = foot_world;
		target.y += (p_smoothed_offset - _current_pelvis_offset);
		_apply_two_bone_ik(p_sk, p_upleg, p_leg, p_foot, target);
	};
	solve_foot(_bone_l_upleg, _bone_l_leg, _bone_l_foot, _current_l_foot_offset, l_hit, _l_curve_locked, _l_locked_world);
	solve_foot(_bone_r_upleg, _bone_r_leg, _bone_r_foot, _current_r_foot_offset, r_hit, _r_curve_locked, _r_locked_world);
}
// Port of the AnimBP's "Hand IK" comment block: two TwoBoneIK nodes on
// hand_l/hand_r, each alpha-gated by an Enable_HandIK_L/R curve. There's no
// curve equivalent here, so the alpha comes straight from whatever
// PlayerController last passed to set_hand_ik_target(). Reuses the exact
// same solver as Foot IK - see _apply_two_bone_ik.
void HeadLookFootIkModifier::_apply_hand_ik(Skeleton3D *p_sk) {
	if (_l_arm_valid && _hand_l_alpha > kAlphaEpsilon) {
		_apply_two_bone_ik(p_sk, _bone_l_arm, _bone_l_forearm, _bone_l_hand, _hand_l_target_world, _hand_l_alpha);
	}
	if (_r_arm_valid && _hand_r_alpha > kAlphaEpsilon) {
		_apply_two_bone_ik(p_sk, _bone_r_arm, _bone_r_forearm, _bone_r_hand, _hand_r_target_world, _hand_r_alpha);
	}
}

// Port of the AnimBP's "Apply Aim Offsets or manual spine rotation"
// ModifyBone chain: the SAME additive Rotator is written to Pelvis and all
// three spine bones (that's what the source graph does - every ModifyBone
// pin reads the same SpineRotation variable get, not a fraction split
// across the chain). Blended toward identity by _spine_rotation_alpha,
// mirroring the AnimBP's Enable_SpineRotation curve -> TwoWayBlend. Builds
// the delta quaternion ONCE per frame and reuses it for all four bones.
void HeadLookFootIkModifier::_apply_spine_rotation(Skeleton3D *p_sk) {
	// NOTE: Basis has no single-Vector3(euler) constructor in Godot 4 - the
	// (axis, angle) constructor used in _apply_head_look is a different
	// overload. Basis::from_euler() is the actual Euler->Basis entry point.
	const Basis rot_basis = Basis::from_euler(Vector3(
			Math::deg_to_rad(_spine_rotation_euler_deg.x),
			Math::deg_to_rad(_spine_rotation_euler_deg.y),
			Math::deg_to_rad(_spine_rotation_euler_deg.z)));
	const Quaternion full_delta = rot_basis.get_rotation_quaternion();
	const Quaternion delta = _spine_rotation_alpha >= 1.0f - kAlphaEpsilon
			? full_delta
			: Quaternion().slerp(full_delta, _spine_rotation_alpha);

	const int bones[4] = { _bone_hips, _bone_spine1, _bone_spine2, _bone_spine3 };
	for (int i = 0; i < 4; i++) {
		const Quaternion current = p_sk->get_bone_pose_rotation(bones[i]);
		p_sk->set_bone_pose_rotation(bones[i], current * delta);
	}
}

// Analytic two-bone IK (law of cosines), done in SKELETON-space (Skeleton3D's
// own get_bone_global_pose() frame - consistent for every bone regardless of
// hierarchy depth, but distinct from both world space and parent-local
// space). Bends p_root/p_mid so p_tip reaches p_target_world as closely as
// possible without exceeding the combined bone length. p_alpha blends the
// resulting deltas toward identity - shared by both Foot IK (always
// alpha=1.0) and Hand IK.
void HeadLookFootIkModifier::_apply_two_bone_ik(Skeleton3D *p_sk, int p_root, int p_mid, int p_tip,
		const Vector3 &p_target_world, float p_alpha) {
	if (p_alpha <= kAlphaEpsilon) {
		return; // fully off - skip the solve entirely, not just the write
	}

	const Transform3D skel_xform = p_sk->get_global_transform();
	const Vector3 target_local = skel_xform.affine_inverse().xform(p_target_world);

	// FIX (runaway spin/vibration): an earlier version wrote results via
	// set_bone_global_pose_override(..., persistent=true). persistent=true
	// means that override stays applied and is folded into what
	// get_bone_global_pose() returns on the NEXT frame too - but this
	// function reads get_bone_global_pose() at the top of every call and
	// treats it as "the current animated pose" to solve a fresh correction
	// against. Once persistence kicked in, that assumption broke: each
	// frame's correction got baked into the next frame's supposed
	// "starting point," so every call was compounding a new correction on
	// top of its own prior one instead of computing a clean fix from the
	// real animated pose - runaway integration, not a stable solve. That's
	// exactly what an upper leg spinning + a vibrating foot looks like.
	//
	// Reverted to set_bone_pose_rotation - a genuine PER-FRAME write that
	// AnimationTree cleanly overwrites fresh next frame, same mechanism
	// _apply_head_look/_apply_spine_rotation already use successfully
	// elsewhere in this file. The part that was actually wrong before that
	// (composing a skeleton-space delta directly onto a LOCAL rotation) is
	// fixed properly below, by converting each delta into the correct
	// parent-local frame before composing it.
	const Transform3D root_pose = p_sk->get_bone_global_pose(p_root);
	const Transform3D mid_pose = p_sk->get_bone_global_pose(p_mid);
	const Transform3D tip_pose = p_sk->get_bone_global_pose(p_tip);

	const Vector3 hip_pos = root_pose.origin;
	const Vector3 knee_pos = mid_pose.origin;
	const Vector3 foot_pos = tip_pose.origin;

	const float upper_len = hip_pos.distance_to(knee_pos);
	const float lower_len = knee_pos.distance_to(foot_pos);
	if (upper_len < 0.001f || lower_len < 0.001f) {
		return; // degenerate rig, bail rather than divide by ~0 below
	}
	const float chain_len = upper_len + lower_len;

	Vector3 to_target = target_local - hip_pos;
	float target_dist = to_target.length();
	if (target_dist < 0.001f) {
		return;
	}
	target_dist = MIN(target_dist, chain_len * 0.99f); // never ask for a fully straight limb - avoids a singularity/pop
	const Vector3 target_dir = to_target / target_dist;

	// law of cosines: angle at the root between the upper bone and the
	// root->target line
	const float a = upper_len, b = lower_len, c = target_dist;
	float cos_hip = (a * a + c * c - b * b) / (2.0f * a * c);
	cos_hip = CLAMP(cos_hip, -1.0f, 1.0f);
	const float hip_angle = Math::acos(cos_hip);

	// Bend axis via POLE VECTOR - the standard, industry-normal technique
	// for two-bone IK (same approach Unity/Unreal's two-bone IK
	// constraints use). FIX: previous versions derived the bend axis from
	// cross(upper_dir, lower_dir) - the angle BETWEEN the two bone
	// segments. That's fragile precisely when the segments are close to
	// collinear, which is MOST poses (standing, crouch, mid-stride) - the
	// cross product degenerates or gets noise-sensitive right when it
	// matters most, which is almost certainly why the leg looked
	// systematically stiff across every animation rather than just in
	// some edge case. A fixed reference-axis fallback doesn't fix this
	// either - it just replaces "sometimes wrong" with "wrong the same
	// way every time" if the reference doesn't happen to match this rig's
	// bend direction.
	//
	// Pole-vector fix: project the CURRENT ANIMATED knee position onto the
	// plane perpendicular to the hip->target line. That perpendicular
	// component directly encodes "which way the knee is already bending,"
	// independent of how close to straight the leg currently is - it
	// degenerates only in the genuinely rare case where the knee sits
	// almost exactly ON the hip->target line, which the fallback below
	// still handles.
	const Vector3 old_upper_dir = (knee_pos - hip_pos).normalized();
	const Vector3 old_lower_dir = (foot_pos - knee_pos).normalized();

	const Vector3 to_knee = knee_pos - hip_pos;
	Vector3 pole_dir = to_knee - target_dir * to_knee.dot(target_dir);
	if (pole_dir.length_squared() < 0.0001f) {
		// Knee is (almost) exactly on the hip->target line - fall back to
		// the foot's own perpendicular component instead of giving up
		// immediately, before resorting to an arbitrary constant.
		pole_dir = old_lower_dir - target_dir * old_lower_dir.dot(target_dir);
		if (pole_dir.length_squared() < 0.0001f) {
			pole_dir = Vector3(1.0f, 0.0f, 0.0f); // last-resort constant - genuinely ambiguous case, any consistent choice is fine here
		}
	}
	pole_dir.normalize();

	Vector3 bend_axis = target_dir.cross(pole_dir);
	if (bend_axis.length_squared() < 0.0001f) {
		bend_axis = Vector3(1.0f, 0.0f, 0.0f); // pole ended up parallel to target - shouldn't happen given the perpendicular construction above, but guard anyway
	}
	bend_axis.normalize();

	const Vector3 new_upper_dir = target_dir.rotated(bend_axis, hip_angle);
	const Vector3 new_knee_pos = hip_pos + new_upper_dir * upper_len;
	const Vector3 new_foot_pos = hip_pos + target_dir * target_dist;
	const Vector3 new_lower_dir = (new_foot_pos - new_knee_pos).normalized();

	Quaternion hip_delta_q(old_upper_dir, new_upper_dir); // skeleton-space delta
	Quaternion knee_delta_q(old_lower_dir, new_lower_dir); // skeleton-space delta
	if (p_alpha < 1.0f - kAlphaEpsilon) {
		hip_delta_q = Quaternion().slerp(hip_delta_q, p_alpha);
		knee_delta_q = Quaternion().slerp(knee_delta_q, p_alpha);
	}

	// FIX (the original space bug): set_bone_pose_rotation writes a
	// PARENT-LOCAL rotation, but hip_delta_q/knee_delta_q were derived from
	// directions in SKELETON-space. Composing a skeleton-space delta
	// directly onto a local rotation is only valid when the parent bone's
	// own skeleton-space orientation is identity - true at rest, false the
	// instant the character turns or the spine additive twists Hips (i.e.
	// almost always). Converting each delta into its bone's own
	// parent-local frame first - conjugating by the parent's current
	// skeleton-space orientation - makes this composition correct at any
	// facing/pose.
	const int root_parent_idx = p_sk->get_bone_parent(p_root);
	const Basis root_parent_global = (root_parent_idx >= 0)
			? p_sk->get_bone_global_pose(root_parent_idx).basis
			: Basis();
	const Basis hip_delta_basis(hip_delta_q);
	const Basis hip_local_delta = root_parent_global.inverse() * hip_delta_basis * root_parent_global;
	p_sk->set_bone_pose_rotation(p_root, hip_local_delta.get_rotation_quaternion() * p_sk->get_bone_pose_rotation(p_root));

	// Mid bone's parent IS the root bone - conjugate using root's NEW
	// (post-delta) skeleton-space orientation, not its pre-delta one,
	// since that's what mid is actually attached to once the hierarchy
	// re-evaluates this frame with root's just-written local rotation.
	const Basis mid_parent_global_new = hip_delta_basis * root_pose.basis;
	const Basis knee_delta_basis(knee_delta_q);
	const Basis knee_local_delta = mid_parent_global_new.inverse() * knee_delta_basis * mid_parent_global_new;
	p_sk->set_bone_pose_rotation(p_mid, knee_local_delta.get_rotation_quaternion() * p_sk->get_bone_pose_rotation(p_mid));
}
