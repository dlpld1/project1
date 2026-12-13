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
// Real ALS SetFootOffsets VInterpTo speeds, byte-exact literals traced from
// the actual graph (see the branch comment where they're used): feet drop
// at 30.0 and rise at 15.0. Unit-independent (exponential approach).
constexpr float kFootOffsetInterpSpeedDown = 30.0f;
constexpr float kFootOffsetInterpSpeedUp = 15.0f;
// Real ALS SetPelvisIKOffset VInterpTo speeds (byte-exact literals).
constexpr float kPelvisInterpSpeedRising = 10.0f;
constexpr float kPelvisInterpSpeedLowering = 15.0f;
// Real ALS ResetIKOffsets: every interp in that graph is 15.0 (byte-exact).
constexpr float kResetIKOffsetsInterpSpeed = 15.0f;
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

	// NEW: real ALS curve-driven foot lock, now matching the actual
	// SetFootLocking algorithm (traced from source) instead of a binary
	// >0.5 threshold snap:
	//   - Lock alpha only UPDATES when the new curve value is LESS than
	//     the current alpha, or the new value is >= 1 (a foot can blend
	//     OUT of a lock or SNAP INTO one, never gradually blend in - real
	//     ALS's own comment on this).
	//   - The instant the curve hits 1.0, capture the lock point fresh.
	//   - While locked (alpha > 0), compensate for capsule movement/
	//     rotation SINCE LAST FRAME (SetFootLockOffsets) instead of
	//     freezing one world point forever - so turning in place doesn't
	//     drag the locked foot around with the capsule.
	const Transform3D cur_skel_xform = p_sk->get_global_transform();
	if (_last_skel_xform_valid && (_l_curve_locked || _r_curve_locked)) {
		const Transform3D delta = cur_skel_xform * _last_skel_xform.affine_inverse();
		const Quaternion delta_rot = delta.basis.get_rotation_quaternion();
		if (_l_curve_locked) {
			_l_locked_world = delta.xform(_l_locked_world);
			_l_locked_world_rot = (delta_rot * _l_locked_world_rot).normalized();
		}
		if (_r_curve_locked) {
			_r_locked_world = delta.xform(_r_locked_world);
			_r_locked_world_rot = (delta_rot * _r_locked_world_rot).normalized();
		}
	}
	_last_skel_xform = cur_skel_xform;
	_last_skel_xform_valid = true;

	auto update_lock_alpha = [](float p_curve_value, float p_current_alpha) -> float {
		if (p_curve_value < p_current_alpha || p_curve_value >= 1.0f - kAlphaEpsilon) {
			return p_curve_value;
		}
		return p_current_alpha; // hold - real ALS never blends INTO a lock gradually
	};
	const float l_new_alpha = update_lock_alpha(_curve_lock_l, _l_lock_alpha);
	const float r_new_alpha = update_lock_alpha(_curve_lock_r, _r_lock_alpha);

	const Transform3D l_foot_xform_now = skel_xform * p_sk->get_bone_global_pose(_bone_l_foot);
	const Transform3D r_foot_xform_now = skel_xform * p_sk->get_bone_global_pose(_bone_r_foot);
	const Vector3 l_foot_world_now = l_foot_xform_now.origin;
	const Vector3 r_foot_world_now = r_foot_xform_now.origin;

	if (l_new_alpha >= 1.0f - kAlphaEpsilon && _l_lock_alpha < 1.0f - kAlphaEpsilon) {
		_l_locked_world = l_foot_world_now; // just snapped to a fresh lock
		_l_locked_world_rot = l_foot_xform_now.basis.get_rotation_quaternion();
	}
	if (r_new_alpha >= 1.0f - kAlphaEpsilon && _r_lock_alpha < 1.0f - kAlphaEpsilon) {
		_r_locked_world = r_foot_world_now;
		_r_locked_world_rot = r_foot_xform_now.basis.get_rotation_quaternion();
	}
	_l_lock_alpha = l_new_alpha;
	_r_lock_alpha = r_new_alpha;
	_l_curve_locked = _l_lock_alpha > kAlphaEpsilon;
	_r_curve_locked = _r_lock_alpha > kAlphaEpsilon;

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
	auto sample_offset = [&](int p_foot, float &r_current, Quaternion &r_current_rot, float &r_time_since_hit, bool &r_hit_out, const char *p_label, float p_enable) {
		// Real SetFootOffsets: "only update Foot IK offset values if the Foot IK
		// curve has weight - if it equals 0, clear the offset values."
		if (p_enable <= kAlphaEpsilon) {
			r_current = 0.0f;
			r_current_rot = Quaternion();
			r_hit_out = false;
			return;
		}
		const Vector3 foot_world = (skel_xform * p_sk->get_bone_global_pose(p_foot)).origin;

		// NEW: real ALS asymmetric trace distances (byte-exact from the
		// AnimBP CDO), replacing the old single _foot_ray_length used both
		// directions.
		PhysicsDirectSpaceState3D::RayParameters params;
		// FIXED to the real SetFootOffsets: the trace runs VERTICALLY THROUGH THE ROOT
		// PLANE at the foot's X/Z (IKFootFloorLocation = (foot.x, root.z, foot.z)), from
		// +IK_TraceDistanceAboveFoot to -IK_TraceDistanceBelowFoot around that plane -
		// NOT from the foot bone's current height (the old version traced from the
		// bone, so the swing foot's height leaked into the result). The skeleton
		// origin plays the role of ALS's ik_foot_root: this skeleton has no such bone.
		const float root_y = skel_xform.origin.y;
		params.from = Vector3(foot_world.x, root_y + _ik_trace_above_foot, foot_world.z);
		params.to = Vector3(foot_world.x, root_y - _ik_trace_below_foot, foot_world.z);
		params.collision_mask = _ground_collision_mask;
		if (_self_rid.is_valid()) {
			params.exclude.insert(_self_rid);
		}

		PhysicsDirectSpaceState3D::RayResult result;
		const bool hit = space->intersect_ray(params, result);
		r_hit_out = hit;

		if (hit) {
			r_time_since_hit = 0.0f;
			// NEW: FootHeight - the bone should land this far ABOVE the
			// actual ground hit (real ALS's foot mesh sole sits that far
			// below the bone origin), not clip through it.
			// Real formula: (ImpactPoint + Normal*FootHeight) - (FloorPoint + Up*FootHeight)
			// = (ImpactPoint - FloorPoint) + FootHeight*(Normal - Up). Exactly 0 on flat
			// ground at the root plane. The previous version measured against the foot
			// BONE and added the full FootHeight, which lifted the feet ~4-5 cm on flat
			// ground (squatting the legs). Vertical component only: the real offset is a
			// vector whose X/Z part (FootHeight*Normal.xz, a few cm on slopes) isn't ported.
			float raw_offset = (result.position.y - root_y) + _foot_height * (result.normal.y - 1.0f);
			raw_offset = CLAMP(raw_offset, -_max_foot_correction, _max_foot_correction);
			// NEW: real ALS asymmetric VInterpTo, traced from the actual
			// SetFootOffsets graph: a Greater(CurrentOffset, Target) branch
			// picks the speed - offset ABOVE target (foot moving DOWN) uses
			// 30.0, offset at/below target (foot moving UP) uses 15.0.
			// Feet drop fast and rise slower. Also a different SHAPE than
			// the previous move_toward (a constant linear rate): VInterpTo
			// is an exponential approach, delta = (target - current) *
			// clamp(dt * speed, 0, 1) - proportional to remaining distance,
			// not a fixed units/sec. Units-independent, so the real values
			// (authored in cm) transfer to meters unchanged.
			const float interp_speed = (r_current > raw_offset) ? kFootOffsetInterpSpeedDown : kFootOffsetInterpSpeedUp;
			r_current += (raw_offset - r_current) * CLAMP(p_dt * interp_speed, 0.0f, 1.0f);

			// NEW: rotation offset from the ground normal (pitch/roll to
			// match slope) - real ALS applies this alongside the vertical
			// position offset; previously this modifier only did position.
			const Vector3 up = Vector3(0.0f, 1.0f, 0.0f);
			Vector3 normal = result.normal;
			if (normal.length_squared() < 0.0001f) {
				normal = up;
			}
			normal.normalize();
			const Quaternion target_rot(up, normal); // shortest-arc rotation from world-up to the ground normal
			r_current_rot = r_current_rot.slerp(target_rot, MIN(1.0f, _foot_rot_offset_smoothing * p_dt));
		} else {
			r_time_since_hit += p_dt;
			if (r_time_since_hit > _stale_reset_time) {
				// Gone too long with no real ground data - stop holding,
				// ease back toward the animated pose instead of staying
				// frozen forever.
				// Real ALS ResetIKOffsets rate: every VInterpTo/RInterpTo in
				// that graph uses 15.0 (byte-exact), exponential approach to
				// zero. The TRIGGER here is still this modifier's own
				// no-ground-hit heuristic, not ALS's MovementState==InAir
				// switch - this class has no movement-state input.
				const float reset_t = CLAMP(p_dt * kResetIKOffsetsInterpSpeed, 0.0f, 1.0f);
				r_current += (0.0f - r_current) * reset_t;
				r_current_rot = r_current_rot.slerp(Quaternion(), reset_t);
			}
			// else: brief miss, hold r_current/r_current_rot unchanged - normal flight phase.
		}
	};

	sample_offset(_bone_l_foot, _current_l_foot_offset, _current_l_foot_rot_offset, _l_time_since_hit, l_hit, "L", _curve_ik_enable_l);
	sample_offset(_bone_r_foot, _current_r_foot_offset, _current_r_foot_rot_offset, _r_time_since_hit, r_hit, "R", _curve_ik_enable_r);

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
	// Real ALS SetPelvisIKOffset, traced from the actual graph: a
	// Greater(PelvisTarget, PelvisOffset) branch picks the VInterpTo
	// speed - target ABOVE current (pelvis rising) = 10.0, otherwise
	// (lowering) = 15.0. Same lower-faster-than-rise pattern as the feet,
	// and the same exponential shape (replacing the old constant-rate
	// move_toward). Byte-exact literals.
	// Real SetPelvisIKOffset: PelvisAlpha = average of both feet's Enable_FootIK
	// curve weights; if it is 0 the offset is cleared instead of smoothed.
	const float pelvis_alpha = (_curve_ik_enable_l + _curve_ik_enable_r) * 0.5f;
	if (pelvis_alpha <= kAlphaEpsilon) {
		_current_pelvis_offset = 0.0f;
	} else {
		const float pelvis_speed = (pelvis_target > _current_pelvis_offset) ? kPelvisInterpSpeedRising : kPelvisInterpSpeedLowering;
		_current_pelvis_offset += (pelvis_target - _current_pelvis_offset) * CLAMP(p_dt * pelvis_speed, 0.0f, 1.0f);
	}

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

	// Real ALS knee-target offsets, byte-exact from the Foot IK graph's "Modify
	// Knee Targets" ModifyBone nodes: (X=20, Y=30, Z=0) cm on the left and
	// (X=-20, Y=-30, Z=0) cm on the right, additive in bone space on the
	// "VB ik_knee_target" virtual bones. The literal axes depend on the UE
	// mannequin's mirrored ik_foot bone orientation and can't be mapped onto
	// this skeleton, so the MAGNITUDES are real but the DIRECTION is an
	// interpretation: the symmetric design intent, 0.30 m forward + 0.20 m
	// outward (away from the midline) for both legs.
	constexpr float kKneeTargetForward = 0.30f;
	constexpr float kKneeTargetOutward = 0.20f;
	// FIXED: character axes now come from the HIP BONES, not the skeleton node's
	// basis. The previous version assumed forward = -skeleton Z and right =
	// skeleton X, but this project's Skeleton3D is rotated 180 deg about Y (the
	// Mixamo model faces +Z in its own space), so both were INVERTED: the knee
	// pole was pushed backward and inward on both legs - criss-crossed legs.
	// right = left hip -> right hip, flattened; forward = up x right (Godot,
	// Y up: right = +X gives forward = -Z). Independent of any node transform.
	const Vector3 l_hip_world = (skel_xform * p_sk->get_bone_global_pose(_bone_l_upleg)).origin;
	const Vector3 r_hip_world = (skel_xform * p_sk->get_bone_global_pose(_bone_r_upleg)).origin;
	Vector3 char_right = r_hip_world - l_hip_world;
	char_right.y = 0.0f;
	char_right = char_right.length_squared() > 0.000001f ? char_right.normalized() : Vector3(1.0f, 0.0f, 0.0f);
	Vector3 char_forward = Vector3(0.0f, 1.0f, 0.0f).cross(char_right);
	char_forward = char_forward.length_squared() > 0.000001f ? char_forward.normalized() : Vector3(0.0f, 0.0f, -1.0f);

	auto solve_foot = [&](int p_upleg, int p_leg, int p_foot, float p_smoothed_offset,
							  const Quaternion &p_rot_offset, bool p_hit, float p_lock_alpha_raw,
							  const Vector3 &p_locked_world, const Quaternion &p_locked_world_rot,
							  float p_outward_sign, float p_enable) {
		// The stored lock alpha can legitimately be NEGATIVE: several clips (CLF turn
		// clips, Transition_L/R) key FootLock down to -1.0, and the real hysteresis
		// latches that as "unlocked until the curve next hits 1". ModifyBone treats a
		// non-positive alpha as irrelevant, so clamp before it becomes a lerp weight
		// (a raw negative would EXTRAPOLATE away from the lock point).
		const float p_lock_alpha = CLAMP(p_lock_alpha_raw, 0.0f, 1.0f);
		if (p_lock_alpha <= kAlphaEpsilon && !p_hit) {
			return;
		}
		const Transform3D foot_xform = skel_xform * p_sk->get_bone_global_pose(p_foot);
		const Vector3 foot_world = foot_xform.origin;
		const Quaternion animated_world_rot = foot_xform.basis.get_rotation_quaternion();

		// Sequential composition matching real ALS's ModifyBone chain: Step 1
		// (FootLock, Replace + alpha) lerps toward the ABSOLUTE locked
		// transform; Step 2 (FootOffset) then adds the ground correction.
		const Vector3 step1_pos = foot_world.lerp(p_locked_world, p_lock_alpha);
		const Quaternion step1_rot = animated_world_rot.slerp(p_locked_world_rot, p_lock_alpha);

		Vector3 final_target = step1_pos;
		// Additive layers scale by the Enable_FootIK curve (ModifyBone alpha).
		final_target.y += (p_smoothed_offset * p_enable - _current_pelvis_offset);

		// FIXED: the real foot-offset ModifyBone is Additive in WORLD space
		// (RotationMode=BMM_Additive, RotationSpace=BCS_WorldSpace). The ground
		// tilt (p_rot_offset) is a world-space delta, so it must be
		// PRE-multiplied (delta * current). The previous pass post-multiplied,
		// which applied it in the foot's local frame instead.
		const Quaternion final_world_rot = (Quaternion().slerp(p_rot_offset, p_enable) * step1_rot).normalized();

		// NEW: real ALS knee pole (TwoBoneIK JointTarget). "VB ik_knee_target"
		// has source=ik_foot, target=calf: the animated knee position expressed
		// RELATIVE TO THE FOOT and rigidly carried with it. It is a child of
		// ik_foot (the lock layer), NOT of the Offset virtual bone, so it follows
		// step1 only - not the ground height offset or slope tilt. A locked foot
		// that rotates relative to the body therefore drags its knee direction
		// with it; the old solver took the pole from the body-relative animated
		// knee, so knees kept pointing body-forward while the feet turned away.
		// Must be read BEFORE the solve moves the leg bones.
		const Vector3 knee_anim_world = (skel_xform * p_sk->get_bone_global_pose(p_leg)).origin;
		const Quaternion animated_world_rot_inv = animated_world_rot.inverse();
		const Vector3 knee_rel_foot = animated_world_rot_inv.xform(knee_anim_world - foot_world);
		const Vector3 offset_world_anim = char_forward * kKneeTargetForward + char_right * (p_outward_sign * kKneeTargetOutward);
		const Vector3 offset_in_foot = animated_world_rot_inv.xform(offset_world_anim) * p_enable;
		const Vector3 pole_world = step1_pos + step1_rot.xform(knee_rel_foot + offset_in_foot);

		Basis leg_basis_after;
		_apply_two_bone_ik(p_sk, p_upleg, p_leg, p_foot, final_target, 1.0f, &leg_basis_after, &pole_world);

		// World rotation -> LOCAL bone rotation via the leg's actual
		// POST-solve orientation (leg_basis_after).
		const Basis parent_global_now = skel_xform.basis * leg_basis_after;
		const Basis foot_local_basis = parent_global_now.inverse() * Basis(final_world_rot);
		p_sk->set_bone_pose_rotation(p_foot, foot_local_basis.get_rotation_quaternion());
	};
	// outward sign: left foot's outward is -right, right foot's is +right.
	solve_foot(_bone_l_upleg, _bone_l_leg, _bone_l_foot, _current_l_foot_offset, _current_l_foot_rot_offset, l_hit, _l_lock_alpha, _l_locked_world, _l_locked_world_rot, -1.0f, _curve_ik_enable_l);
	solve_foot(_bone_r_upleg, _bone_r_leg, _bone_r_foot, _current_r_foot_offset, _current_r_foot_rot_offset, r_hit, _r_lock_alpha, _r_locked_world, _r_locked_world_rot, 1.0f, _curve_ik_enable_r);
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
// ModifyBone chain. CORRECTED comment (this one was stale/wrong): the real
// source does divide - UpdateAimingValues computes
// "SpineRotation = AimingYawAngle / NumSpineAndPelvisBones" ONCE, then every
// ModifyBone reads that SAME already-divided value. The call site in
// PlayerController (kSpineChainBoneCount = 4.0f, matching Hips+Spine1+
// Spine2+Spine3 = "spine+pelvis bones" exactly) already does this divide
// correctly - this function just applies the same divided value to all four
// bones, which is the right behavior, confirmed against the real source.
// Blended toward identity by _spine_rotation_alpha, mirroring the AnimBP's
// Enable_SpineRotation curve -> TwoWayBlend. Builds the delta quaternion
// ONCE per frame and reuses it for all four bones.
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
		const Vector3 &p_target_world, float p_alpha, Basis *r_tip_parent_basis_after,
		const Vector3 *p_pole_world) {
	if (r_tip_parent_basis_after) {
		// Safe default for every early-return below: no correction applied
		// this call, so the mid bone's basis is just whatever it already
		// animated to - correct starting point for a caller composing a
		// tip-bone rotation regardless of whether this solve actually ran.
		*r_tip_parent_basis_after = p_sk->get_bone_global_pose(p_mid).basis;
	}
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

	// NEW: an explicit pole (ALS's JointTarget virtual bone) replaces the animated
	// knee as the bend-plane reference. old_upper_dir above still uses the REAL
	// knee - the delta rotation must start from where the bones actually are.
	const Vector3 pole_ref = p_pole_world ? skel_xform.affine_inverse().xform(*p_pole_world) : knee_pos;
	const Vector3 to_knee = pole_ref - hip_pos;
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

	if (r_tip_parent_basis_after) {
		// mid's own resulting skeleton-space basis, now that its rotation
		// has actually been written above - this is p_tip's real parent
		// basis for this frame.
		*r_tip_parent_basis_after = knee_delta_basis * mid_parent_global_new;
	}
}
