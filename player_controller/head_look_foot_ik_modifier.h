#ifndef HEAD_LOOK_FOOT_IK_MODIFIER_H
#define HEAD_LOOK_FOOT_IK_MODIFIER_H

#include "core/string/string_name.h"
#include "scene/3d/skeleton_3d.h"
#include "scene/3d/skeleton_modifier_3d.h"

// Runs AFTER AnimationTree applies its pose each frame - that's the entire
// reason to use SkeletonModifier3D instead of overriding bones from
// PlayerController's own _process(): Skeleton3D guarantees modifiers run
// post-animation, pre-render, regardless of node process order, which a
// plain NOTIFICATION_PROCESS override cannot reliably guarantee. Requires
// Godot 4.3+.
//
// Must be added as a DIRECT CHILD of your Skeleton3D node in the scene tree
// (that's how Skeleton3D finds and calls modifiers). Bone name constants
// below match the rig you gave me (mixamorig1_...) - edit them if your rig
// differs.
//
// Four independent jobs, each gated by its own alpha/enable so a disabled
// job costs one float compare and nothing else per frame:
//
//  1. Head look - PlayerController computes an ALREADY-CLAMPED yaw (see
//     PlayerController::_rotate_mesh) plus raw camera pitch, and calls
//     set_look() once per frame. Applied as an ADDITIVE rotation on top of
//     whatever AnimationTree already wrote to the head bone - same
//     "layer on top of the base pose" approach ALS's own Look_*_Sweep
//     additive clips use, just done with a direct bone rotation instead of
//     a blended clip.
//
//  2. Foot IK - one downward raycast per foot from its current animated
//     world position. If it hits ground within foot_ray_length, an analytic
//     two-bone IK solve (law of cosines, see _apply_two_bone_ik) bends the
//     upper/lower leg bones so the foot actually lands on that point
//     instead of clipping into or floating above uneven ground.
//
//     NOTE: this is a foot-only solve - it does not add a hip/pelvis
//     vertical offset when both feet are on a slope or step, which real ALS
//     foot IK includes. Reasonable next addition, not included here.
//
//  3. Hand IK - port of the ALS AnimBP's "Hand IK" comment block (two
//     AnimGraphNode_TwoBoneIK nodes on hand_l/hand_r, alpha-gated by
//     Enable_HandIK_L/R curves). There is no animation-curve equivalent
//     exposed here, so PlayerController drives it directly with
//     set_hand_ik_target() - same "plain C++ call, not a Godot property"
//     philosophy as set_look(). Reuses the exact same _apply_two_bone_ik
//     solver as Foot IK (it's bone/target agnostic), just fed an explicit
//     world-space target instead of a raycast hit, and blended toward
//     identity by an alpha instead of always applying at full strength.
//
//  4. Spine rotation - port of the AnimBP's "Apply Aim Offsets or manual
//     spine rotation" ModifyBone chain: the same additive Rotator is
//     applied to Pelvis + spine_01/02/03 (this is what the source graph
//     actually does - all four bones read the same SpineRotation variable,
//     not a fraction each). Blended toward identity by an alpha, mirroring
//     the AnimBP's Enable_SpineRotation curve -> TwoWayBlend.
class HeadLookFootIkModifier : public SkeletonModifier3D {
	GDCLASS(HeadLookFootIkModifier, SkeletonModifier3D);

public:
	// NOTE: bone names use underscores (mixamorig1_Head), not the colon
	// convention (mixamorig1:Head) some Mixamo/Maya exports use - confirmed
	// against this rig's actual Skeleton3D via a runtime bone dump. If you
	// re-import with a different exporter/settings these may need updating
	// again - see bone_printer.gd for a quick way to re-check.
	static constexpr const char *BONE_HEAD = "mixamorig1_Head";
	static constexpr const char *BONE_HIPS = "mixamorig1_Hips"; // == AnimBP "Pelvis"
	static constexpr const char *BONE_L_UPLEG = "mixamorig1_LeftUpLeg";
	static constexpr const char *BONE_L_LEG = "mixamorig1_LeftLeg";
	static constexpr const char *BONE_L_FOOT = "mixamorig1_LeftFoot";
	static constexpr const char *BONE_R_UPLEG = "mixamorig1_RightUpLeg";
	static constexpr const char *BONE_R_LEG = "mixamorig1_RightLeg";
	static constexpr const char *BONE_R_FOOT = "mixamorig1_RightFoot";

	// spine_01/02/03 in the AnimBP -> mixamo Spine/Spine1/Spine2
	static constexpr const char *BONE_SPINE_1 = "mixamorig1_Spine";
	static constexpr const char *BONE_SPINE_2 = "mixamorig1_Spine1";
	static constexpr const char *BONE_SPINE_3 = "mixamorig1_Spine2";

	static constexpr const char *BONE_L_ARM = "mixamorig1_LeftArm";
	static constexpr const char *BONE_L_FOREARM = "mixamorig1_LeftForeArm";
	static constexpr const char *BONE_L_HAND = "mixamorig1_LeftHand";
	static constexpr const char *BONE_R_ARM = "mixamorig1_RightArm";
	static constexpr const char *BONE_R_FOREARM = "mixamorig1_RightForeArm";
	static constexpr const char *BONE_R_HAND = "mixamorig1_RightHand";

	// Called once per frame by PlayerController. p_yaw_deg/p_pitch_deg are
	// relative to the head bone's own rest orientation, already clamped by
	// the caller - this class does no clamping of its own.
	void set_look(float p_yaw_deg, float p_pitch_deg);

	// p_target_world: world-space position the hand should reach (e.g. a
	// weapon-grip socket or an IK target Node3D's global_position, sampled
	// by the caller). p_alpha in [0,1]; 0 costs nothing (early-out), values
	// below ~0.0001 are treated as fully off. Call every frame you want the
	// hand held there; stop calling (or pass alpha 0) to release it back to
	// the animated pose.
	void set_hand_ik_target(bool p_left, const Vector3 &p_target_world, float p_alpha);

	// p_euler_deg: additive rotation, degrees, applied identically to
	// Pelvis + all three spine bones (matches the AnimBP exactly - see
	// class comment). p_alpha in [0,1], same early-out behavior as above.
	void set_spine_rotation(const Vector3 &p_euler_deg, float p_alpha);

	void set_foot_ik_enabled(bool p_enabled) { _foot_ik_enabled = p_enabled; }
	bool get_foot_ik_enabled() const { return _foot_ik_enabled; }

	float get_foot_ray_length() const { return _foot_ray_length; }
	void set_foot_ray_length(float v) { _foot_ray_length = v; }
	// NEW: real ALS values, byte-exact from the AnimBP's CDO defaults -
	// replaces the old single symmetric _foot_ray_length (which used the
	// same distance both above and below the foot). Trace starts
	// _ik_trace_above_foot above the foot bone, searches down to
	// _ik_trace_below_foot below it. foot_height offsets the target so the
	// bone lands FootHeight above the actual ground hit (real ALS's foot
	// mesh sole sits that far below the bone origin), not clipping through.
	float get_ik_trace_above_foot() const { return _ik_trace_above_foot; }
	void set_ik_trace_above_foot(float v) { _ik_trace_above_foot = v; }
	float get_ik_trace_below_foot() const { return _ik_trace_below_foot; }
	void set_ik_trace_below_foot(float v) { _ik_trace_below_foot = v; }
	float get_foot_height() const { return _foot_height; }
	void set_foot_height(float v) { _foot_height = v; }

	float get_foot_offset_smoothing() const { return _foot_offset_smoothing; }
	void set_foot_offset_smoothing(float v) { _foot_offset_smoothing = v; }

	float get_max_foot_correction() const { return _max_foot_correction; }
	void set_max_foot_correction(float v) { _max_foot_correction = v; }

	// NEW: PlayerController passes its own physics RID here once in
	// _on_ready() (get_rid() on the CharacterBody3D) so the foot-IK
	// raycasts can exclude it. Without this, a downward ray starting at
	// foot height - right next to/inside the character's own capsule
	// collider - is very likely to hit that capsule instead of the actual
	// ground, producing a bogus target distance that can force the
	// two-bone solve toward full extension every frame regardless of what
	// the base animation is doing. This is almost certainly the actual
	// cause of legs reading as permanently stiff/straight.
	void set_self_rid(RID p_rid) { _self_rid = p_rid; }

	// NEW: which physics layers the foot-IK ground raycast will actually
	// hit. Defaults to layer 1 only - set this (or expose it and set it in
	// the Inspector) to whatever layer your GROUND/environment collision
	// is on, and make sure your player's CharacterBody3D AND any
	// RagdollController PhysicalBone3D colliders are on a DIFFERENT layer.
	// This is what actually makes self-collision structurally impossible,
	// rather than relying on excluding RIDs one at a time - a
	// RagdollController's PhysicalBone3D nodes each register their OWN
	// RID with the physics server, separate from the CharacterBody3D
	// root, so excluding only the root's RID (the previous fix) does
	// nothing for those - the leg raycast can still hit the character's
	// own physical-bone leg collider even with that exclude in place.
	void set_ground_collision_mask(uint32_t p_mask) { _ground_collision_mask = p_mask; }
	uint32_t get_ground_collision_mask() const { return _ground_collision_mask; }

protected:
	static void _bind_methods();
	void _process_modification(double p_delta) override;

public:
	bool has_process() const override { return true; }

	void set_curve_foot_lock(float p_lock_l, float p_lock_r) {
		_curve_lock_l = p_lock_l;
		_curve_lock_r = p_lock_r;
	}
	// NEW: real ALS Enable_FootIK_L/R animation curves (extracted per clip):
	// 0 = ground IK fully off (offsets cleared), 1 = fully on. Defaults to 1
	// so normal locomotion is unaffected; only the action montages ramp it.
	void set_curve_foot_ik_enable(float p_l, float p_r) {
		_curve_ik_enable_l = CLAMP(p_l, 0.0f, 1.0f);
		_curve_ik_enable_r = CLAMP(p_r, 0.0f, 1.0f);
	}

private:
	bool _cache_ready = false;
	int _bone_head = -1;
	int _bone_hips = -1;
	int _bone_l_upleg = -1, _bone_l_leg = -1, _bone_l_foot = -1;
	int _bone_r_upleg = -1, _bone_r_leg = -1, _bone_r_foot = -1;
	int _bone_spine1 = -1, _bone_spine2 = -1, _bone_spine3 = -1;
	int _bone_l_arm = -1, _bone_l_forearm = -1, _bone_l_hand = -1;
	int _bone_r_arm = -1, _bone_r_forearm = -1, _bone_r_hand = -1;

	bool _legs_valid = false; // both leg chains resolved -> foot IK usable
	bool _spine_valid = false; // pelvis + all 3 spine bones resolved
	bool _l_arm_valid = false;
	bool _r_arm_valid = false;

	float _look_yaw_deg = 0.0f;
	float _look_pitch_deg = 0.0f;

	bool _foot_ik_enabled = true;
	float _foot_ray_length = 0.5f;

	// NEW: real ALS byte-exact values (AnimBP CDO: IK_TraceDistanceAboveFoot
	// = 50cm, IK_TraceDistanceBelowFoot = 45cm, FootHeight = 13.5cm).
	// _foot_ray_length above is kept as a fallback/legacy field but no
	// longer used by the trace itself once these are wired in.
	float _ik_trace_above_foot = 0.5f;
	float _ik_trace_below_foot = 0.45f;
	float _foot_height = 0.135f;

	// NEW: per-foot ground-normal rotation offset (pitch/roll to match
	// slope) - real ALS applies this alongside the vertical position
	// offset; this modifier previously only did the position half.
	Quaternion _current_l_foot_rot_offset;
	Quaternion _current_r_foot_rot_offset;
	// Real ALS RInterpTo speed for the foot rotation offset, byte-exact
	// from SetFootOffsets (30.0) - was 15.0 (a guess matching the
	// position-offset field's default, which was itself superseded by the
	// real asymmetric 30/15 split, see kFootOffsetInterpSpeedDown/Up).
	float _foot_rot_offset_smoothing = 30.0f;

	// NEW: separate from _foot_ray_length (which is how far the raycast
	// SEARCHES for ground). This caps how large a correction the IK will
	// actually APPLY - a real leg can't fully straighten to plant a foot
	// on ground that's dropped away by a large curb/ledge without
	// crouching, so beyond this the foot is better left hovering slightly
	// than hyper-extended trying to reach it. Smaller than the ray length
	// on purpose.
	float _max_foot_correction = 0.2f;

	// NEW: ALS-style foot offset smoothing + shared pelvis drop, in place
	// of snapping each leg straight to the raycast hit every frame - see
	// _apply_foot_ik for why this is what actually removes the stiffness.
	float _foot_offset_smoothing = 15.0f; // 1/sec, FInterpTo-equivalent rate for each foot's target height
	float _pelvis_offset_smoothing = 10.0f; // 1/sec, slightly slower than the feet - matches ALS's calmer hip motion
	float _current_l_foot_offset = 0.0f; // smoothed (hit_y - animated_foot_y), NOT yet pelvis-adjusted
	float _current_r_foot_offset = 0.0f;
	float _current_pelvis_offset = 0.0f; // smoothed, clamped <= 0 - only ever drops the pelvis, never raises it

	Vector3 _hand_l_target_world;
	float _hand_l_alpha = 0.0f;
	Vector3 _hand_r_target_world;
	float _hand_r_alpha = 0.0f;

	Vector3 _spine_rotation_euler_deg;
	float _spine_rotation_alpha = 0.0f;

	void _cache_bones(Skeleton3D *p_sk);
	void _apply_head_look(Skeleton3D *p_sk);
	void _apply_foot_ik(Skeleton3D *p_sk, float p_dt);
	void _apply_hand_ik(Skeleton3D *p_sk);
	void _apply_spine_rotation(Skeleton3D *p_sk);

	// p_alpha blends the resulting rotation delta toward identity (0 = no
	// effect, 1 = full solve, matching Foot IK's implicit always-1.0 use).
	// Bone-agnostic on purpose - shared by Foot IK and Hand IK.
	// NEW: r_tip_parent_basis_after, if given, receives the MID bone's
	// resulting skeleton-space basis after the solve (the tip/foot bone's
	// actual parent) - lets a caller correctly compose an additional
	// rotation onto the tip bone afterward (see solve_foot's foot-rotation
	// composition), using the exact same parent-local conversion this
	// function already uses internally for hip/knee, instead of
	// duplicating that math or (wrongly) using the PRE-solve parent basis.
	void _apply_two_bone_ik(Skeleton3D *p_sk, int p_root, int p_mid, int p_tip,
			const Vector3 &p_target_world, float p_alpha = 1.0f, Basis *r_tip_parent_basis_after = nullptr,
			const Vector3 *p_pole_world = nullptr);
	// NEW: p_pole_world, if given, replaces the animated knee as the bend-plane
	// reference (real ALS's TwoBoneIK JointTarget - see solve_foot for how
	// it's built). Null keeps the old behavior, so Hand IK is unaffected.

	float _l_time_since_hit = 999.0f;
	float _r_time_since_hit = 999.0f;
	float _ground_grace_period = 0.15f; // seconds a foot still counts as "grounded" after its last real hit - covers normal stride swing phase

	float _stale_reset_time = 0.6f; // seconds - beyond this with no hit, stop holding and ease back toward the animated pose instead of freezing forever

	float _hips_base_local_y = 0.0f;
	bool _hips_base_cached = false;

	float _curve_ik_enable_l = 1.0f;
	float _curve_ik_enable_r = 1.0f;
	float _curve_lock_l = 0.0f;
	float _curve_lock_r = 0.0f;
	Vector3 _l_locked_world;
	Vector3 _r_locked_world;
	// NEW: real ALS's FootLock captures BOTH location and rotation - this
	// modifier previously only tracked position. Captured/compensated for
	// capsule rotation the exact same way as _l_locked_world/_r_locked_world.
	Quaternion _l_locked_world_rot;
	Quaternion _r_locked_world_rot;
	bool _l_curve_locked = false;
	bool _r_curve_locked = false;
	// NEW: continuous lock alpha (real ALS's CurrentFootLockAlpha), not a
	// binary threshold - see the hysteresis rule in _apply_foot_ik.
	float _l_lock_alpha = 0.0f;
	float _r_lock_alpha = 0.0f;
	// NEW: real ALS's SetFootLockOffsets compensates a locked foot for the
	// capsule's own movement/rotation SINCE LAST FRAME (incremental, not a
	// frozen world point) - without this, turning in place while a foot is
	// locked drags the foot around with the capsule instead of staying
	// visually planted. Tracks the skeleton's own transform each frame
	// this modifier runs, so the delta is always "since the last time we
	// looked," regardless of physics/process timing.
	Transform3D _last_skel_xform;
	bool _last_skel_xform_valid = false;

	RID _self_rid;
	uint32_t _ground_collision_mask = 1;
};

#endif // HEAD_LOOK_FOOT_IK_MODIFIER_H
