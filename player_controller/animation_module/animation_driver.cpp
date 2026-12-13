#include "animation_driver.h"

#include "locomotion_math.h"

#include "core/config/engine.h"

// index helper: Stance -> 0/1, matches the [2]-sized arrays above
static inline int stance_idx(Stance p_s) {
	return p_s == Stance::CROUCHING ? 1 : 0;
}

// Real ALS stride-blend curves, byte-exact from StrideBlend_N_Walk.uasset /
// StrideBlend_N_Run.uasset (keys AND tangents). The real curve X axis is
// absolute speed in cm/s with its last key at AnimatedWalkSpeed (150) /
// AnimatedRunSpeed (350), so X here is normalized by THOSE constants
// (kAnimatedWalkSpeed / kAnimatedRunSpeed), NOT by the movement walk/run speeds
// - the previous call sites divided by the movement speeds, a different
// normalization. Tangents are scaled by the domain to stay in value-per-
// normalized-x units. Godot's Curve evaluates segments as a Bezier with control
// points at tangent*dx/3 - the same construction UE uses - so exact tangents
// reproduce the real curve. Every segment is cubic (the last key's own linear
// flag only governs a segment after it, and there is none), so the old
// forced-linear final segment was also wrong.
static constexpr float kAnimatedWalkSpeed = 1.5f; // AnimBP CDO AnimatedWalkSpeed = 150 cm/s
static constexpr float kAnimatedRunSpeed = 3.5f; // AnimatedRunSpeed = 350
static constexpr float kAnimatedSprintSpeed = 6.0f; // AnimatedSprintSpeed = 600
static constexpr float kAnimatedCrouchSpeed = 1.5f; // AnimatedCrouchSpeed = 150
// Floor on the cycle play rate. The real formula clamps to [0, 3.0], but this port
// blends velocity as a VECTOR, so on a quick direction reversal the speed passes
// through ~0 while the move state stays Walk/Run - a play rate of 0 freezes the
// cycle for those frames (the "animation freezes when I change direction" bug).
// The old code used a 0.25 floor; kept here as a deliberate deviation.
static constexpr float kMinCyclePlayRate = 0.25f;

static Ref<Curve> build_stride_curve_walk() {
	Ref<Curve> c;
	c.instantiate();
	c->add_point(Vector2(0.000000f, 0.200000f), 0.000000f, 0.000000f); // t=0.000 cm/s
	c->add_point(Vector2(0.388667f, 0.550000f), 1.931898f, 1.931898f); // t=58.300 cm/s
	c->add_point(Vector2(1.000000f, 1.000000f), 0.000000f, 0.000000f); // t=150.000 cm/s
	return c;
}

static Ref<Curve> build_stride_curve_run() {
	Ref<Curve> c;
	c.instantiate();
	c->add_point(Vector2(0.000000f, 0.200000f), 0.000000f, 0.000000f); // t=0.000 cm/s
	c->add_point(Vector2(0.476857f, 0.450000f), 1.178002f, 1.178002f); // t=166.900 cm/s
	c->add_point(Vector2(1.000000f, 1.000000f), 0.000000f, 0.000000f); // t=350.000 cm/s
	return c;
}

const char *AnimationDriver::motion_state_debug_name(MotionState p_state) {
	switch (p_state) {
		case MotionState::IDLE:
			return "Idle";
		case MotionState::WALK:
			return "Walk";
		case MotionState::RUN:
			return "Run";
		case MotionState::SPRINT:
			return "Sprint";
		case MotionState::TURN_IN_PLACE:
			return "TurnInPlace";
		case MotionState::ROTATE:
			return "Rotate";
		case MotionState::JUMP:
			return "Jump";
		case MotionState::FALL:
			return "Fall";
		case MotionState::LAND:
			return "Land";
		case MotionState::LAND_ROLL:
			return "LandRoll";
		case MotionState::MANTLE_LOW:
			return "MantleLow";
		case MotionState::MANTLE_HIGH:
			return "MantleHigh";
		case MotionState::GET_UP:
			return "GetUp";
		case MotionState::RAGDOLL:
			return "Ragdoll";
	}
	return "Idle";
}

bool AnimationDriver::_is_root_level(MotionState p_state) {
	switch (p_state) {
		case MotionState::JUMP:
		case MotionState::FALL:
		case MotionState::LAND:
		case MotionState::LAND_ROLL:
		case MotionState::MANTLE_LOW:
		case MotionState::MANTLE_HIGH:
		case MotionState::GET_UP:
		case MotionState::RAGDOLL:
			return true;
		default:
			return false;
	}
}

// ── one-time setup - every StringName/property path the class will ever
// use is built HERE.
void AnimationDriver::bind(AnimationTree *p_tree) {
	_tree = p_tree;
	if (!_tree) {
		return;
	}

	// REWORKED: everything nests one level deeper under "Locomotion" now -
	// build_final_root() wraps the state machine in a BlendTree so the
	// Lean/Look additive layers can wrap its output. Every path below
	// gained a "Locomotion/" segment right after "parameters/" as a direct
	// result.
	_p_root_playback = StringName("parameters/Locomotion/playback");
	_p_stance_playback = StringName("parameters/Locomotion/StanceMachine/playback");

	static const char *branch_prefix[2] = { "Stand", "Crouch" };
	for (int s = 0; s < 2; s++) {
		_p_turn_playback_path[s] = StringName(vformat("parameters/Locomotion/StanceMachine/%s_TurnInPlace/playback", branch_prefix[s]));
	}

	// Nested WalkRun (Part 1) - now under "Locomotion/" too.
	_p_stand_walkrun_dir = StringName("parameters/Locomotion/StanceMachine/Stand_WalkRun/Source/blend_position");
	static const char *dir_names[6] = { "F", "B", "LF", "LB", "RF", "RB" };
	for (int d = 0; d < 6; d++) {
		_p_stand_walkrun_gait[d] = StringName(vformat(
				"parameters/Locomotion/StanceMachine/Stand_WalkRun/Source/%s/blend_position", dir_names[d]));
	}
	_p_crouch_walk_dir = StringName("parameters/Locomotion/StanceMachine/Crouch_Walk/Source/blend_position");
	{
		const char *crouch_dir_names[4] = { "F", "B", "L", "R" };
		for (int d = 0; d < 4; d++) {
			_p_crouch_walk_stride[d] = StringName(vformat(
					"parameters/Locomotion/StanceMachine/Crouch_Walk/Source/%s/blend_position", crouch_dir_names[d]));
		}
	}

	_p_stand_walkrun_scale = StringName("parameters/Locomotion/StanceMachine/Stand_WalkRun/Scale/scale");
	_p_stand_sprint_scale = StringName("parameters/Locomotion/StanceMachine/Stand_Sprint/Scale/scale");
	_p_crouch_walk_scale = StringName("parameters/Locomotion/StanceMachine/Crouch_Walk/Scale/scale");

	_p_mantle_low_playback_path = StringName("parameters/Locomotion/MantleLow/playback");
	_p_getup_playback_path = StringName("parameters/Locomotion/GetUp/playback");
	_p_jump_blend_position = StringName("parameters/Locomotion/Jump/blend_position");
	// Real ALS Fall graph blend amounts (see build_fall_blend_tree()) - same
	// Locomotion-nested path convention as Jump above.
	_p_fall_fast_amount = StringName("parameters/Locomotion/Fall/BlendFast/blend_amount");
	_p_fall_flail_amount = StringName("parameters/Locomotion/Fall/BlendFlail/blend_amount");
	_p_fall_land_amount = StringName("parameters/Locomotion/Fall/BlendLand/blend_amount");
	_p_fall_pred_amount = StringName("parameters/Locomotion/Fall/BlendPred/blend_amount");
	_p_land_blend_position = StringName("parameters/Locomotion/Land/blend_position");

	_p_pivot_position = StringName("parameters/PivotSource/Source/blend_position");
	// Fixed PlayRate=1.25, set once - never rewritten per-frame, same
	// pattern as LookAdd's add_amount=1.0.
	_tree->set(StringName("parameters/PivotSource/Scale/scale"), 1.25f);

	_p_pivot_amount = StringName("parameters/PivotAdd/add_amount");
	_last_pivot_position = Vector2();
	_last_pivot_amount = -1.0f;
	_tree->set(StringName("parameters/PivotDelta/sub_amount"), 1.0f);

	// NEW: Lean/Look additive layers - these are SIBLINGS of "Locomotion"
	// at the top level (see build_final_root()), so they do NOT get the
	// "Locomotion/" prefix everything above just gained.
	_p_lean_position = StringName("parameters/LeanSource/blend_position");
	_p_lean_amount = StringName("parameters/LeanAdd/add_amount");
	_p_look_pitch = StringName("parameters/LookSource/blend_position");
	_p_mantle_seek_lh = StringName("parameters/Locomotion/MantleLow/LH/Seek/seek_request");
	_p_mantle_seek_rh = StringName("parameters/Locomotion/MantleLow/RH/Seek/seek_request");
	_p_mantle_seek_high = StringName("parameters/Locomotion/MantleHigh/Source/Seek/seek_request");
	_p_look_seek[0] = StringName("parameters/LookSource/Down/Source/Seek/seek_request");
	_p_look_seek[1] = StringName("parameters/LookSource/Forward/Source/Seek/seek_request");
	_p_look_seek[2] = StringName("parameters/LookSource/Up/Source/Seek/seek_request");
	// Look is always fully applied (real ALS doesn't gate this) - written
	// once here, never again.
	_tree->set(StringName("parameters/LeanDelta/sub_amount"), 1.0f);
	_tree->set(StringName("parameters/LookDelta/sub_amount"), 1.0f);
	_tree->set(StringName("parameters/LookAdd/add_amount"), 1.0f);

	// NEW: falling lean - same sibling-of-Locomotion setup as Lean/Look
	// above.
	_p_fall_lean_position = StringName("parameters/FallLeanSource/blend_position");
	_p_fall_lean_amount = StringName("parameters/FallLeanAdd/add_amount");
	_tree->set(StringName("parameters/FallLeanDelta/sub_amount"), 1.0f);
	// Freeze the pre-landing pose clips (real graph: SequenceEvaluators at frame 0).
	_tree->set(StringName("parameters/Locomotion/Fall/LandHeavy/Scale/scale"), 0.0f);
	_tree->set(StringName("parameters/Locomotion/Fall/LandLight/Scale/scale"), 0.0f);
	// NEW: real ALS MantleHigh PlayRate (1.2x), byte-exact from
	// GetMantleAsset's literal struct values. MantleLow's is 1.0 (a no-op,
	// left at the wrap's default). Path assumes MantleHigh sits directly
	// under the same top-level machine as Fall/Land ("Locomotion") -
	// verify against your actual scene if this doesn't take effect.
	_tree->set(StringName("parameters/Locomotion/MantleHigh/Scale/scale"), 1.2f);

	for (uint8_t i = 0; i < 14; i++) {
		const String base = motion_state_debug_name((MotionState)i);
		if (_is_root_level((MotionState)i)) {
			_sn_state_names[0][i] = StringName(base);
			_sn_state_names[1][i] = StringName(base);
		} else {
			_sn_state_names[0][i] = StringName("Stand_" + base);
			_sn_state_names[1][i] = StringName("Crouch_" + base);
		}
	}
	// Part 1: WALK and RUN (Stand only) both resolve to the merged
	// "Stand_WalkRun" state.
	_sn_state_names[0][(uint8_t)MotionState::WALK] = StringName("Stand_WalkRun");
	_sn_state_names[0][(uint8_t)MotionState::RUN] = StringName("Stand_WalkRun");

	_sn_lh = StringName("LH");
	_sn_rh = StringName("RH");
	_sn_front = StringName("Front");
	_sn_back = StringName("Back");
	_sn_turn_bucket[0] = StringName("L90");
	_sn_turn_bucket[1] = StringName("L180");
	_sn_turn_bucket[2] = StringName("R90");
	_sn_turn_bucket[3] = StringName("R180");

	_sn_sprint_start = StringName("Stand_SprintStart");
	_sn_stop_l = StringName("Stand_StopL");
	_sn_stop_r = StringName("Stand_StopR");
	_next_stop_is_right = false;

	_stride_curve_walk = build_stride_curve_walk();
	_stride_curve_run = build_stride_curve_run();

	_first_update = true;
	_last_stance = Stance::STANDING;
	_last_motion = MotionState::IDLE;
	_root_playback = Ref<AnimationNodeStateMachinePlayback>();
	_stance_playback = Ref<AnimationNodeStateMachinePlayback>();
	_turn_playback[0] = Ref<AnimationNodeStateMachinePlayback>();
	_turn_playback[1] = Ref<AnimationNodeStateMachinePlayback>();
	_mantle_low_playback = Ref<AnimationNodeStateMachinePlayback>();
	_getup_playback = Ref<AnimationNodeStateMachinePlayback>();

	_last_stand_dir = Vector2();
	_last_stand_gait = Vector2();
	_last_crouch_dir = Vector2();
	_has_last_jump_blend_position = false;

	_last_lean_position = Vector2();
	_last_lean_amount = -1.0f;
	_last_look_pitch = 1e9f;
}

// small helper: true if a and b differ by more than a negligible amount -
// used to skip redundant Variant writes on blend_position properties.
static inline bool _blend_changed(const Vector2 &p_a, const Vector2 &p_b) {
	const float kEpsilon = 0.001f;
	return Math::abs(p_a.x - p_b.x) > kEpsilon || Math::abs(p_a.y - p_b.y) > kEpsilon;
}

// lazily fetched, then cached forever - avoids a property-system lookup on
// every is_current_motion() call during a one-shot
const Ref<AnimationNodeStateMachinePlayback> &AnimationDriver::_playback_for(MotionState p_state) const {
	if (_is_root_level(p_state)) {
		if (_root_playback.is_null()) {
			_root_playback = _tree->get(_p_root_playback);
		}
		return _root_playback;
	}
	// REWORKED: single unified playback now covers every non-root-level
	// state regardless of stance - no more per-branch playback array.
	if (_stance_playback.is_null()) {
		_stance_playback = _tree->get(_p_stance_playback);
	}
	return _stance_playback;
}

// ── per-frame update ──────────────────────────────────────────────────────────
void AnimationDriver::update(const LocomotionFrame &p_frame, float p_dt) {
	if (!_tree) {
		return;
	}

	const bool stance_changed = (p_frame.stance != _last_stance) || _first_update;
	const bool motion_changed = (p_frame.motion != _last_motion) || _first_update;
	const MotionState prev_motion = _last_motion; // captured BEFORE we overwrite it below
	const int s = stance_idx(p_frame.stance);
	_active_stance_idx = s;

	_last_stance = p_frame.stance;
	_last_motion = p_frame.motion;

	if (motion_changed) {
		_motion_elapsed = 0.0f;
	} else {
		_motion_elapsed += p_dt;
	}

	// REWORKED: this used to be TWO separate actions - travel the outer
	// machine to "Stand"/"Crouch", then (only if motion DIDN'T also change
	// this tick) separately resync the newly-active inner sub-machine to
	// the current motion, since Godot leaves a freshly-entered nested
	// machine with no active state in its bind pose otherwise (the old
	// "T-pose on crouch toggle" bug). Flattened, there is no separate inner
	// sub-machine anymore - a stance change and a motion change both just
	// mean "travel the ONE flat machine to the correctly-prefixed name for
	// the current motion," so they collapse into a single action. Whenever
	// EITHER changes, we travel once; if motion picks one of the special
	// redirect leaves (SprintStart/StopL/StopR) below, that overrides the
	// plain state name before the actual travel() call.
	if ((stance_changed || motion_changed) && !_is_root_level(p_frame.motion)) {
		StringName name = _sn_state_names[s][(uint8_t)p_frame.motion];

		// Redirect to the previously-unused SprintStart/StopL/StopR leaves
		// for specific transitions - see build_stance_machine() in
		// animation_tree_builder.cpp for how these are wired in.
		// PlayerController/LocomotionFrame are never told about this; as
		// far as they know they just requested WALK/RUN/SPRINT/IDLE like
		// always. Stand-branch only - no matching CLF_* clips exist for
		// either of these. Only applies when MOTION actually changed (a
		// pure stance change with the same motion, e.g. toggling crouch
		// while already Idle, should never redirect through a Stop/Sprint
		// windup clip).
		const bool stand_branch = p_frame.stance == Stance::STANDING;
		if (motion_changed && stand_branch && p_frame.motion == MotionState::SPRINT &&
				(prev_motion == MotionState::WALK || prev_motion == MotionState::RUN)) {
			name = _sn_sprint_start;
		} else if (motion_changed && stand_branch && p_frame.motion == MotionState::IDLE &&
				(prev_motion == MotionState::WALK || prev_motion == MotionState::RUN || prev_motion == MotionState::SPRINT)) {
			// NEW: real foot-phase (PlayerController::_left_foot_down(),
			// derived from each gait's actual AuthoredSyncMarkers) replaces
			// the old "just alternate every stop" heuristic. Stop_L_Down
			// plays when the LEFT foot is the one actually planted.
			name = p_frame.left_foot_down ? _sn_stop_l : _sn_stop_r;
		}

		print_line(vformat("[AnimationDriver] motion -> %s (stance=%s) blend=%s",
				name, p_frame.stance == Stance::CROUCHING ? "Crouch" : "Stand",
				p_frame.blend_direction));

		if (_stance_playback.is_null()) {
			_stance_playback = _tree->get(_p_stance_playback);
		}
		if (_stance_playback.is_valid()) {
			_stance_playback->travel(name);
		}
	} else if (motion_changed && _is_root_level(p_frame.motion)) {
		// Root-level states (Jump/Fall/Mantle/GetUp/Ragdoll) - completely
		// unaffected by the flattening, same as before.
		const StringName &name = _sn_state_names[s][(uint8_t)p_frame.motion];

		print_line(vformat("[AnimationDriver] motion -> %s (stance=%s) blend=%s",
				name, p_frame.stance == Stance::CROUCHING ? "Crouch" : "Stand",
				p_frame.blend_direction));

		if (_root_playback.is_null()) {
			_root_playback = _tree->get(_p_root_playback);
		}
		if (_root_playback.is_valid()) {
			_root_playback->travel(name);
		}
	}

	if (p_frame.motion == MotionState::WALK || p_frame.motion == MotionState::RUN) {
		if (s == 0) {
			if (_blend_changed(_last_stand_dir, p_frame.blend_direction)) {
				_last_stand_dir = p_frame.blend_direction;
				_tree->set(_p_stand_walkrun_dir, p_frame.blend_direction);
			}
			// Real ALS stride curves (verified via UAssetAPI) - normalized
			// speed-within-gait drives each curve, blended by the same
			// continuous gait ratio driving the X axis.
			const float walk_ratio = CLAMP(p_frame.speed / MAX(kAnimatedWalkSpeed, 0.01f), 0.0f, 1.0f);
			const float run_ratio = CLAMP(p_frame.speed / MAX(kAnimatedRunSpeed, 0.01f), 0.0f, 1.0f);
			const float stride_walk = _stride_curve_walk->sample_baked(walk_ratio);
			const float stride_run = _stride_curve_run->sample_baked(run_ratio);
			const float stride = Math::lerp(stride_walk, stride_run, p_frame.blend_gait);
			const Vector2 gait_stride(p_frame.blend_gait, stride);

			if (_blend_changed(_last_stand_gait, gait_stride)) {
				_last_stand_gait = gait_stride;
				for (int d = 0; d < 6; d++) {
					_tree->set(_p_stand_walkrun_gait[d], gait_stride);
				}
			}
		} else {
			if (_blend_changed(_last_crouch_dir, p_frame.blend_direction)) {
				_last_crouch_dir = p_frame.blend_direction;
				_tree->set(_p_crouch_walk_dir, p_frame.blend_direction);
			}
			// NEW: real ALS crouch stride-blend, same technique/curve as
			// standing (see build_crouch_movement_blend_space) - no
			// separate crouch stride curve asset exists, so this reuses
			// the same verified _stride_curve_walk, normalized by
			// kAnimatedWalkSpeed - confirmed: the AnimBP's StrideBlend_C_Walk variable
			// references the SAME StrideBlend_N_Walk asset, so crouch uses the walk curve
			// in absolute cm/s (this was _crouch_speed, a movement speed).
			const float crouch_ratio = CLAMP(p_frame.speed / kAnimatedWalkSpeed, 0.0f, 1.0f);
			const float crouch_stride = _stride_curve_walk->sample_baked(crouch_ratio);
			if (Math::abs(_last_crouch_stride - crouch_stride) > 0.001f) {
				_last_crouch_stride = crouch_stride;
				for (int d = 0; d < 4; d++) {
					_tree->set(_p_crouch_walk_stride[d], crouch_stride);
				}
			}
		}
	}

	if (p_frame.motion == MotionState::JUMP) {
		if (!_has_last_jump_blend_position || _blend_changed(_last_jump_blend_position, p_frame.blend_direction)) {
			_last_jump_blend_position = p_frame.blend_direction;
			_has_last_jump_blend_position = true;
			_tree->set(_p_jump_blend_position, p_frame.blend_direction);
		}
	}

	// ---- real ALS Fall graph (traced from the AnimBP's Fall state) ----
	// FallSpeed = vertical velocity in cm/s (negative while falling). Each blend is
	// a TwoWayBlend with its own AlphaScaleBiasClamp:
	//   FallLoop -> FallLoop_Fast : MapRange(FallSpeed, -1000..0   -> 1..0), smoothed @5
	//   ...      -> ALS_Flail     : MapRange(FallSpeed, -500..-3000 -> 0..1), smoothed @5
	//   Land_Heavy -> Land_Light  : MapRange(FallSpeed, -1000..-500 -> 0..1)
	//   fall pose -> land pose    : LandPrediction, smoothed 20 up / 5 down
	// Smoothing is FInterpTo (delta * clamp(dt*speed, 0, 1)) and RESETS whenever the
	// state isn't active - UE re-initializes the scale/bias/clamp when the node
	// becomes relevant again. This replaces a FallLoop/Fast blend space driven by a
	// guessed |vy| / _land_heavy_fall_speed ratio.
	if (p_frame.motion == MotionState::FALL) {
		const float v_cms = p_frame.fall_velocity * 100.0f;
		const float fast_t = CLAMP(-v_cms / 1000.0f, 0.0f, 1.0f);
		const float flail_t = CLAMP((-v_cms - 500.0f) / 2500.0f, 0.0f, 1.0f);
		const float pose_t = CLAMP((v_cms + 1000.0f) / 500.0f, 0.0f, 1.0f); // Heavy at <= -10 m/s, Light at >= -5 m/s
		const float pred_t = CLAMP(p_frame.land_prediction, 0.0f, 1.0f);
		_fall_fast_a += (fast_t - _fall_fast_a) * CLAMP(p_dt * 5.0f, 0.0f, 1.0f);
		_fall_flail_a += (flail_t - _fall_flail_a) * CLAMP(p_dt * 5.0f, 0.0f, 1.0f);
		_fall_pred_a += (pred_t - _fall_pred_a) * CLAMP(p_dt * (pred_t > _fall_pred_a ? 20.0f : 5.0f), 0.0f, 1.0f);
		_tree->set(_p_fall_fast_amount, _fall_fast_a);
		_tree->set(_p_fall_flail_amount, _fall_flail_a);
		_tree->set(_p_fall_land_amount, pose_t);
		_tree->set(_p_fall_pred_amount, _fall_pred_a);
	} else {
		_fall_fast_a = _fall_flail_a = _fall_pred_a = 0.0f;
	}
	// FIXED: the Land blend push used to sit INSIDE the FALL branch above, but
	// land_speed_ratio is only ever set on LAND frames - so it pushed 0 on every
	// FALL frame and the real touchdown value never reached the tree (the Land pose
	// was stuck on "Light"). It belongs on LAND frames.
	if (p_frame.motion == MotionState::LAND) {
		if (Math::abs(_last_land_speed_ratio - p_frame.land_speed_ratio) > 0.001f) {
			_last_land_speed_ratio = p_frame.land_speed_ratio;
			_tree->set(_p_land_blend_position, p_frame.land_speed_ratio);
		}
	}

	if (motion_changed && p_frame.motion == MotionState::TURN_IN_PLACE) {
		const TurnBucket bucket = classify_turn(p_frame.turn_delta_deg);
		if (bucket != TurnBucket::NONE) {
			if (_turn_playback[s].is_null()) {
				_turn_playback[s] = _tree->get(_p_turn_playback_path[s]);
			}
			if (_turn_playback[s].is_valid()) {
				_turn_playback[s]->travel(_sn_turn_bucket[(uint8_t)bucket - 1]);
			}
		}
	}
	if (motion_changed && p_frame.motion == MotionState::MANTLE_LOW) {
		if (_mantle_low_playback.is_null()) {
			_mantle_low_playback = _tree->get(_p_mantle_low_playback_path);
		}
		if (_mantle_low_playback.is_valid()) {
			_mantle_low_playback->travel(p_frame.mantle_use_right_hand ? _sn_rh : _sn_lh);
		}
		// Seek the chosen hand's clip to the height-dependent start time
		// (seconds) - see build_mantle_leaf.
		_tree->set(p_frame.mantle_use_right_hand ? _p_mantle_seek_rh : _p_mantle_seek_lh, p_frame.mantle_start_position_s);
	}
	if (motion_changed && p_frame.motion == MotionState::MANTLE_HIGH) {
		_tree->set(_p_mantle_seek_high, p_frame.mantle_start_position_s);
	}
	if (motion_changed && p_frame.motion == MotionState::GET_UP) {
		if (_getup_playback.is_null()) {
			_getup_playback = _tree->get(_p_getup_playback_path);
		}
		if (_getup_playback.is_valid()) {
			_getup_playback->travel(p_frame.get_up_from_back ? _sn_back : _sn_front);
		}
	}

	// REWORKED to the real ALS play-rate formulas (traced from
	// CalculateStandingPlayRate / CalculateCrouchingPlayRate):
	//   Standing: PlayRate = clamp( Lerp(Lerp(S/AnimWalk, S/AnimRun, clamp(W-1,0,1)),
	//                                    S/AnimSprint, clamp(W-2,0,1)) / StrideBlend / ScaleZ, 0, 3.0 )
	//   Crouching: PlayRate = clamp( S/AnimCrouch / StrideBlend / ScaleZ, 0, 2.0 )
	// where W = Weight_Gait, the per-clip gait tag (walk 1, run 2, sprint 3) read
	// from the BLENDED pose - here that is the blend space's own gait axis, so
	// W = 1 + blend_gait for walk/run and 3 for sprint. The divisors are the
	// AUTHORED animation speeds (150/350/600/150 cm/s), not the movement speeds.
	// The previous version used speed / anim_speed with anim_speed set equal to the
	// movement speed (play rate pinned near 1.0), had no stride term, and clamped to
	// 0.25-2.5. ScaleZ is the character mesh's world scale (frame.mesh_scale; 0.923 in the test scene).
	{
		StringName scale_path;
		float play_rate = 0.0f;
		const float speed = p_frame.speed;
		const float scale_z = MAX(p_frame.mesh_scale, 0.01f); // real ALS: / mesh component scale Z
		if (p_frame.stance == Stance::STANDING) {
			const float walk_stride = _stride_curve_walk->sample_baked(CLAMP(speed / kAnimatedWalkSpeed, 0.0f, 1.0f));
			const float run_stride = _stride_curve_run->sample_baked(CLAMP(speed / kAnimatedRunSpeed, 0.0f, 1.0f));
			// REWORKED: Stand_Walk/Stand_Run merged into one state, so
			// both motions share _p_stand_walkrun_scale.
			if (p_frame.motion == MotionState::WALK || p_frame.motion == MotionState::RUN) {
				scale_path = _p_stand_walkrun_scale;
				const float gait_a = CLAMP(p_frame.blend_gait, 0.0f, 1.0f); // clamp(Weight_Gait - 1, 0, 1); the sprint lerp is 0 here
				const float stride = Math::lerp(walk_stride, run_stride, gait_a);
				const float rate = Math::lerp(speed / kAnimatedWalkSpeed, speed / kAnimatedRunSpeed, gait_a);
				play_rate = CLAMP(rate / MAX(stride, 0.01f) / scale_z, 0.0f, 3.0f);
			} else if (p_frame.motion == MotionState::SPRINT) {
				scale_path = _p_stand_sprint_scale;
				// Weight_Gait = 3: both gait lerps saturate -> sprint rate, run stride curve.
				play_rate = CLAMP((speed / kAnimatedSprintSpeed) / MAX(run_stride, 0.01f) / scale_z, 0.0f, 3.0f);
			}
		} else if (p_frame.motion == MotionState::WALK) {
			scale_path = _p_crouch_walk_scale;
			const float crouch_stride = _stride_curve_walk->sample_baked(CLAMP(speed / kAnimatedWalkSpeed, 0.0f, 1.0f));
			play_rate = CLAMP((speed / kAnimatedCrouchSpeed) / MAX(crouch_stride, 0.01f) / scale_z, 0.0f, 2.0f);
		}
		if (scale_path != StringName()) {
			_tree->set(scale_path, MAX(play_rate, kMinCyclePlayRate));
			_dbg_rate = MAX(play_rate, kMinCyclePlayRate);
		}
	}

	if (_debug_log) {
		_dbg_acc += p_dt;
		if (_dbg_acc >= 0.05f) {
			_dbg_acc = 0.0f;
			print_line(vformat("[anim dbg] f=%d motion=%s speed=%.2f gait=%.2f rate=%.2f leaf=%s dir=(%.2f, %.2f)",
					(int)Engine::get_singleton()->get_physics_frames(), motion_state_debug_name(p_frame.motion), p_frame.speed,
					p_frame.blend_gait, _dbg_rate, String(get_current_stance_leaf()), p_frame.blend_direction.x, p_frame.blend_direction.y));
		}
	}

	_first_update = false;
}

bool AnimationDriver::is_current_motion(MotionState p_state) const {
	if (!_tree) {
		return false;
	}
	const Ref<AnimationNodeStateMachinePlayback> &pb = _playback_for(p_state);
	if (pb.is_null()) {
		return false;
	}
	return pb->get_current_node() == _sn_state_names[stance_idx(_last_stance)][(uint8_t)p_state];
}

Vector3 AnimationDriver::consume_root_motion_position() const {
	return _tree ? _tree->get_root_motion_position() : Vector3();
}

Quaternion AnimationDriver::consume_root_motion_rotation() const {
	return _tree ? _tree->get_root_motion_rotation() : Quaternion();
}
// NEW: Lean additive layer - called separately from
// PlayerController::_rotate_mesh(), not from update() (lean is computed
// there each frame, independent of LocomotionFrame).
void AnimationDriver::set_lean(float p_lr, float p_fb, float p_alpha) {
	if (!_tree) {
		return;
	}
	const Vector2 pos(CLAMP(p_lr, -1.0f, 1.0f), CLAMP(p_fb, -1.0f, 1.0f));
	if (_blend_changed(_last_lean_position, pos)) {
		_last_lean_position = pos;
		_tree->set(_p_lean_position, pos);
	}
	if (Math::abs(_last_lean_amount - p_alpha) > 0.001f) {
		_last_lean_amount = p_alpha;
		_tree->set(_p_lean_amount, p_alpha);
	}
}

// NEW: falling directional lean (see build_falling_lean_blend_space()) -
// identical shape to set_lean(), separate call/parameters since it's a
// separate additive layer driven by air velocity, not ground movement.
void AnimationDriver::set_fall_lean(float p_lr, float p_fb, float p_alpha) {
	if (!_tree) {
		return;
	}
	const Vector2 pos(CLAMP(p_lr, -1.0f, 1.0f), CLAMP(p_fb, -1.0f, 1.0f));
	if (_blend_changed(_last_fall_lean_position, pos)) {
		_last_fall_lean_position = pos;
		_tree->set(_p_fall_lean_position, pos);
	}
	if (Math::abs(_last_fall_lean_amount - p_alpha) > 0.001f) {
		_last_fall_lean_amount = p_alpha;
		_tree->set(_p_fall_lean_amount, p_alpha);
	}
}

// NEW: Look additive layer (pitch only - see build_look_blend_space()).
void AnimationDriver::set_look_pitch(float p_pitch_deg) {
	if (!_tree) {
		return;
	}
	const float clamped = CLAMP(p_pitch_deg, -90.0f, 90.0f);
	if (Math::abs(_last_look_pitch - clamped) > 0.05f) {
		_last_look_pitch = clamped;
		_tree->set(_p_look_pitch, clamped);
	}
}

// NEW: real ALS's horizontal look-sweep scrub, confirmed from the actual
// AnimBP (a BlendSpaceEvaluator's explicit NormalizedTime input). Real ALS
// uses 3 overlapping states (Left/Right/Forward) to avoid a pop exactly at
// the +-180 deg wrap boundary - that part's NOT replicated here (would need
// unknown transition thresholds); this uses ForwardYawTime's own confirmed
// formula alone, covering the full range directly. Simplification, not
// fabrication - the formula itself is real, just applied without the
// wrap-avoidance bucketing.
void AnimationDriver::set_look_yaw_time(float p_time_01) {
	if (!_tree) {
		return;
	}
	const float clamped = CLAMP(p_time_01, 0.0f, 1.0f);
	for (int i = 0; i < 3; i++) {
		_tree->set(_p_look_seek[i], clamped);
	}
}

void AnimationDriver::set_pivot(const Vector2 &p_dir, float p_amount) {
	if (!_tree) {
		return;
	}
	const Vector2 dir(CLAMP(p_dir.x, -1.0f, 1.0f), CLAMP(p_dir.y, -1.0f, 1.0f));
	if (_blend_changed(_last_pivot_position, dir)) {
		_last_pivot_position = dir;
		_tree->set(_p_pivot_position, dir);
	}
	const float amount = CLAMP(p_amount, 0.0f, 1.0f);
	if (Math::abs(_last_pivot_amount - amount) > 0.001f) {
		_last_pivot_amount = amount;
		_tree->set(_p_pivot_amount, amount);
	}
}
