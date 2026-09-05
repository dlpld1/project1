#include "animation_driver.h"

#include "locomotion_math.h"

// index helper: Stance -> 0/1, matches the [2]-sized arrays above
static inline int stance_idx(Stance p_s) {
	return p_s == Stance::CROUCHING ? 1 : 0;
}

// Real ALS stride-blend curves, verified via UAssetAPI against
// StrideBlend_N_Walk.uasset / StrideBlend_N_Run.uasset. X is normalized
// 0..1 (current speed / that gait's max speed), Y is the stride blend
// weight fed into the nested WalkRun blend space's Y axis.
static Ref<Curve> build_stride_curve_walk() {
	Ref<Curve> c;
	c.instantiate();
	c->add_point(Vector2(0.0f, 0.2f));
	c->add_point(Vector2(0.3887f, 0.55f)); // 58.3/150.0
	int last = c->add_point(Vector2(1.0f, 1.0f));
	c->set_point_left_mode(last, Curve::TANGENT_LINEAR);
	return c;
}

static Ref<Curve> build_stride_curve_run() {
	Ref<Curve> c;
	c.instantiate();
	c->add_point(Vector2(0.0f, 0.2f));
	c->add_point(Vector2(0.4769f, 0.45f)); // 166.9/350.0
	int last = c->add_point(Vector2(1.0f, 1.0f));
	c->set_point_left_mode(last, Curve::TANGENT_LINEAR);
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
		case MotionState::LAND_LIGHT:
			return "LandLight";
		case MotionState::LAND_HEAVY:
			return "LandHeavy";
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
		case MotionState::LAND_LIGHT:
		case MotionState::LAND_HEAVY:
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

	_p_stand_walkrun_scale = StringName("parameters/Locomotion/StanceMachine/Stand_WalkRun/Scale/scale");
	_p_stand_sprint_scale = StringName("parameters/Locomotion/StanceMachine/Stand_Sprint/Scale/scale");
	_p_crouch_walk_scale = StringName("parameters/Locomotion/StanceMachine/Crouch_Walk/Scale/scale");

	_p_mantle_low_playback_path = StringName("parameters/Locomotion/MantleLow/playback");
	_p_getup_playback_path = StringName("parameters/Locomotion/GetUp/playback");
	_p_jump_blend_position = StringName("parameters/Locomotion/Jump/blend_position");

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
	// Look is always fully applied (real ALS doesn't gate this) - written
	// once here, never again.
	_tree->set(StringName("parameters/LeanDelta/sub_amount"), 1.0f);
	_tree->set(StringName("parameters/LookDelta/sub_amount"), 1.0f);
	_tree->set(StringName("parameters/LookAdd/add_amount"), 1.0f);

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
			name = _next_stop_is_right ? _sn_stop_r : _sn_stop_l;
			_next_stop_is_right = !_next_stop_is_right;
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
			const float walk_ratio = CLAMP(p_frame.speed / MAX(_walk_speed, 0.01f), 0.0f, 1.0f);
			const float run_ratio = CLAMP(p_frame.speed / MAX(_run_speed, 0.01f), 0.0f, 1.0f);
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
		}
	}




	if (p_frame.motion == MotionState::JUMP) {
		if (!_has_last_jump_blend_position || _blend_changed(_last_jump_blend_position, p_frame.blend_direction)) {
			_last_jump_blend_position = p_frame.blend_direction;
			_has_last_jump_blend_position = true;
			_tree->set(_p_jump_blend_position, p_frame.blend_direction);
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
	}
	if (motion_changed && p_frame.motion == MotionState::GET_UP) {
		if (_getup_playback.is_null()) {
			_getup_playback = _tree->get(_p_getup_playback_path);
		}
		if (_getup_playback.is_valid()) {
			_getup_playback->travel(p_frame.get_up_from_back ? _sn_back : _sn_front);
		}
	}

	if (p_frame.anim_speed > 0.01f) {
		StringName scale_path;
		if (p_frame.stance == Stance::STANDING) {
			// REWORKED: Stand_Walk/Stand_Run merged into one state, so
			// both motions now share _p_stand_walkrun_scale.
			if (p_frame.motion == MotionState::WALK || p_frame.motion == MotionState::RUN) {
				scale_path = _p_stand_walkrun_scale;
			} else if (p_frame.motion == MotionState::SPRINT) {
				scale_path = _p_stand_sprint_scale;
			}
		} else if (p_frame.motion == MotionState::WALK) {
			scale_path = _p_crouch_walk_scale;
		}
		if (scale_path != StringName()) {
			const float scale = CLAMP(p_frame.speed / p_frame.anim_speed, 0.25f, 2.5f);
			_tree->set(scale_path, scale);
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
