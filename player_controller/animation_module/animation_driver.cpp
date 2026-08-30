#include "animation_driver.h"

#include "locomotion_math.h"

// index helper: Stance -> 0/1, matches the [2]-sized arrays above
static inline int stance_idx(Stance p_s) {
	return p_s == Stance::CROUCHING ? 1 : 0;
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
// use is built HERE. NOTE: AnimationNodeStateMachine has no settable
// "transition_request" property in Godot 4 (that was a 3.x pattern) - the
// previous version of this file wrote to that path via _tree->set(), which
// is a silent no-op on an unknown property. Every transition now goes
// through a cached AnimationNodeStateMachinePlayback + travel() instead.
void AnimationDriver::bind(AnimationTree *p_tree) {
	_tree = p_tree;
	if (!_tree) {
		return;
	}

	_p_root_playback = StringName("parameters/playback");
	_p_stance_playback = StringName("parameters/StanceMachine/playback");

	static const char *branch_names[2] = { "Stand", "Crouch" };
	static const char *gait_names[2] = { "Walk", "Run" };
	for (int s = 0; s < 2; s++) {
		_p_motion_playback_path[s] = StringName(vformat("parameters/StanceMachine/%s/playback", branch_names[s]));
		_p_turn_playback_path[s] = StringName(vformat("parameters/StanceMachine/%s/TurnInPlace/playback", branch_names[s]));
		for (int g = 0; g < 2; g++) {
			// FIX: Walk/Run are now wrapped in a BlendTree by
			// wrap_with_time_scale() (see animation_tree_builder.cpp), so
			// the actual BlendSpace2D lives one level deeper, under a
			// sub-node named "Source" - without "/Source" here this path
			// would point at nothing and blend_position would silently
			// stop updating.
			_p_blend_position[s][g] = StringName(vformat(
					"parameters/StanceMachine/%s/%s/Source/blend_position",
					branch_names[s], gait_names[g]));
		}
	}

	// NEW: stride/play-rate matching - see wrap_with_time_scale() in
	// animation_tree_builder.cpp and LocomotionFrame::anim_speed. Only 4
	// gaited leaves exist across both branches (Stand has Walk/Run/Sprint,
	// Crouch has only Walk), so these are named explicitly rather than
	// looped/arrayed like the paths above.
	_p_stand_walk_scale = StringName("parameters/StanceMachine/Stand/Walk/Scale/scale");
	_p_stand_run_scale = StringName("parameters/StanceMachine/Stand/Run/Scale/scale");
	_p_stand_sprint_scale = StringName("parameters/StanceMachine/Stand/Sprint/Scale/scale");
	_p_crouch_walk_scale = StringName("parameters/StanceMachine/Crouch/Walk/Scale/scale");
	_p_mantle_low_playback_path = StringName("parameters/MantleLow/playback");
	_p_getup_playback_path = StringName("parameters/GetUp/playback");
	_p_jump_blend_position = StringName("parameters/Jump/blend_position");
	// ^ vformat runs a handful of times here, ONCE, at bind() - not per frame.
	// This is the only place in the whole driver that builds a path string.

	// Bumped 13 -> 14 for MotionState::RAGDOLL.
	for (uint8_t i = 0; i < 14; i++) {
		_sn_state_names[i] = StringName(motion_state_debug_name((MotionState)i));
	}

	_sn_stand = StringName("Stand");
	_sn_crouch = StringName("Crouch");
	_sn_lh = StringName("LH");
	_sn_rh = StringName("RH");
	_sn_front = StringName("Front");
	_sn_back = StringName("Back");
	_sn_turn_bucket[0] = StringName("L90");
	_sn_turn_bucket[1] = StringName("L180");
	_sn_turn_bucket[2] = StringName("R90");
	_sn_turn_bucket[3] = StringName("R180");

	// NEW
	_sn_sprint_start = StringName("SprintStart");
	_sn_stop_l = StringName("StopL");
	_sn_stop_r = StringName("StopR");
	_next_stop_is_right = false;

	_first_update = true;
	_last_stance = Stance::STANDING;
	_last_motion = MotionState::IDLE;
	_root_playback = Ref<AnimationNodeStateMachinePlayback>();
	_stance_playback = Ref<AnimationNodeStateMachinePlayback>();
	_motion_playback[0] = Ref<AnimationNodeStateMachinePlayback>();
	_motion_playback[1] = Ref<AnimationNodeStateMachinePlayback>();
	_turn_playback[0] = Ref<AnimationNodeStateMachinePlayback>();
	_turn_playback[1] = Ref<AnimationNodeStateMachinePlayback>();
	_mantle_low_playback = Ref<AnimationNodeStateMachinePlayback>();
	_getup_playback = Ref<AnimationNodeStateMachinePlayback>();

	for (int s = 0; s < 2; s++) {
		for (int g = 0; g < 2; g++) {
			_last_blend_position[s][g] = Vector2();
		}
	}
	_has_last_jump_blend_position = false;
}

// small helper: true if a and b differ by more than a negligible amount -
// used to skip redundant Variant writes on blend_position properties.
static inline bool _blend_changed(const Vector2 &p_a, const Vector2 &p_b) {
	const float kEpsilon = 0.001f;
	return Math::abs(p_a.x - p_b.x) > kEpsilon || Math::abs(p_a.y - p_b.y) > kEpsilon;
}

// lazily fetched, then cached forever - avoids a property-system lookup on
// every is_current_motion() call during a one-shot
const Ref<AnimationNodeStateMachinePlayback> &AnimationDriver::_playback_for(MotionState p_state, Stance p_stance) const {
	if (_is_root_level(p_state)) {
		if (_root_playback.is_null()) {
			_root_playback = _tree->get(_p_root_playback);
		}
		return _root_playback;
	}
	const int idx = stance_idx(p_stance);
	if (_motion_playback[idx].is_null()) {
		_motion_playback[idx] = _tree->get(_p_motion_playback_path[idx]);
	}
	return _motion_playback[idx];
}

// ── per-frame update ──────────────────────────────────────────────────────────
void AnimationDriver::update(const LocomotionFrame &p_frame) {
	if (!_tree) {
		return;
	}

	const bool stance_changed = (p_frame.stance != _last_stance) || _first_update;
	const bool motion_changed = (p_frame.motion != _last_motion) || _first_update;
	const MotionState prev_motion = _last_motion; // captured BEFORE motion_changed block below overwrites it
	const int s = stance_idx(p_frame.stance);

	if (stance_changed) {
		_last_stance = p_frame.stance;
		if (_stance_playback.is_null()) {
			_stance_playback = _tree->get(_p_stance_playback);
		}
		if (_stance_playback.is_valid()) {
			_stance_playback->travel(p_frame.stance == Stance::CROUCHING ? _sn_crouch : _sn_stand);
		}

		// FIX (T-pose on crouch): the travel() above only switches which
		// nested motion sub-machine is ACTIVE (Stand's vs Crouch's) - it
		// does not tell that sub-machine's own internal playback which
		// leaf to be on. That normally happens in the motion_changed
		// block below, via _motion_playback[s]->travel(name) - but that
		// block only runs when the ABSTRACT MotionState changes. Going
		// straight from Standing-Idle to Crouching-Idle never changes
		// MotionState (IDLE -> IDLE), so motion_changed is false and the
		// newly-entered Crouch sub-machine's playback was never explicitly
		// traveled at all - Godot leaves a state machine with no active
		// state in its bind pose, which is exactly the T-pose reported.
		// Only needed for stance-scoped leaves (root-level states like
		// Jump/Fall aren't duplicated per stance, so there's nothing to
		// resync there), and only when motion ISN'T also changing this
		// tick - if it is, the motion_changed block below already travels
		// this exact same playback to this exact same target; doing it
		// twice would just restart the clip redundantly.
		if (!_is_root_level(p_frame.motion) && !motion_changed) {
			if (_motion_playback[s].is_null()) {
				_motion_playback[s] = _tree->get(_p_motion_playback_path[s]);
			}
			if (_motion_playback[s].is_valid()) {
				_motion_playback[s]->travel(_sn_state_names[(uint8_t)p_frame.motion]);
			}
		}
	}

	if (motion_changed) {
		_last_motion = p_frame.motion;
		StringName name = _sn_state_names[(uint8_t)p_frame.motion];

		// NEW: redirect to the previously-unused SprintStart/StopL/StopR
		// leaves for specific transitions - see build_stand_motion() in
		// animation_tree_builder.cpp for how these are wired in.
		// PlayerController/LocomotionFrame are never told about this; as
		// far as they know they just requested WALK/RUN/SPRINT/IDLE like
		// always - the extra windup/foot-plant beat is purely a
		// presentation detail owned entirely by this class, matching the
		// existing "driver decides HOW, not WHAT" split. Stand-branch only
		// (p_frame.stance == STANDING) - no matching CLF_* clips exist for
		// either of these.
		const bool stand_branch = p_frame.stance == Stance::STANDING;
		if (stand_branch && p_frame.motion == MotionState::SPRINT &&
				(prev_motion == MotionState::WALK || prev_motion == MotionState::RUN)) {
			// Only when accelerating INTO sprint from an existing gait -
			// there's a run to push off from. Cold-starting sprint from
			// Idle (or anything else) skips the windup and goes straight
			// to the Sprint loop, same as before this change.
			name = _sn_sprint_start;
		} else if (stand_branch && p_frame.motion == MotionState::IDLE &&
				(prev_motion == MotionState::WALK || prev_motion == MotionState::RUN || prev_motion == MotionState::SPRINT)) {
			// Decelerating straight to a stop from any gait - alternate
			// feet the same way PlayerController alternates mantle hands,
			// just tracked locally since LocomotionFrame has no field for
			// it (nothing outside this class needs to know which foot).
			name = _next_stop_is_right ? _sn_stop_r : _sn_stop_l;
			_next_stop_is_right = !_next_stop_is_right;
		}

		print_line(vformat("[AnimationDriver] motion -> %s (stance=%s) blend=%s",
				name, p_frame.stance == Stance::CROUCHING ? "Crouch" : "Stand",
				p_frame.blend_direction));

		if (_is_root_level(p_frame.motion)) {
			if (_root_playback.is_null()) {
				_root_playback = _tree->get(_p_root_playback);
			}
			if (_root_playback.is_valid()) {
				_root_playback->travel(name);
			}
		} else {
			if (_motion_playback[s].is_null()) {
				_motion_playback[s] = _tree->get(_p_motion_playback_path[s]);
			}
			if (_motion_playback[s].is_valid()) {
				_motion_playback[s]->travel(name);
			}
		}
	}

	if (p_frame.motion == MotionState::WALK || p_frame.motion == MotionState::RUN) {
		const int g = p_frame.motion == MotionState::RUN ? 1 : 0;
		if (_blend_changed(_last_blend_position[s][g], p_frame.blend_direction)) {
			_last_blend_position[s][g] = p_frame.blend_direction;
			_tree->set(_p_blend_position[s][g], p_frame.blend_direction);
		}
	}

	// NEW: directional Jump blend space - fed the same way as Walk/Run,
	// same epsilon-skip applies.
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

	// NOTE: RAGDOLL is intentionally handled by nothing beyond the generic
	// motion_changed travel() above - it has no blend space, no sub-hub, and
	// (unlike MANTLE_LOW/GET_UP) no leaf variant to pick. The actual pose
	// while ragdolling comes from RagdollController driving Skeleton3D's
	// physical bones directly, not from this tree. Parking the state machine
	// here just keeps is_current_motion(RAGDOLL) truthful and stops the tree
	// from re-blending a locomotion state underneath the physical bones.

	// NEW: stride/play-rate matching (see wrap_with_time_scale() in
	// animation_tree_builder.cpp and LocomotionFrame::anim_speed/speed).
	// Runs every call, NOT gated by motion_changed - unlike travel(), which
	// only needs to fire once per transition, play rate has to track
	// actual speed continuously for as long as a gait keeps running.
	// Clamped to a sane range so a stray zero/huge anim_speed can't send
	// playback to a standstill or a blur.
	if (p_frame.anim_speed > 0.01f) {
		StringName scale_path;
		if (p_frame.stance == Stance::STANDING) {
			if (p_frame.motion == MotionState::WALK) {
				scale_path = _p_stand_walk_scale;
			} else if (p_frame.motion == MotionState::RUN) {
				scale_path = _p_stand_run_scale;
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
	const Ref<AnimationNodeStateMachinePlayback> &pb = _playback_for(p_state, _last_stance);
	if (pb.is_null()) {
		return false;
	}
	return pb->get_current_node() == _sn_state_names[(uint8_t)p_state];
}

Vector3 AnimationDriver::consume_root_motion_position() const {
	return _tree ? _tree->get_root_motion_position() : Vector3();
}

Quaternion AnimationDriver::consume_root_motion_rotation() const {
	return _tree ? _tree->get_root_motion_rotation() : Quaternion();
}
