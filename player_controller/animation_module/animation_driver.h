#ifndef ANIMATION_DRIVER_H
#define ANIMATION_DRIVER_H

#include "locomotion_types.h"

#include "core/math/quaternion.h"
#include "core/math/vector3.h"
#include "core/string/string_name.h"
#include "scene/animation/animation_node_state_machine.h"
#include "scene/animation/animation_tree.h"

// Plain C++ helper - NOT a GDCLASS/RefCounted. Owned directly as a member of
// PlayerController, only ever touched from C++. No ClassDB registration, no
// reflection overhead, nothing to add to register_types.cpp.
//
// REWORKED: StanceMachine flattened from two levels of nesting (StanceMachine
// -> Stand/Crouch as their OWN nested sub-machines -> each sub-machine's own
// states) down to ONE flat state machine, every state prefixed by stance
// ("Stand_Walk", "Crouch_Idle", etc). This was a direct fix for a real,
// documented class of Godot 4.x bugs around parameter-path resolution and
// TimeScale/blend reliability specific to state machines nested two levels
// deep - confirmed via manual Inspector control that a TimeScale "scale"
// parameter could be read/written correctly but had ZERO effect on
// playback in the old two-level structure. One consequence: what used to
// be a two-step process (travel the OUTER machine to "Stand"/"Crouch",
// then separately resync whichever inner sub-machine just became active)
// is now a single travel() call - the "T-pose on crouch toggle" fix that
// used to require its own resync block is no longer needed at all, since
// there's no longer a separate inner sub-machine that can be left un-traveled.
//
// Optimization notes (why it's built this way, not just "how"):
//  - Every StringName this class ever writes to the tree is built EXACTLY
//    ONCE, in bind() - never touched again, so update()/is_current_motion()
//    do zero string construction, zero vformat, zero heap traffic. Every
//    call after bind() is a hash lookup + a Variant set/get against
//    already-hashed StringNames.
//  - The state-machine PLAYBACK object is fetched once and cached as a
//    Ref<> member instead of re-resolved via tree->get(path) every frame.
//    AnimationNodeStateMachine has no settable "transition_request"
//    property in Godot 4 (that was a 3.x pattern) - the only way to move a
//    state machine is playback->travel(name).
//  - motion_state_debug_name() returns a plain C string, used ONLY once at
//    bind() time to build the pre-hashed StringName tables. Nothing on the
//    hot path ever touches a raw C string again.
//
// Tree shape this assumes (build this in the AnimationTree editor, or via
// AnimationTreeBuilder::configure() which now builds this automatically):
//
//   root (AnimationNodeStateMachine, this IS tree_root)
//   |- StanceMachine  (ONE flat nested state machine, no further nesting)
//   |   |- Stand_Idle / Stand_Walk / Stand_Run / Stand_Sprint / Stand_Rotate
//   |   |- Stand_TurnInPlace{L90,L180,R90,R180}
//   |   |- Stand_SprintStart / Stand_StopL / Stand_StopR
//   |   |- Crouch_Idle / Crouch_Walk / Crouch_Rotate
//   |   |- Crouch_TurnInPlace{L90,L180,R90,R180}
//   |   `- StandToCrouch / CrouchToStand (bridge one-shots)
//   |- Jump / Fall / Land / LandRoll
//   |- MantleLow{LH,RH} / MantleHigh
//   |- GetUp{Front,Back}
//   `- Ragdoll  (root-level, port of the AnimBP's Ragdoll Override -
//                actual physics/pose-snapshot lives in RagdollController,
//                not here; this leaf just keeps the tree "parked" while
//                physics owns the skeleton - see locomotion_types.h)
class AnimationDriver {
public:
	void bind(AnimationTree *p_tree);
	void update(const LocomotionFrame &p_frame, float p_dt);

	// True while the tree's active leaf still matches p_state - i.e. the
	// state machine hasn't auto-transitioned away yet. Requires an automatic
	// "at end" transition back to a neutral state for every one-shot clip,
	// wired in the editor - that's what makes this eventually flip to false
	// on its own.
	bool is_current_motion(MotionState p_state) const;

	void set_gait_speeds(float p_walk, float p_run, float p_crouch) {
		_walk_speed = p_walk;
		_run_speed = p_run;
		_crouch_speed = p_crouch;
	}

	// Root motion for the CURRENT frame, already advanced by the tree this
	// tick. Call once per physics frame after the tree has run.
	Vector3 consume_root_motion_position() const;
	Quaternion consume_root_motion_rotation() const;

	static const char *motion_state_debug_name(MotionState p_state);
	float get_motion_elapsed() const { return _motion_elapsed; }
	StringName get_current_stance_leaf() const {
		return _stance_playback.is_valid() ? _stance_playback->get_current_node() : StringName();
	}

	// NEW: Lean/Look additive layers - called separately from
	// PlayerController::_rotate_mesh() each frame, NOT from the main
	// update() below (lean/look are computed there, independent of
	// LocomotionFrame/_resolve_motion_state).
	void set_lean(float p_lr, float p_fb, float p_alpha);
	// NEW: real ALS falling directional lean - same shape as set_lean()
	// above, separate call since it's driven by air velocity direction
	// rather than ground movement direction (see PlayerController).
	void set_fall_lean(float p_lr, float p_fb, float p_alpha);
	void set_look_pitch(float p_pitch_deg);
	// NEW: real ALS's horizontal look-sweep scrub position (0-1, from
	// ForwardYawTime's formula - see set_look_yaw_time's .cpp comment for
	// the simplification this makes vs the full 3-state system). Pushed
	// EVERY frame unconditionally, not change-gated like most parameters
	// here - a seek_request needs continuous reassertion or the clip
	// resumes free-playing between changes.
	void set_look_yaw_time(float p_time_01);

	// NEW: p_dir is now a full 2D position (matches the 4-way blend space).
	void set_pivot(const Vector2 &p_dir, float p_amount);

	// NEW: real clip play position (seconds INTO THE CLIP) of the stance machine's
	// current node, or -1 if unavailable. Foot-lock / Enable_FootIK curves are
	// keyed in clip time, so sampling them with elapsed REAL time is wrong for any
	// clip that plays scaled - e.g. the Stop clips run at 1.5x, so the lock was
	// engaging late.
	float get_stance_leaf_position() const {
		return _stance_playback.is_valid() ? (float)_stance_playback->call(StringName("get_current_play_position")) : -1.0f;
	}
	// NEW: the active turn-in-place bucket state ("L90"/"L180"/"R90"/"R180") of the
	// CURRENT stance's turn sub-machine, or an empty name if unavailable, and its
	// clip play position (-1 if unavailable).
	StringName get_turn_leaf() const {
		if (_active_stance_idx >= 0 && _active_stance_idx < 2 && _turn_playback[_active_stance_idx].is_valid()) {
			return _turn_playback[_active_stance_idx]->get_current_node();
		}
		return StringName();
	}
	float get_turn_leaf_position() const {
		if (_active_stance_idx >= 0 && _active_stance_idx < 2 && _turn_playback[_active_stance_idx].is_valid()) {
			return (float)_turn_playback[_active_stance_idx]->call(StringName("get_current_play_position"));
		}
		return -1.0f;
	}

	// Debug aid: when on, update() prints one line every 0.05 s (physics frame, motion,
	// speed, gait, play rate, stance leaf, blend direction) so a freeze or stutter can
	// be diagnosed from the Output panel. Off by default; changes nothing when off.
	void set_debug_log(bool p_on) { _debug_log = p_on; }

private:
	AnimationTree *_tree = nullptr;
	float _motion_elapsed = 0.0f;

	// REWORKED (real-ALS nested WalkRun): Stand no longer has separate flat
	// Walk/Run blend positions - one outer direction position plus six
	// inner per-direction (gait, stride) positions, all under the merged
	// "Stand_WalkRun" state. Crouch is untouched (still flat, no Run clips).
	StringName _p_stand_walkrun_dir;
	StringName _p_stand_walkrun_gait[6]; // [F,B,LF,LB,RF,RB]
	StringName _p_crouch_walk_dir;
	// NEW: real ALS crouch also uses the stride-blend technique (see
	// build_crouch_movement_blend_space) - one path per direction, same
	// pattern as _p_stand_walkrun_gait but a single float (crouch has no
	// separate run gait to blend against).
	StringName _p_crouch_walk_stride[4];
	StringName _p_lean_position;
	StringName _p_lean_amount;
	StringName _p_fall_lean_position;
	StringName _p_fall_lean_amount;
	StringName _p_look_pitch;
	// NEW: real ALS scrubs the Look_D/F/U_Sweep clips via an explicit
	// NormalizedTime/seek parameter (see wrap_with_time_seek) instead of
	// letting them free-play. UNVERIFIED path convention: state-machine
	// nested paths are well-established elsewhere in this codebase, but
	// this is the first use of a sub-tree nested inside a BLEND SPACE
	// point specifically - Godot may or may not expose the blend point's
	// given name ("Down"/"Forward"/"Up") as part of the addressable path
	// the same way a state machine's state name is. If the seek doesn't
	// take effect, check this first.
	StringName _p_look_seek[3]; // Down, Forward, Up
	// Mantle start-time seeks (see build_mantle_leaf). Same caveat as the look
	// seeks: nested paths unverified against the running scene.
	StringName _p_mantle_seek_lh;
	StringName _p_mantle_seek_rh;
	StringName _p_mantle_seek_high;

	float _walk_speed = 1.65f;
	float _run_speed = 3.5f;
	float _crouch_speed = 2.5f;

	StringName _p_root_playback;
	// REWORKED: single unified playback for the whole flat StanceMachine -
	// replaces both the old _p_stance_playback (Stand/Crouch selector) AND
	// the old _p_motion_playback_path[2] (each branch's own inner
	// sub-machine) - now there's only one machine and one playback.
	StringName _p_stance_playback;

	StringName _p_turn_playback_path[2]; // [0] = Stand_TurnInPlace, [1] = Crouch_TurnInPlace

	// REWORKED: Stand_Walk/Stand_Run scale paths merged - Stand_WalkRun is
	// one state now, so there's only one Scale node under it.
	StringName _p_stand_walkrun_scale;
	StringName _p_stand_sprint_scale;
	StringName _p_crouch_walk_scale;

	StringName _p_mantle_low_playback_path;
	StringName _p_getup_playback_path;

	StringName _p_jump_blend_position;
	// Real ALS Fall graph blend amounts (see build_fall_blend_tree / update()).
	StringName _p_fall_fast_amount, _p_fall_flail_amount, _p_fall_land_amount, _p_fall_pred_amount;
	float _fall_fast_a = 0.0f, _fall_flail_a = 0.0f, _fall_pred_a = 0.0f; // FInterpTo-smoothed alphas
	StringName _p_land_blend_position;

	// NEW: max blend-space units/sec the WRITTEN direction/gait position
	// can move by - caps how fast a sudden target change (fast camera turn,
	// rapid direction key change) can visibly jump the animation, instead
	// of snapping instantly. ~6.0 sweeps the whole space (diagonal ~2 units
	// wide) in about a third of a second - tune to taste, lower = smoother
	// but more "laggy-feeling" response, higher = snappier but more pop.
	float _dir_blend_smoothing = 6.0f;
	float _gait_blend_smoothing = 6.0f;

	Ref<Curve> _stride_curve_walk;
	Ref<Curve> _stride_curve_run;

	// ── every state-name Variant, pre-hashed once ─────────────────────────────
	// REWORKED: now [2][14] - the SAME MotionState enum value maps to a
	// DIFFERENT actual node name depending on stance ("Idle" -> "Stand_Idle"
	// or "Crouch_Idle"), since flattening means the stance prefix is part
	// of the node name itself now. Root-level entries (Jump/Fall/Mantle/
	// GetUp/Ragdoll) are identical, unprefixed, in both rows - they're
	// never affected by stance, stored duplicated here purely so every
	// lookup can index by [s] uniformly without a special case.
	StringName _sn_state_names[2][14]; // [stance][MotionState]
	StringName _sn_lh, _sn_rh, _sn_front, _sn_back;
	StringName _sn_turn_bucket[4]; // L90, L180, R90, R180 (TurnBucket - 1)

	// Stand-only redirect targets - already fully prefixed, no concatenation
	// needed anywhere else. See animation_tree_builder.cpp's
	// build_stance_machine() for how these are wired into the tree.
	StringName _sn_sprint_start;
	StringName _sn_stop_l, _sn_stop_r;
	bool _next_stop_is_right = false; // NOTE: unused now - Stop_L/R is driven by real LocomotionFrame::left_foot_down (see AnimationDriver::update()), not this alternator.

	// ── cached playback objects (avoids a tree->get() every frame) ──────────
	mutable Ref<AnimationNodeStateMachinePlayback> _root_playback;
	mutable Ref<AnimationNodeStateMachinePlayback> _stance_playback;
	mutable Ref<AnimationNodeStateMachinePlayback> _turn_playback[2];
	mutable Ref<AnimationNodeStateMachinePlayback> _mantle_low_playback;
	mutable Ref<AnimationNodeStateMachinePlayback> _getup_playback;

	Vector2 _last_stand_dir;
	Vector2 _last_stand_gait;
	Vector2 _last_crouch_dir;
	float _last_crouch_stride = -1.0f;
	int _active_stance_idx = 0; // set each update(); lets get_turn_leaf() pick the right turn sub-machine
	bool _debug_log = false;
	float _dbg_acc = 0.0f;
	float _dbg_rate = 0.0f;
	Vector2 _last_lean_position;
	float _last_lean_amount = -1.0f;
	Vector2 _last_fall_lean_position;
	float _last_fall_lean_amount = -1.0f;
	float _last_look_pitch = 1e9f;

	StringName _p_pivot_position;
	StringName _p_pivot_amount;
	Vector2 _last_pivot_position;
	float _last_pivot_amount = -1.0f;

	Vector2 _last_jump_blend_position;
	bool _has_last_jump_blend_position = false;
	float _last_fall_speed_ratio = -1.0f;
	float _last_land_speed_ratio = -1.0f;

	Stance _last_stance = Stance::STANDING;
	MotionState _last_motion = MotionState::IDLE;
	bool _first_update = true;

	static bool _is_root_level(MotionState p_state);
	const Ref<AnimationNodeStateMachinePlayback> &_playback_for(MotionState p_state) const;
};

#endif // ANIMATION_DRIVER_H
