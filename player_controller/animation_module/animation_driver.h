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
// Optimization notes (why it's built this way, not just "how"):
//  - Every StringName this class ever writes to the tree is built EXACTLY
//    ONCE, in bind() - never touched again, so update()/is_current_motion()
//    do zero string construction, zero vformat, zero heap traffic. Every
//    call after bind() is a hash lookup + a Variant set/get against
//    already-hashed StringNames.
//  - The state-machine PLAYBACK objects are fetched once and cached as
//    Ref<> members instead of re-resolved via tree->get(path) every frame -
//    that's a property-system lookup avoided on every single physics tick.
//    NOTE: this used to be true only for the playback used by
//    is_current_motion(); it's now true for EVERY state-machine transition,
//    because AnimationNodeStateMachine has no settable "transition_request"
//    property in Godot 4 (that was a 3.x pattern) - tree->set() on that path
//    was a silent no-op. The only way to actually move a state machine is
//    playback->travel(name), so every level of the tree now caches its own
//    playback object and calls travel() on it directly.
//  - motion_state_debug_name() returns a plain C string, used ONLY once at
//    bind() time to build the pre-hashed StringName table (_sn_state_names).
//    Nothing on the hot path ever touches a raw C string again.
//
// Tree shape this assumes (build this in the AnimationTree editor, or via
// AnimationTreeBuilder::configure() which now builds this automatically):
//
//   root (AnimationNodeStateMachine, this IS tree_root)
//   |- StanceMachine  (nested state machine)
//   |   |- Stand  -> MotionMachine (nested: Idle/Walk/Run/Sprint/Rotate/
//   |   |            TurnInPlace{L90,L180,R90,R180})
//   |   `- Crouch -> MotionMachine (nested: Idle/Walk/Rotate/
//   |                TurnInPlace{L90,L180,R90,R180})
//   |- Jump / Fall / LandLight / LandHeavy / LandRoll
//   |- MantleLow{LH,RH} / MantleHigh
//   |- GetUp{Front,Back}
//   `- Ragdoll  (root-level, port of the AnimBP's Ragdoll Override -
//                actual physics/pose-snapshot lives in RagdollController,
//                not here; this leaf just keeps the tree "parked" while
//                physics owns the skeleton - see locomotion_types.h)
class AnimationDriver {
public:
	void bind(AnimationTree *p_tree);
	void update(const LocomotionFrame &p_frame);

	// True while the tree's active leaf still matches p_state - i.e. the
	// state machine hasn't auto-transitioned away yet. Requires an automatic
	// "at end" transition back to a neutral state for every one-shot clip,
	// wired in the editor - that's what makes this eventually flip to false
	// on its own.
	bool is_current_motion(MotionState p_state) const;

	// Root motion for the CURRENT frame, already advanced by the tree this
	// tick. Call once per physics frame after the tree has run.
	Vector3 consume_root_motion_position() const;
	Quaternion consume_root_motion_rotation() const;

	static const char *motion_state_debug_name(MotionState p_state);

private:
	AnimationTree *_tree = nullptr;

	// ── every parameter path, built once in bind() ───────────────────────────
	// blend_position is a real, settable property on AnimationNodeBlendSpace2D
	// - this one was never part of the travel() bug and is untouched.
	StringName _p_blend_position[2][2]; // [stance][gait: 0=Walk,1=Run]

	// ── playback property paths, built once in bind() ─────────────────────────
	// "parameters/.../playback" resolves to an AnimationNodeStateMachinePlayback
	// - travel() is called on the cached Ref<> below, never on _tree directly.
	StringName _p_root_playback;
	StringName _p_stance_playback;

	// [0] = Stand branch, [1] = Crouch branch - avoids any vformat on the
	// (fairly common) crouch toggle, which used to rebuild these every time
	StringName _p_motion_playback_path[2];
	StringName _p_turn_playback_path[2];

	// NEW: stride/play-rate matching - parameter paths into each gait's
	// AnimationNodeTimeScale (see wrap_with_time_scale() in
	// animation_tree_builder.cpp). Built once in bind(). Only 4 exist -
	// Idle/Rotate/TurnInPlace/etc aren't wrapped, nothing to path to there.
	StringName _p_stand_walk_scale;
	StringName _p_stand_run_scale;
	StringName _p_stand_sprint_scale;
	StringName _p_crouch_walk_scale;

	StringName _p_mantle_low_playback_path;
	StringName _p_getup_playback_path;

	// NEW: directional Jump blend space (see build_jump_blend_space()).
	StringName _p_jump_blend_position;

	// ── every state-name Variant, pre-hashed once ─────────────────────────────
	// Bumped 13 -> 14 for MotionState::RAGDOLL.
	StringName _sn_state_names[14]; // indexed by (uint8_t)MotionState
	StringName _sn_stand, _sn_crouch;
	StringName _sn_lh, _sn_rh, _sn_front, _sn_back;
	StringName _sn_turn_bucket[4]; // L90, L180, R90, R180 (TurnBucket - 1)

	// NEW: previously-unused clips, now driven from here so
	// PlayerController/LocomotionFrame never need to know they exist - see
	// animation_tree_builder.cpp's build_stand_motion() for how these are
	// wired into the tree, and update()'s motion_changed block below for
	// when they get requested instead of the plain WALK/RUN/SPRINT/IDLE
	// leaf. Stand-branch only (no matching CLF_* clips in the set).
	StringName _sn_sprint_start;
	StringName _sn_stop_l, _sn_stop_r;
	bool _next_stop_is_right = false; // alternator, same pattern PlayerController uses for mantle hands

	// ── cached playback objects (avoids a tree->get() every frame) ──────────
	mutable Ref<AnimationNodeStateMachinePlayback> _root_playback;
	mutable Ref<AnimationNodeStateMachinePlayback> _stance_playback;
	mutable Ref<AnimationNodeStateMachinePlayback> _motion_playback[2];
	mutable Ref<AnimationNodeStateMachinePlayback> _turn_playback[2];
	mutable Ref<AnimationNodeStateMachinePlayback> _mantle_low_playback;
	mutable Ref<AnimationNodeStateMachinePlayback> _getup_playback;

	// NEW: last value actually written to each blend_position property -
	// per-frame writes for Walk/Run/Jump are skipped whenever the new value
	// is within epsilon of what's already there, since a Variant property
	// set is not free and blend_direction can sit still for many frames
	// (idle-ish movement, held direction, etc).
	Vector2 _last_blend_position[2][2] = {};
	Vector2 _last_jump_blend_position;
	bool _has_last_jump_blend_position = false;

	Stance _last_stance = Stance::STANDING;
	MotionState _last_motion = MotionState::IDLE;
	bool _first_update = true;

	static bool _is_root_level(MotionState p_state);
	const Ref<AnimationNodeStateMachinePlayback> &_playback_for(MotionState p_state, Stance p_stance) const;
};

#endif // ANIMATION_DRIVER_H
