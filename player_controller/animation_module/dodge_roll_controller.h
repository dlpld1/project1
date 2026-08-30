#pragma once

#include "core/math/vector3.h"
#include "core/string/string_name.h"
#include "scene/animation/animation_node_state_machine.h"
#include "scene/animation/animation_tree.h"

// Plain C++ helper, same ownership model as AnimationDriver - a direct
// member of PlayerController, never GDCLASS/reflected. Drives a single
// root-motion one-shot (4-way directional dodge/roll), reusing the same
// "cached playback + travel()" pattern as everything else in this codebase,
// since AnimationNodeStateMachine has no settable transition_request
// property in Godot 4.
class DodgeRollController {
public:
	enum class Direction : uint8_t { FORWARD,
		BACK,
		LEFT,
		RIGHT };

	void bind(AnimationTree *p_tree);

	// Call once, on the input-just-pressed edge. p_wish is the current
	// camera-relative movement wish (same space as PlayerController's
	// `wish`) - direction is classified from it, falling back to BACK
	// (a backstep) if there's no input, matching most third-person combat
	// controllers' "no input = backstep" convention.
	void trigger(const Vector3 &p_wish_local);

	bool is_active() const { return _active; }
	Direction get_direction() const { return _dir; }

	// Mirrors AnimationDriver::is_current_motion() - true until the
	// one-shot auto-advances back out on its own.
	bool poll_finished();

private:
	AnimationTree *_tree = nullptr;
	StringName _p_playback;
	StringName _sn_dir[4]; // indexed by Direction
	mutable Ref<AnimationNodeStateMachinePlayback> _playback;
	bool _active = false;
	Direction _dir = Direction::BACK;
};
