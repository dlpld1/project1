#pragma once

#include "core/input/input_event.h"
#include "core/object/class_db.h"
#include "core/string/string_name.h"
#include "scene/3d/node_3d.h"
#include "scene/3d/physics/spring_arm_3d.h"

// Attached directly to the "CameraPivot" node, which is a direct child of
// PlayerController (the CharacterBody3D root) - see the scene tree.
//
// IMPORTANT: this class must only ever rotate ITSELF, never get_parent().
// Earlier versions wrote yaw onto get_parent(), which - given this scene
// layout - meant writing directly onto the CharacterBody3D root:
//   1. That's a physics-server-backed node; rotating it from an input-event
//      callback outside the physics step fights how CharacterBody3D expects
//      its own transform to be managed, causing visible jitter/overshoot on
//      any movement, including tiny ones, even standing still.
//   2. It also created a feedback loop with PlayerController::_rotate_mesh(),
//      which chases CameraPivot's GLOBAL yaw with CharacterMesh (a sibling
//      of CameraPivot under that same root). If this class also pushes yaw
//      onto that root, CharacterMesh's true global orientation becomes
//      root_yaw (written here) + mesh_local_yaw (chasing that same
//      root_yaw) - roughly double the intended turn, every frame,
//      regardless of speed. That's a pure logic bug, not a timing one,
//      which is why it showed up even on tiny movements while standing
//      still.
// Rotating only this node (CameraPivot) - full look rotation, yaw AND
// pitch, in one write - sidesteps both problems: the physics body's
// transform is never touched by camera input at all, and there's nothing
// left for CharacterMesh's chase logic to double up against.
//
// POSITION is a separate story. As an ordinary (non-top-level) child,
// Godot force-syncs this node's global position to the parent's transform
// every single frame - a hard lock, zero smoothing possible. Since the
// CharacterBody3D parent only actually moves once per physics tick (fixed
// rate), that lock makes the camera visibly step in discrete jumps during
// fast movement instead of gliding - "falls behind, then snaps." Fixed by
// making this node top_level via set_as_top_level(true) (still a normal
// child in the scene tree, but it owns its own global transform instead
// of being force-synced) and
// explicitly gliding its position toward the captured _follow_target each
// rendered frame with the same exponential-smoothing shape the zoom lerp
// below already uses - asymptotic catch-up, never a hard snap.
class PlayerCamera : public Node3D {
	GDCLASS(PlayerCamera, Node3D)

	float _sensitivity = 0.003f;
	float _pitch_min = -1.39f;
	float _pitch_max = 1.39f;
	float _zoom_speed = 0.5f;
	float _zoom_min = 1.0f;
	float _zoom_max = 8.0f;
	float _zoom_smooth = 12.0f;
	bool _invert_y = false;

	// How quickly (per second, exponential) this node's global position
	// glides toward _follow_target's. Same smoothing shape as zoom above -
	// no overshoot possible, just an asymptotic catch-up, so fast character
	// movement produces a smooth trail instead of the hard per-physics-tick
	// snap you'd get from ordinary parent-child transform inheritance.
	float _position_smooth = 15.0f;

	SpringArm3D *_spring_arm = nullptr;
	// Captured from get_parent() in _on_ready, BEFORE switching to
	// top_level (see class comment for why top_level is needed). Kept as
	// a plain pointer, not a NodePath, since it's always exactly "whatever
	// my parent was" - no inspector configuration needed.
	Node3D *_follow_target = nullptr;
	float _yaw = 0.0f;
	float _pitch = 0.0f;
	float _zoom_target = 3.0f;
	float _zoom_current = 3.0f;

	StringName _sn_zoom_in;
	StringName _sn_zoom_out;

	void _on_ready();
	void _on_process(double p_dt);

protected:
	static void _bind_methods();

public:
	PlayerCamera() {}
	~PlayerCamera() {}

	void _notification(int p_what);

	// Connected to the window's window_input signal - receives raw OS mouse
	// events. Applies rotation immediately, to this node only (see class
	// comment) - no batching, no writes to any other node.
	void _on_viewport_input(const Ref<InputEvent> &p_event);

	float get_sensitivity() const { return _sensitivity; }
	void set_sensitivity(float v) { _sensitivity = v; }
	float get_pitch_min() const { return _pitch_min; }
	void set_pitch_min(float v) { _pitch_min = v; }
	float get_pitch_max() const { return _pitch_max; }
	void set_pitch_max(float v) { _pitch_max = v; }
	float get_zoom_speed() const { return _zoom_speed; }
	void set_zoom_speed(float v) { _zoom_speed = v; }
	float get_zoom_min() const { return _zoom_min; }
	void set_zoom_min(float v) { _zoom_min = v; }
	float get_zoom_max() const { return _zoom_max; }
	void set_zoom_max(float v) { _zoom_max = v; }
	float get_zoom_smooth() const { return _zoom_smooth; }
	void set_zoom_smooth(float v) { _zoom_smooth = v; }
	float get_position_smooth() const { return _position_smooth; }
	void set_position_smooth(float v) { _position_smooth = v; }
	bool get_invert_y() const { return _invert_y; }
	void set_invert_y(bool v) { _invert_y = v; }
};
