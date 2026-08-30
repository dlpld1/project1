#include "player_camera.h"

#include "core/config/engine.h"
#include "core/input/input.h"
#include "core/input/input_event.h"
#include "core/math/math_funcs.h"
#include "scene/main/node.h"
#include "scene/main/viewport.h"
#include "scene/main/window.h"

// ── bind ─────────────────────────────────────────────────────────────────────
void PlayerCamera::_bind_methods() {
#define BF(m_name, m_min, m_max) \
	ClassDB::bind_method(D_METHOD("get_" #m_name), &PlayerCamera::get_##m_name); \
	ClassDB::bind_method(D_METHOD("set_" #m_name, "v"), &PlayerCamera::set_##m_name); \
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, #m_name, PROPERTY_HINT_RANGE, \
						 #m_min "," #m_max ",0.001"), \
			"set_" #m_name, "get_" #m_name);

	ADD_GROUP("Mouse Look", "");
	BF(sensitivity, 0.001, 0.02)
	BF(pitch_min, -1.57, 0.0)
	BF(pitch_max, 0.0, 1.57)

	ClassDB::bind_method(D_METHOD("get_invert_y"), &PlayerCamera::get_invert_y);
	ClassDB::bind_method(D_METHOD("set_invert_y", "v"), &PlayerCamera::set_invert_y);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "invert_y"), "set_invert_y", "get_invert_y");

	ADD_GROUP("Zoom", "");
	BF(zoom_speed, 0.1, 5.0)
	BF(zoom_min, 0.5, 10.0)
	BF(zoom_max, 1.0, 30.0)
	BF(zoom_smooth, 1.0, 30.0)

	ADD_GROUP("Follow", "");
	BF(position_smooth, 1.0, 40.0)
#undef BF

	// internal callable for window input signal
	ClassDB::bind_method(D_METHOD("_on_viewport_input", "event"),
			&PlayerCamera::_on_viewport_input);
}

// ── notification ──────────────────────────────────────────────────────────────
void PlayerCamera::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY:
			_on_ready();
			break;
		case NOTIFICATION_PROCESS:
			_on_process(get_process_delta_time());
			break;
		case NOTIFICATION_EXIT_TREE: {
			// Pairs with the connect() in _on_ready() - without this, a
			// camera removed/re-added to the tree (scene reload, etc.)
			// could end up with two live connections to the same callback,
			// doubling every mouse delta.
			Window *win = get_window();
			Callable input_cb(this, "_on_viewport_input");
			if (win && win->is_connected("window_input", input_cb)) {
				win->disconnect("window_input", input_cb);
			}
			break;
		}
	}
}

// ── ready ─────────────────────────────────────────────────────────────────────
void PlayerCamera::_on_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}

	// Capture the parent (PlayerController) as the follow target BEFORE
	// switching to top_level - get_parent() still works fine after that
	// switch too (top_level only changes transform inheritance, not scene
	// hierarchy), but capturing it explicitly here keeps the intent clear
	// and avoids a cast_to call every frame in _on_process.
	_follow_target = Object::cast_to<Node3D>(get_parent());

	// See the class comment: without this, Godot force-syncs this node's
	// global position to the parent's transform every frame, which locks
	// out the position glide in _on_process entirely (it would just get
	// overwritten immediately after being set). set_as_top_level(true)
	// preserves this node's current global transform at the moment it's
	// called, so nothing visibly jumps when this line runs.
	set_as_top_level(true);

	_spring_arm = Object::cast_to<SpringArm3D>(
			get_node_or_null(NodePath("SpringArm3D")));
	if (_spring_arm) {
		_zoom_current = _zoom_target = _spring_arm->get_length();
	}

	_sn_zoom_in = StringName("zoom_in");
	_sn_zoom_out = StringName("zoom_out");

	// Raw per-event mouse deltas, zero smoothing, straight from the window,
	// applied immediately in _on_viewport_input - to THIS node only, never
	// to get_parent() (the CharacterBody3D root) - see class comment in the
	// header for why that distinction matters here specifically.
	//
	// Guard against double-connection: if _on_ready ever runs more than
	// once on this node (re-parented, scene reloaded, node duplicated,
	// etc.) an unguarded connect() here would leave TWO live connections
	// to the same callback, doubling every mouse delta. Paired with the
	// disconnect in NOTIFICATION_EXIT_TREE above.
	Callable input_cb(this, "_on_viewport_input");
	Window *win = get_window();
	if (win && !win->is_connected("window_input", input_cb)) {
		win->connect("window_input", input_cb);
	}

	Input::get_singleton()->set_mouse_mode(Input::MouseMode::MOUSE_MODE_CAPTURED);

	set_process(true);
}

// ── raw input from window signal — true per-event mouse delta, zero smoothing ─
void PlayerCamera::_on_viewport_input(const Ref<InputEvent> &p_event) {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}

	const InputEventMouseMotion *mm =
			Object::cast_to<InputEventMouseMotion>(p_event.ptr());
	if (!mm) {
		return;
	}

	// get_relative() is the raw OS mouse delta for this exact event -
	// no averaging, no smoothing, 1:1 with hardware.
	const Vector2 &rel = mm->get_relative();
	_yaw -= rel.x * _sensitivity;

	const float sign = _invert_y ? 1.0f : -1.0f;
	_pitch = CLAMP(_pitch + rel.y * _sensitivity * sign, _pitch_min, _pitch_max);

	// Single write, both axes at once, to THIS node (CameraPivot) only.
	// Node3D::set_rotation()'s default Euler order (YXZ) applies yaw before
	// pitch, which is exactly the standard FPS-camera composition - safe
	// here since _pitch is clamped well away from the +-90 degree gimbal
	// singularity (+-1.39 rad / ~79.6 degrees, see _pitch_min/_pitch_max).
	set_rotation(Vector3(_pitch, _yaw, 0.0f));
}

// ── process — zoom only (mouse look is event-driven, see above) ──────────────
void PlayerCamera::_on_process(double p_dt) {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}

	// Glide toward the character's current position rather than being
	// force-locked to it - see class comment. Same shape as the zoom lerp
	// below: exponential approach, capped at t=1 so a huge dt (a hitch)
	// can't overshoot past the target.
	if (_follow_target) {
		const float t = MIN((float)p_dt * _position_smooth, 1.0f);
		set_global_position(get_global_position().lerp(_follow_target->get_global_position(), t));
	}

	Input *inp = Input::get_singleton();

	// scroll zoom via input actions
	if (inp->is_action_just_pressed(_sn_zoom_in)) {
		_zoom_target = MAX(_zoom_target - _zoom_speed, _zoom_min);
	} else if (inp->is_action_just_pressed(_sn_zoom_out)) {
		_zoom_target = MIN(_zoom_target + _zoom_speed, _zoom_max);
	}

	// smooth zoom lerp
	if (_spring_arm) {
		const float t = MIN((float)p_dt * _zoom_smooth, 1.0f);
		const float new_zoom = _zoom_current + (_zoom_target - _zoom_current) * t;
		if (Math::abs(new_zoom - _zoom_current) > 0.0001f) {
			_zoom_current = new_zoom;
			_spring_arm->set_length(_zoom_current);
		}
	}
}
