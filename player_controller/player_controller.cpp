#include "player_controller.h"

#include "core/config/engine.h"
#include "core/config/project_settings.h"
#include "core/math/math_funcs.h"
#include "core/templates/local_vector.h"
#include "scene/resources/3d/world_3d.h"
#include "servers/physics_3d/physics_server_3d.h"

namespace {
// Full double precision, truncated to float on use - identical precision to
// Godot's Math_PI/Math_TAU macros, defined locally so this file doesn't
// depend on locating core/math/math_defs.h in your particular checkout.
constexpr double kPi = 3.14159265358979323846;
constexpr double kTau = 6.28318530717958647692;

// Yaw (deg) of a horizontal direction, matching the convention used by
// set_rotation(Vector3(0, yaw, 0)) (yaw=0 -> facing -Z). Uses atan2 on the
// XZ components instead of Basis::get_euler(), which is gimbal-fragile once
// the source basis also carries pitch (as camera_pivot's does whenever you
// look up/down). No equivalent exists in locomotion_math.h, so this stays
// local rather than being force-fit into that header.
float _yaw_deg_from_forward(const Vector3 &p_dir_xz) {
	return Math::rad_to_deg(Math::atan2(-p_dir_xz.x, -p_dir_xz.z));
}
} //namespace

#include "animation_module/animation_tree_builder.h"
#include "animation_module/locomotion_math.h"

#include "scene/main/node.h"

// ── bind ─────────────────────────────────────────────────────────────────────
void PlayerController::_bind_methods() {
#define BF(m_name, m_min, m_max) \
	ClassDB::bind_method(D_METHOD("get_" #m_name), &PlayerController::get_##m_name); \
	ClassDB::bind_method(D_METHOD("set_" #m_name, "v"), &PlayerController::set_##m_name); \
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, #m_name, PROPERTY_HINT_RANGE, \
						 #m_min "," #m_max ",0.01"), \
			"set_" #m_name, "get_" #m_name);
#define BP(m_name, m_types) \
	ClassDB::bind_method(D_METHOD("get_" #m_name), &PlayerController::get_##m_name); \
	ClassDB::bind_method(D_METHOD("set_" #m_name, "p"), &PlayerController::set_##m_name); \
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, #m_name, \
						 PROPERTY_HINT_NODE_PATH_VALID_TYPES, m_types), \
			"set_" #m_name, "get_" #m_name);

	ADD_GROUP("Movement", "");
	BF(walk_speed, 1, 30)
	BF(sprint_speed, 1, 40)
	BF(run_speed, 1, 35)
	BF(walk_anim_speed, 0.5, 20)
	BF(run_anim_speed, 0.5, 25)
	BF(sprint_anim_speed, 0.5, 30)
	BF(crouch_anim_speed, 0.5, 15)
	BF(crouch_speed, 0.5, 10)
	// (ground accel/decel BF bindings removed - now curve-driven, see .h)
	BF(air_acceleration, 1, 50)
	BF(air_deceleration, 1, 50)
	BF(jump_velocity, 1, 30)
	BF(gravity_scale, 0.1, 10)
	BF(coyote_time, 0, 0.5)
	BF(jump_buffer_time, 0, 0.5)

	// NOTE: these are real degrees-per-second turn rates - range widened
	// again to accommodate the new higher defaults (near-instant tracking,
	// see player_controller.h).
	BF(mesh_turn_speed, 60, 3600)
	BF(move_turn_speed, 60, 3600)
	BF(turn_trigger_deg, 45, 175)
	BF(spine_look_clamp_deg, 0, 60) // renamed from head_look_clamp_deg, reduced range - see header
	BF(head_look_max_deg, 0, 120)
	BF(lean_amount_deg, 0, 45) // real visible degrees now - code divides for chain compounding internally
	BF(lean_smoothing, 1, 30)
	BF(spine_look_smoothing, 1, 40) // real interp-speed scale now, not the old 0-300 deg/sec range
	BF(forward_lean_amount_deg, -45, 45) // real visible degrees now, same reason as lean_amount_deg
	BF(lean_alpha_in_speed_forward, 1, 40)
	BF(lean_alpha_in_speed_strafe, 1, 40)
	BF(lean_alpha_in_speed_backward, 1, 40)
	BF(lean_alpha_out_speed, 0.2, 10)

	ADD_GROUP("Mantle", "");
	BF(mantle_falling_min_height, 0.1, 2)
	BF(mantle_falling_low_max_height, 0.5, 3)
	BF(mantle_falling_max_height, 0.5, 4)
	BF(mantle_automatic_min_height, 0.1, 2)
	BF(mantle_automatic_max_height, 0.2, 3)
	BF(mantle_grounded_min_height, 0.1, 2)
	BF(mantle_grounded_low_max_height, 0.5, 3)
	BF(mantle_grounded_max_height, 0.5, 4)

	ADD_GROUP("Landing", "");
	BF(land_heavy_fall_speed, 1, 30)

	// NEW
	ADD_GROUP("Ragdoll", "");
	BF(ragdoll_blend_out_time, 0, 3)

	ADD_GROUP("Node Paths", "");
	BP(camera_path, "Node3D")
	BP(mesh_path, "Node3D")
	BP(anim_player_path, "AnimationPlayer")
	BP(anim_tree_path, "AnimationTree")
	BP(mantle_forward_path, "RayCast3D")
	BP(mantle_ledge_path, "RayCast3D")
	BP(look_ik_path, "SkeletonModifier3D")
	BP(ragdoll_path, "SkeletonModifier3D") // NEW

#undef BF
#undef BP

	ClassDB::bind_method(D_METHOD("is_sprinting"), &PlayerController::is_sprinting);
	ClassDB::bind_method(D_METHOD("is_crouching"), &PlayerController::is_crouching);
	ClassDB::bind_method(D_METHOD("is_on_ground"), &PlayerController::is_on_ground);
	ClassDB::bind_method(D_METHOD("request_get_up", "from_back"), &PlayerController::request_get_up);

	// NEW
	ClassDB::bind_method(D_METHOD("request_ragdoll", "enable", "blend_time"),
			&PlayerController::request_ragdoll, DEFVAL(0.35f));
	ClassDB::bind_method(D_METHOD("is_ragdoll_active"), &PlayerController::is_ragdoll_active);

	// NEW: Rotation Mode + aiming
	ClassDB::bind_method(D_METHOD("get_rotation_mode"), &PlayerController::get_rotation_mode);
	ClassDB::bind_method(D_METHOD("set_rotation_mode", "mode"), &PlayerController::set_rotation_mode);
	ClassDB::bind_method(D_METHOD("set_aiming", "aiming"), &PlayerController::set_aiming);
	ClassDB::bind_method(D_METHOD("is_aiming"), &PlayerController::is_aiming);
	ADD_GROUP("Rotation Mode", "");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "rotation_mode", PROPERTY_HINT_ENUM,
						 "Velocity Direction,Looking Direction"),
			"set_rotation_mode", "get_rotation_mode");
	ClassDB::bind_method(D_METHOD("get_wants_mantle"), &PlayerController::get_wants_mantle);
	ClassDB::bind_method(D_METHOD("set_wants_mantle", "wants"), &PlayerController::set_wants_mantle);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "wants_mantle"), "set_wants_mantle", "get_wants_mantle");
	ClassDB::bind_method(D_METHOD("get_debug_anim_log"), &PlayerController::get_debug_anim_log);
	ClassDB::bind_method(D_METHOD("set_debug_anim_log", "on"), &PlayerController::set_debug_anim_log);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "debug_anim_log"), "set_debug_anim_log", "get_debug_anim_log");
	ClassDB::bind_method(D_METHOD("get_debug_foot_ik_off"), &PlayerController::get_debug_foot_ik_off);
	ClassDB::bind_method(D_METHOD("set_debug_foot_ik_off", "off"), &PlayerController::set_debug_foot_ik_off);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "debug_foot_ik_off"), "set_debug_foot_ik_off", "get_debug_foot_ik_off");
	// NEW: real ALS movement model selector - see MovementModel enum comment.
	ClassDB::bind_method(D_METHOD("get_movement_model"), &PlayerController::get_movement_model);
	ClassDB::bind_method(D_METHOD("set_movement_model", "model"), &PlayerController::set_movement_model);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "movement_model", PROPERTY_HINT_ENUM,
						 "Normal,Responsive,Sluggish"),
			"set_movement_model", "get_movement_model");
	// NOTE: turn_trigger_deg (the body-turn threshold) and
	// head_look_clamp_deg (the spine-lead threshold) are bound further
	// down in the Animation group, same as before - reused rather than
	// duplicated here.

	ADD_SIGNAL(MethodInfo("jumped"));
	ADD_SIGNAL(MethodInfo("landed"));
	ADD_SIGNAL(MethodInfo("crouch_changed",
			PropertyInfo(Variant::BOOL, "crouching")));
}

// ── notification ──────────────────────────────────────────────────────────────
void PlayerController::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY:
			_on_ready();
			break;
		case NOTIFICATION_PHYSICS_PROCESS:
			_on_physics_process(get_physics_process_delta_time());
			break;
		case NOTIFICATION_PROCESS:
			_on_process(get_process_delta_time());
			break;
	}
}

// ── ready ─────────────────────────────────────────────────────────────────────
void PlayerController::_on_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	_camera_pivot = Object::cast_to<Node3D>(
			!_camera_path.is_empty()
					? get_node_or_null(_camera_path)
					: get_node_or_null(NodePath("CameraPivot")));

	_mesh_root = Object::cast_to<Node3D>(
			!_mesh_path.is_empty()
					? get_node_or_null(_mesh_path)
					: get_node_or_null(NodePath("CharacterMesh")));

	if (!_anim_player_path.is_empty()) {
		_anim = Object::cast_to<AnimationPlayer>(
				get_node_or_null(_anim_player_path));
	}
	if (!_anim && _mesh_root) {
		_anim = Object::cast_to<AnimationPlayer>(
				_mesh_root->get_node_or_null(NodePath("AnimationPlayer")));
	}
	if (!_anim) {
		ERR_PRINT("PlayerController: could not resolve AnimationPlayer - check 'Anim Player Path' in the Inspector.");
	} else {
		// DIAGNOSTIC: re-added to help track down T-pose symptoms, which
		// happen specifically when an AnimationNodeAnimation in
		// animation_tree_builder.cpp references a clip name that doesn't
		// resolve (case-sensitive exact match required against what's
		// actually in your AnimationLibrary). Compare this list against
		// every leaf() call in animation_tree_builder.cpp, particularly
		// ALS_CLF_Pose / ALS_N_to_CLF / ALS_CLF_to_N if crouch is the one
		// T-posing. Remove once you've confirmed everything matches.
		LocalVector<StringName> anims;
		_anim->get_animation_list(&anims);
		print_line(vformat("[AnimCheck] AnimationPlayer reports %d clips:", anims.size()));
		for (const StringName &n : anims) {
			print_line(vformat("[AnimCheck]   '%s'", n));
		}

		// one-time pass that sets Loop Mode correctly on every clip (loop
		// for locomotion cycles, no-loop for one-shots like Land/Mantle/
		// GetUp/TurnInPlace/etc) - see kOneShotClips in
		// animation_tree_builder.cpp. Runs once here, never again.
		AnimationTreeBuilder::configure_loop_modes(_anim);
	}

	if (!_anim_tree_path.is_empty()) {
		_anim_tree = Object::cast_to<AnimationTree>(get_node_or_null(_anim_tree_path));
	}
	if (!_anim_tree) {
		ERR_PRINT("PlayerController: could not resolve AnimationTree - check 'Anim Tree Path' in the Inspector.");
	}
	if (_anim_tree && _anim) {
		AnimationTreeBuilder::configure(_anim_tree);
		_anim_tree->set_animation_player(_anim_tree->get_path_to(_anim));
		if (_mesh_root) {
			_anim_tree->set_root_node(_anim_tree->get_path_to(_mesh_root));
		}
		// Without this, Godot never extracts hip-bone motion into
		// get_root_motion_position()/get_root_motion_rotation(), so
		// mantle/get-up one-shots won't translate the capsule via
		// _apply_root_motion(). LEFT DISABLED: turning this on is what
		// reintroduced the forward-lean bug in testing - something about
		// this rig's hip track extraction (or its interaction with foot
		// IK below) is producing bad root motion. Re-enable only once
		// that's actually diagnosed; until then mantle/get-up one-shots
		// won't move the capsule, which is a known, deliberate tradeoff.
		// _anim_tree->set_root_motion_track(NodePath("Skeleton3D:mixamorig1_Hips"));

		_anim_tree->set_active(true);
		_anim_driver.bind(_anim_tree);
		_anim_driver.set_gait_speeds(_walk_speed, _run_speed, _crouch_speed);
	}

	if (!_mantle_forward_path.is_empty()) {
		_mantle_forward = Object::cast_to<RayCast3D>(get_node_or_null(_mantle_forward_path));
	}
	if (!_mantle_ledge_path.is_empty()) {
		_mantle_ledge = Object::cast_to<RayCast3D>(get_node_or_null(_mantle_ledge_path));
	}

	if (!_look_ik_path.is_empty()) {
		_look_ik = Object::cast_to<HeadLookFootIkModifier>(get_node_or_null(_look_ik_path));
	}
	if (!_look_ik) {
		// not a hard error - foot IK/head look are enhancements, everything
		// else keeps working without this node present
		print_line("PlayerController: Look Ik Path not set or invalid - head look and foot IK will be disabled.");
	}
	// Capsule setup moved ABOVE the _look_ik block - the IK distances below
	// now derive from _stand_col_height instead of being hardcoded, so they
	// stay correct if the capsule's height ever changes (matches real ALS's
	// own pattern of deriving distances from GetScaledCapsuleHalfHeight()
	// rather than hardcoding them - see the foot-IK glitching discussion).
	_col = Object::cast_to<CollisionShape3D>(
			get_node_or_null(NodePath("CollisionShape3D")));
	if (_col) {
		_cap = Object::cast_to<CapsuleShape3D>(_col->get_shape().ptr());
		// Whatever's actually authored in the scene, NOT an assumed
		// (0,0,0)/_stand_height - see _handle_crouch for why this matters.
		_stand_col_position = _col->get_position();
		if (_cap) {
			_stand_col_height = _cap->get_height();
		}
	}

	// LEFT DISABLED: same as root_motion_track above - re-enabling foot IK
	// is what reintroduced the forward-lean bug in testing. Suspect the
	// two-bone IK solve is fighting the animated hip/leg pose on this rig.
	// Re-enable once diagnosed.
	if (_look_ik) {
		_look_ik->set_foot_ik_enabled(!_debug_foot_ik_off);
		_look_ik->set_self_rid(get_rid());
		_look_ik->set_ground_collision_mask(2);
		// CHANGED: these were hardcoded absolute meters (0.25/1.0), tuned
		// implicitly against whatever capsule height happened to be
		// authored at the time - rescaling the character later would leave
		// these silently wrong (too short a ray, too tight a correction
		// clamp), which is exactly the kind of thing that causes feet to
		// glitch through the ground. Expressed as ratios of the capsule's
		// ACTUAL height instead, computed to reproduce your current tuned
		// feel exactly at today's height (1.9826609), but staying correct
		// automatically if that height ever changes.
		const float ratio_max_correction = 0.25f / 1.9826609f;
		const float ratio_ray_length = 1.0f / 1.9826609f;
		_look_ik->set_max_foot_correction(ratio_max_correction * _stand_col_height);
		_look_ik->set_foot_offset_smoothing(10.0f);
		_look_ik->set_foot_ray_length(ratio_ray_length * _stand_col_height);
	}
	// NEW: same "enhancement, not a hard requirement" treatment as _look_ik -
	// request_ragdoll() just no-ops (see below) if this never resolves.
	if (!_ragdoll_path.is_empty()) {
		_ragdoll = Object::cast_to<RagdollController>(get_node_or_null(_ragdoll_path));
	}
	if (!_ragdoll) {
		print_line("PlayerController: Ragdoll Path not set or invalid - request_ragdoll() will be a no-op.");
	}
	_anim_tree->set("parameters/StanceMachine/Stand_StopL/Scale/scale", 1.5f);
	_anim_tree->set("parameters/StanceMachine/Stand_StopR/Scale/scale", 1.5f);
	_als_curves.load("res://animation_data/als_all_curves.json");
	_sn_fwd = StringName("move_forward");
	_sn_back = StringName("move_backward");
	_sn_left = StringName("move_left");
	_sn_right = StringName("move_right");
	_sn_jump = StringName("jump");
	_sn_sprint = StringName("sprint");
	_sn_crouch = StringName("crouch");

	_gravity = (float)(double)GLOBAL_GET("physics/3d/default_gravity");

	Input::get_singleton()->set_mouse_mode(Input::MouseMode::MOUSE_MODE_CAPTURED);

	set_physics_process(true);
	set_process(true);
}

// ── input sample ──────────────────────────────────────────────────────────────
PlayerController::InputFrame PlayerController::_sample_input(Input *p_inp) const {
	return {
		p_inp->get_action_strength(_sn_fwd) - p_inp->get_action_strength(_sn_back),
		p_inp->get_action_strength(_sn_right) - p_inp->get_action_strength(_sn_left),
		p_inp->is_action_just_pressed(_sn_jump),
		p_inp->is_action_pressed(_sn_sprint),
		p_inp->is_action_pressed(_sn_crouch),
	};
}

// ── mantle probe ──────────────────────────────────────────────────────────────
// Two raycasts: _mantle_forward is a static child pointing straight ahead at
// roughly chest height, telling us there's a wall. _mantle_ledge gets
// repositioned every call to originate above-and-past that wall hit point and
// point straight down, telling us how tall the ledge actually is.
//
// This is a starting point, not a finished ledge-detection system - it will
// mantle onto anything walkable at the right height even if there's no room
// to stand once up there. If you get false-positive mantles, add a third
// raycast checking clearance above the ledge point before accepting it.
// NEW: takes the trace context - real ALS has three distinct profiles
// (Grounded/Automatic/Falling) with different min/max ledge heights, not
// one shared set. See the _mantle_* fields in the header for the real
// byte-exact values and which context each represents.
bool PlayerController::_update_mantle_probe(MantleContext p_context, MotionState &r_mantle_state) {
	if (!_mantle_forward || !_mantle_ledge) {
		return false;
	}
	if (!_mantle_forward->is_colliding()) {
		return false;
	}

	float min_height, low_max_height, max_height;
	switch (p_context) {
		case MantleContext::AUTOMATIC:
			min_height = _mantle_automatic_min_height;
			max_height = _mantle_automatic_max_height;
			// Automatic never reaches High in real ALS (0.8m ceiling is
			// below the 1.25m split) - collapse Low/High so the High
			// branch below can't fire.
			low_max_height = _mantle_automatic_max_height;
			break;
		case MantleContext::GROUNDED:
			min_height = _mantle_grounded_min_height;
			low_max_height = _mantle_grounded_low_max_height;
			max_height = _mantle_grounded_max_height;
			break;
		case MantleContext::FALLING:
		default:
			min_height = _mantle_falling_min_height;
			low_max_height = _mantle_falling_low_max_height;
			max_height = _mantle_falling_max_height;
			break;
	}

	const Vector3 wall_point = _mantle_forward->get_collision_point();
	const Vector3 feet = get_global_position();

	const Vector3 probe_origin = wall_point + Vector3(0.0f, max_height + 0.3f, 0.0f);
	_mantle_ledge->set_global_position(probe_origin);
	_mantle_ledge->force_raycast_update();

	if (!_mantle_ledge->is_colliding()) {
		return false;
	}

	const float ledge_height = _mantle_ledge->get_collision_point().y - feet.y;
	if (ledge_height < min_height) {
		return false; // low enough to just walk over, don't hijack it
	}
	if (ledge_height > max_height) {
		return false; // too tall for this context
	}
	r_mantle_state = (ledge_height <= low_max_height) ? MotionState::MANTLE_LOW : MotionState::MANTLE_HIGH;

	// Real ALS MapRangeClamped(MantleHeight, LowHeight, HighHeight,
	// LowStartPosition, HighStartPosition) -> seconds into the clip to start at.
	const bool is_high = (r_mantle_state == MotionState::MANTLE_HIGH);
	const float h_min = is_high ? MANTLE_HIGH_HEIGHT_MIN : MANTLE_LOW_HEIGHT_MIN;
	const float h_max = is_high ? MANTLE_HIGH_HEIGHT_MAX : MANTLE_LOW_HEIGHT_MAX;
	const float s_min = is_high ? MANTLE_HIGH_START_AT_MIN : MANTLE_LOW_START_AT_MIN;
	const float s_max = is_high ? MANTLE_HIGH_START_AT_MAX : MANTLE_LOW_START_AT_MAX;
	const float height_t = CLAMP((ledge_height - h_min) / (h_max - h_min), 0.0f, 1.0f);
	_mantle_start_position_s = Math::lerp(s_min, s_max, height_t);
	_mantle_play_rate = is_high ? MANTLE_HIGH_PLAY_RATE : MANTLE_LOW_PLAY_RATE;

	// NEW: capture the ACTUAL start offset, expressed relative to the
	// target's yaw (matching ALS's MakeRelativeTransform), not raw world
	// position - see _apply_mantle_correction for how this combines with
	// the ANIMATED offset (MANTLE_ANIM_START_FORWARD/DOWN).
	const Vector3 ledge_wall_normal = _mantle_forward->get_collision_normal();
	_mantle_target_pos = _mantle_ledge->get_collision_point() + ledge_wall_normal * 0.1f;
	// _yaw_deg_from_forward(dir) expects the desired FORWARD vector; we
	// want to end up facing away from the wall, i.e. forward = -ledge_wall_normal.
	_mantle_target_yaw = Math::deg_to_rad(_yaw_deg_from_forward(-ledge_wall_normal));

	const Vector3 world_delta = feet - _mantle_target_pos;
	const float cos_y = Math::cos(-_mantle_target_yaw);
	const float sin_y = Math::sin(-_mantle_target_yaw);
	_mantle_actual_offset = Vector3(
			world_delta.x * cos_y - world_delta.z * sin_y,
			world_delta.y,
			world_delta.x * sin_y + world_delta.z * cos_y);
	_mantle_actual_offset_yaw = _mesh_yaw - _mantle_target_yaw;
	_mantle_elapsed = 0.0f;
	return true;
}

// NEW: real ALS CalculateLandPrediction, traced from the AnimBP:
//   - only while falling faster than 2 m/s (FallSpeed < -200 cm/s), else 0
//   - direction = normalize(Vx, clamp(Vz, -4000..-200), Vy)
//   - distance  = MapRangeClamped(Vz, 0..-4000 -> 50..2000 cm)
//   - capsule sweep (the character's own radius / half-height) along it
//   - on a WALKABLE hit: curve(hit fraction) x (1 - Mask_LandPrediction)
// Mask_LandPrediction (set by the JumpWalk/JumpRun clips for the first half of
// the jump, then ramping off) is not applied: there is no per-clip curve read on
// this path, and the speed gate already keeps the prediction off right after
// take-off (the character is still rising).
float PlayerController::_calculate_land_prediction() {
	if (!_col || !_cap) {
		return 0.0f;
	}
	const Vector3 vel = get_velocity();
	const float fall_cms = vel.y * 100.0f;
	if (!(fall_cms < -200.0f)) {
		return 0.0f;
	}
	const Vector3 dir = Vector3(vel.x, CLAMP(vel.y, -40.0f, -2.0f), vel.z).normalized();
	const float dist_t = CLAMP(fall_cms / -4000.0f, 0.0f, 1.0f);
	const float dist = (50.0f + dist_t * (2000.0f - 50.0f)) * 0.01f; // cm -> m

	Ref<World3D> world = get_world_3d();
	if (world.is_null()) {
		return 0.0f;
	}
	PhysicsDirectSpaceState3D *space = world->get_direct_space_state();
	if (!space) {
		return 0.0f;
	}
	PhysicsDirectSpaceState3D::ShapeParameters params;
	params.shape_rid = _cap->get_rid();
	params.transform = _col->get_global_transform();
	params.motion = dir * dist;
	params.collision_mask = get_collision_mask();
	params.exclude.insert(get_rid());

	real_t safe = 1.0, unsafe = 1.0;
	// FIXED: no rest-info argument - Jolt Physics rejects it with an error on EVERY call
	// ("Providing rest info as part of cast_motion is not supported when using Jolt").
	if (!space->cast_motion(params, safe, unsafe) || unsafe >= 1.0) {
		return 0.0f; // nothing in range
	}
	// IsWalkable: with no rest info to read a normal from, probe the surface under the first
	// contact with a short downward ray. No ground within reach below the contact point means
	// the capsule touched something at its side (a wall) -> not walkable.
	const Vector3 contact_center = params.transform.origin + params.motion * (float)unsafe;
	const float half_h = _cap->get_height() * 0.5f * _col->get_global_transform().basis.get_scale().y;
	PhysicsDirectSpaceState3D::RayParameters ray;
	ray.from = contact_center;
	ray.to = contact_center - Vector3(0.0f, half_h + 0.15f, 0.0f);
	ray.collision_mask = get_collision_mask();
	ray.exclude.insert(get_rid());
	PhysicsDirectSpaceState3D::RayResult ray_hit;
	if (!space->intersect_ray(ray, ray_hit) || ray_hit.normal.y < Math::cos(get_floor_max_angle())) {
		return 0.0f;
	}
	return CLAMP(_eval_rotation_curve((float)unsafe, LAND_PREDICTION_CURVE, 2), 0.0f, 1.0f);
}

void PlayerController::set_debug_foot_ik_off(bool v) {
	_debug_foot_ik_off = v;
	if (_look_ik) {
		_look_ik->set_foot_ik_enabled(!v);
	}
}

// NEW: real ALS CanSprint, traced from ALS_Base_CharacterBP:
//   no movement input            -> false
//   Aiming                       -> false
//   VelocityDirection            -> MovementInputAmount > 0.9
//   LookingDirection             -> MovementInputAmount > 0.9 AND
//                                   |delta yaw(acceleration direction, control rotation)| < 50 deg
// The previous rule (forward > 2 x sideways, measured in the MESH's frame) flapped
// between Run and Sprint every few frames while the body was still turning during a
// quick direction change - each flip re-entered the sprint state, which is the
// "animation freezes / laggy when I change direction" bug.
bool PlayerController::_can_sprint() const {
	if (!_has_move_input || _aiming) {
		return false;
	}
	if (_move_input_amount <= 0.9f) {
		return false;
	}
	if (_rotation_mode == RotationMode::VELOCITY_DIRECTION || !_camera_pivot) {
		return true;
	}
	// Same basis the movement code builds the wish direction from.
	const Basis facing(Vector3::UP, _move_yaw);
	const Vector3 accel = facing.xform(Vector3(_move_input_local.x, 0.0f, -_move_input_local.y));
	const float accel_yaw = _yaw_deg_from_forward(accel);
	const float cam_yaw = _yaw_deg_from_forward(-_camera_pivot->get_global_transform().basis.get_column(2));
	return Math::abs(angle_difference_deg(cam_yaw, accel_yaw)) < 50.0f;
}

// ── turn-in-place trigger ─────────────────────────────────────────────────────
// No longer called from _resolve_motion_state (continuous rotation in
// _rotate_mesh handles all turning now, including large flicks) - left in
// place since removing it is just cleanup, not required for the fix. Uses
// atan2-derived yaw (see _yaw_deg_from_forward), not Basis::get_euler().y -
// the camera basis also carries pitch, and Euler decomposition of a
// combined yaw+pitch rotation is gimbal-fragile.
float PlayerController::_turn_delta_from_camera() const {
	if (!_camera_pivot) {
		return 0.0f;
	}
	const Vector3 cam_fwd = -_camera_pivot->get_global_transform().basis.get_column(2);
	const float camera_yaw_deg = _yaw_deg_from_forward(cam_fwd);
	const float body_yaw_deg = Math::rad_to_deg(_mesh_yaw);
	return angle_difference_deg(body_yaw_deg, camera_yaw_deg);
}

// ── public trigger for knockdown/get-up ───────────────────────────────────────
void PlayerController::request_get_up(bool p_from_back) {
	_knocked_down = true;
	_get_up_from_back = p_from_back;
}

// ── public trigger for physical-bones ragdoll (NEW) ───────────────────────────
// Mirrors request_get_up() above: this just flips a request flag / kicks off
// RagdollController and lets _on_physics_process / _resolve_motion_state pick
// it up on the next tick, same as every other one-shot-ish state here.
void PlayerController::request_ragdoll(bool p_enable, float p_blend_time) {
	if (!_ragdoll) {
		return; // enhancement, not a hard requirement - see _on_ready
	}

	if (p_enable) {
		if (_ragdoll_active) {
			return; // already ragdolling (or blending out of one) - ignore re-entry
		}
		_ragdoll->start_ragdoll();
		_ragdoll_active = true;
		// Ragdoll pre-empts anything else currently driving the body - a
		// mantle/turn-in-place/get-up root-motion one-shot in flight has no
		// business still owning movement once physics takes over.
		_one_shot_active = false;
		// Getting ragdolled cancels a pending knockdown request too - the
		// ragdoll's own eventual stop_ragdoll()->request_get_up() call
		// (see below) is what should trigger GetUp, not a stale flag.
		_knocked_down = false;
	} else {
		const float blend_time = p_blend_time > 0.0f ? p_blend_time : _ragdoll_blend_out_time;
		_ragdoll->stop_ragdoll(blend_time);
		// _ragdoll_active stays true - _on_physics_process polls
		// RagdollController::get_state() every tick and only hands control
		// back once the pose-snapshot blend-out actually finishes.
	}
}

// ── physics — movement, jump, gravity ────────────────────────────────────────
void PlayerController::_on_physics_process(double p_dt) {
	const float dt = (float)p_dt;

	// NEW: while RagdollController owns the skeleton (ACTIVE or mid
	// BLEND_OUT), normal movement is fully suspended - the capsule just
	// holds still where it was when ragdoll started. Repositioning the
	// capsule to track the ragdoll's hip bone once physics settles (or
	// continuously, for a "dragged along" feel) is a reasonable next step,
	// left out here to keep the first pass simple to verify, same spirit as
	// the mantle-probe and foot-IK caveats elsewhere in this module.
	if (_ragdoll_active) {
		if (_ragdoll && _ragdoll->get_state() == RagdollController::State::NONE) {
			_ragdoll_active = false; // blend-out finished this frame - fall through to normal control below
			request_get_up(false); // land the character in a GetUp one-shot instead of a hard snap to Idle
		} else {
			set_velocity(Vector3());
			return; // still ACTIVE or BLEND_OUT - RagdollController owns the pose this frame
		}
	}

	// while a one-shot (mantle/get-up/turn-in-place) owns the body, root
	// motion drives everything and normal input is ignored entirely
	if (_one_shot_active) {
		// NEW: real ALS mantle sets the transform directly (see
		// _apply_mantle_correction) rather than being root-motion-driven
		// like the other one-shots.
		if (_one_shot_state == MotionState::MANTLE_LOW || _one_shot_state == MotionState::MANTLE_HIGH) {
			_apply_mantle_correction(dt, _one_shot_state == MotionState::MANTLE_HIGH);
		} else {
			_apply_root_motion(dt);
		}
		if (!_anim_driver.is_current_motion(_one_shot_state)) {
			// NEW: confirmed via MantleEnd's real graph (Ctrl+C text
			// export) - it does exactly one thing, force
			// CharacterMovement->SetMovementMode(MOVE_Walking). Godot's
			// CharacterBody3D has no discrete movement-mode enum to reset,
			// and normal move_and_slide()-driven movement already resumes
			// automatically once _one_shot_active clears below - so this
			// is confirmed real ALS behavior with nothing left to port,
			// not an overlooked gap.
			_one_shot_active = false;
		}
		return;
	}

	InputFrame f = _sample_input(Input::get_singleton());
	// NEW: cached once per tick, before anything below reads it - see the
	// fix notes on the 0.04 velocity-threshold flicker bug.
	_has_move_input = (f.fwd * f.fwd + f.right * f.right) > 0.0001f;
	_move_input_amount = CLAMP(Math::sqrt(f.fwd * f.fwd + f.right * f.right), 0.0f, 1.0f);
	_move_input_local = Vector2(f.right, f.fwd);
	Vector3 vel = get_velocity();

	const bool was_grounded = _on_ground;
	_on_ground = is_on_floor();
	if (_on_ground) {
		_coyote_timer = _coyote_time;
		if (!was_grounded) {
			// NEW: real ALS Land_Light/Land_Heavy blend - byte-exact from
			// the actual AnimGraph's TwoWayBlend AlphaScaleBiasClamp
			// (bMapRange=true, InRange 750-1500 cm/s, OutRange 0.0-0.75 -
			// note it's capped at 0.75, never reaching pure Heavy). This
			// replaces the old discrete "_land_heavy" boolean threshold -
			// see LAND_SPEED_IN_MIN/MAX/OUT_MAX below.
			const float t = CLAMP((Math::abs(vel.y) - LAND_SPEED_IN_MIN) / (LAND_SPEED_IN_MAX - LAND_SPEED_IN_MIN), 0.0f, 1.0f);
			_land_speed_ratio = t * LAND_SPEED_OUT_MAX;
			_land_timer = 0.2f;
			emit_signal("landed");
		}
	} else {
		_coyote_timer -= dt;
	}

	if (f.jump_just) {
		_jump_buffer = _jump_buffer_time;
	} else {
		_jump_buffer -= dt;
	}

	_apply_gravity(dt, vel);
	_handle_crouch(f.crouch);
	_sprinting = !_crouching && f.sprint;

	// FIX (overshoot): this used to build wish straight off
	// _camera_pivot's raw basis - instant, unclamped - while _rotate_mesh
	// turns the visible body toward that same camera yaw at a CLAMPED
	// deg/sec rate. Two different sources of truth for "which way is
	// forward" (one instant, one rate-limited) meant that whipping the
	// camera fast enough made the capsule's movement direction snap ahead
	// of whatever the mesh had actually turned to face yet - the character
	// visibly outrunning its own turn animation. Driving wish from
	// _mesh_yaw instead - the exact value _rotate_mesh is already
	// clamping - means movement and visual facing share one value and can
	// never disagree, regardless of how fast the camera moves.
	//
	// NEW (Rotation Mode): the above only holds in LOOKING_DIRECTION mode
	// (or while aiming), where _mesh_yaw tracks the camera almost
	// instantly by design. In VELOCITY_DIRECTION mode the body
	// DELIBERATELY lags behind where it's actually moving (see
	// _rotate_mesh) - building wish off _mesh_yaw there would be circular
	// (input direction chasing a facing that's chasing the input), and
	// would make strafing feel wrong since the body is often facing
	// somewhere other than the camera. Input is always camera-relative in
	// that mode instead, same as any standard third-person controller;
	// only the body's OWN facing is decoupled from the camera.
	const bool looking_direction_effective = _aiming || _rotation_mode == RotationMode::LOOKING_DIRECTION || !_camera_pivot;
	const float wish_yaw = looking_direction_effective ? _mesh_yaw : Math::deg_to_rad(_yaw_deg_from_forward(-_camera_pivot->get_global_transform().basis.get_column(2)));

	Vector3 wish(0.0f, 0.0f, 0.0f);
	if ((f.fwd * f.fwd + f.right * f.right) > 0.0001f) {
		const Basis facing(Vector3::UP, wish_yaw);
		const Vector3 fwd = -facing.get_column(2);
		const Vector3 right = facing.get_column(0);
		wish = fwd * f.fwd + right * f.right;
		const float lsq = wish.length_squared();
		if (lsq > 1.0f) {
			wish *= 1.0f / Math::sqrt(lsq);
		}
		// NEW: capture the yaw this tick's wish/velocity is actually
		// anchored to - see _move_yaw comment in the header.
		_move_yaw = wish_yaw;
	}

	if (_pivot_phase == PivotPhase::NONE && _cached_frame_stance == Stance::STANDING && (_cached_frame_motion == MotionState::RUN || _cached_frame_motion == MotionState::SPRINT) && _anim_driver.get_motion_elapsed() > 0.1f) {
		const float speed_now = Vector2(vel.x, vel.z).length();
		if (speed_now < _pivot_speed_limit) {
			_pivot_phase = PivotPhase::FIRST;
			_pivot_phase_timer = _pivot_first_duration;
		}
	}

	if (_pivot_phase != PivotPhase::NONE) {
		_pivot_phase_timer -= dt;
		const Vector2 pivot_dir(CLAMP(_cached_strafe_ratio, -1.0f, 1.0f), CLAMP(_cached_forward_ratio, -1.0f, 1.0f));

		if (_pivot_phase == PivotPhase::FIRST) {
			const float envelope = CLAMP(1.0f - (_pivot_phase_timer / _pivot_first_duration), 0.0f, 1.0f);
			_anim_driver.set_pivot(pivot_dir, envelope);
			if (_pivot_phase_timer <= 0.0f) {
				_pivot_phase = PivotPhase::SECOND;
				_pivot_phase_timer = _pivot_second_duration;
			}
		} else {
			const float envelope = CLAMP(_pivot_phase_timer / _pivot_second_duration, 0.0f, 1.0f);
			_anim_driver.set_pivot(pivot_dir, envelope);
			if (_pivot_phase_timer <= 0.0f) {
				_pivot_phase = PivotPhase::NONE;
				_anim_driver.set_pivot(Vector2(), 0.0f);
			}
		}
	}

	// Same forward-dominance test as _resolve_motion_state's Sprint/Run
	// classification (mirrored here on raw input rather than
	// blend_direction to avoid a circular dependency - movement speed has
	// to be decided before blend_direction can be computed from the
	// resulting velocity). Keeping this in sync with that check is what
	// makes the animation you see match the speed you're actually moving
	// at: sprinting off-axis now plays Run AND moves at _run_speed,
	// instead of Run playing while still moving at full _sprint_speed.
	const bool sprint_forward_enough = f.fwd > Math::abs(f.right) * 2.0f;
	float move_speed;
	if (_crouching) {
		move_speed = _crouch_speed;
	} else if (_sprinting && sprint_forward_enough) {
		move_speed = _sprint_speed;
	} else if (_sprinting) {
		move_speed = _run_speed; // sprint held but off-axis - Run clip, Run speed
	} else {
		move_speed = _walk_speed;
	}

	_move_horizontal(dt, wish, move_speed, vel);
	_handle_jump(vel);

	// NEW: advance real foot-phase tracking (see GaitFootTiming) - must run
	// after _move_horizontal so vel reflects this tick's actual speed.
	if (_on_ground) {
		const float speed_xz = Math::sqrt(vel.x * vel.x + vel.z * vel.z);
		_advance_gait_phase(dt, speed_xz);
	}

	set_velocity(vel);
	move_and_slide();
	LocomotionFrame frame = _resolve_motion_state(vel); // non-const: mesh_scale is filled in below
	frame.mesh_scale = _mesh_root ? _mesh_root->get_global_transform().basis.get_scale().y : 1.0f;
	_cached_frame_stance = frame.stance;
	_cached_frame_motion = frame.motion;
	_anim_driver.update(frame, dt);

	_rotate_mesh(dt); // strafe_ratio/forward_ratio caching lines live inside here
}

// ── process — visuals only (smooth at any framerate) ─────────────────────────
void PlayerController::_on_process(double p_dt) {
	const float dt = (float)p_dt;
	const Vector3 vel = get_velocity();
	// NEW: _ragdoll_active guard alongside the existing _one_shot_active one -
	// RagdollController is writing bone poses directly, _rotate_mesh has
	// nothing useful to contribute (and would fight the ragdoll's own
	// tumble) until control is handed back.
	if (!_one_shot_active && !_ragdoll_active) {
		_rotate_mesh(dt);
	}
	_update_anim(dt, vel);
}

// ── gravity ───────────────────────────────────────────────────────────────────
void PlayerController::_apply_gravity(float p_dt, Vector3 &r_vel) const {
	if (!_on_ground) {
		r_vel.y -= _gravity * _gravity_scale * p_dt;
	}
}

// ── jump ──────────────────────────────────────────────────────────────────────
void PlayerController::_handle_jump(Vector3 &r_vel) {
	if (_jump_buffer > 0.0f && _coyote_timer > 0.0f) {
		r_vel.y = _jump_velocity;
		_jump_buffer = 0.0f;
		_coyote_timer = 0.0f;
		emit_signal("jumped");
	}
}

// ── crouch ────────────────────────────────────────────────────────────────────
void PlayerController::_handle_crouch(bool p_want) {
	if (p_want == _crouching || !_col || !_cap) {
		return;
	}
	if (p_want) {
		// FIX (crouch floating): this used to compute the crouch offset
		// against a hardcoded assumption that the standing collision shape
		// sits at local Vector3(0,0,0) with height _stand_height exactly.
		// If your scene's CollisionShape3D is actually positioned/sized
		// any other way (extremely common - e.g. an origin-at-feet rig
		// instead of origin-at-center), that assumption silently breaks
		// and the capsule's bottom doesn't stay planted when crouching,
		// which reads as floating (or sinking). Using the REAL captured
		// standing position/height from _on_ready instead keeps the
		// bottom fixed no matter how the shape was actually authored.
		_cap->set_height(_crouch_height);
		_col->set_position(_stand_col_position + Vector3(0.0f, -(_stand_col_height - _crouch_height) * 0.5f, 0.0f));
		_crouching = true;
	} else {
		_cap->set_height(_stand_col_height);
		_col->set_position(_stand_col_position);
		_crouching = false;
	}
	emit_signal("crouch_changed", _crouching);
}

// ── ALS movement curve evaluation ────────────────────────────────────────────
// See CurveKey/ACCEL_CURVE/DECEL_CURVE in the header for where these numbers
// come from (parsed byte-exact from Unreal's NormalMovement.uasset).
float PlayerController::_eval_movement_curve(float p_t, const CurveKey *p_keys, int p_count) {
	if (p_t <= p_keys[0].time) {
		return p_keys[0].value;
	}
	for (int i = 0; i < p_count - 1; i++) {
		if (p_t <= p_keys[i + 1].time) {
			if (p_keys[i].step) {
				return p_keys[i].value; // RCIM_Constant: hold, don't lerp
			}
			const float span = p_keys[i + 1].time - p_keys[i].time;
			const float a = span > 0.0001f ? (p_t - p_keys[i].time) / span : 0.0f;
			return Math::lerp(p_keys[i].value, p_keys[i + 1].value, a);
		}
	}
	return p_keys[p_count - 1].value;
}

// Mirrors ALS's real GetMappedSpeed(): 0 at idle, 1 at walk speed, 2 at run
// speed, 3 at sprint speed, piecewise linear between - this is the X-axis
// the curves above are keyed against, NOT raw speed directly.
float PlayerController::_get_mapped_speed(float p_speed_xz) const {
	if (p_speed_xz <= _walk_speed) {
		return _walk_speed > 0.0001f ? p_speed_xz / _walk_speed : 0.0f;
	} else if (p_speed_xz <= _run_speed) {
		return 1.0f + (p_speed_xz - _walk_speed) / MAX(_run_speed - _walk_speed, 0.0001f);
	}
	return 2.0f + (p_speed_xz - _run_speed) / MAX(_sprint_speed - _run_speed, 0.0001f);
}

// NEW: advances _gait_phase using whichever gait's real cycle length
// currently applies (by the same speed thresholds _get_mapped_speed uses),
// freezing while essentially stopped rather than resetting to 0 - a real
// planted foot stays where it is when you stop, it doesn't teleport back
// to the start of the cycle.
void PlayerController::_advance_gait_phase(float p_dt, float p_speed_xz) {
	if (p_speed_xz < 0.05f) {
		return; // frozen - keep whatever phase we last had
	}
	float cycle_length;
	if (p_speed_xz <= _walk_speed) {
		cycle_length = WALK_FOOT_TIMING.cycle_length_s;
	} else if (p_speed_xz <= _run_speed) {
		cycle_length = RUN_FOOT_TIMING.cycle_length_s;
	} else {
		cycle_length = SPRINT_FOOT_TIMING.cycle_length_s;
	}
	_gait_phase = Math::fmod(_gait_phase + p_dt / MAX(cycle_length, 0.0001f), 1.0f);
}

// NEW: true if the LEFT foot is the currently-planted/trailing foot per
// _gait_phase and the real marker timing for whichever gait _gait_phase was
// last advanced under. Since _gait_phase itself doesn't remember which
// gait it was advanced under between calls, this re-derives it from
// current speed - fine in practice since this is only queried right at a
// stop, where current speed still reflects the gait you were just in.
bool PlayerController::_left_foot_down() const {
	const Vector3 v = get_velocity();
	const float speed_xz = Math::sqrt(v.x * v.x + v.z * v.z);
	GaitFootTiming timing;
	if (speed_xz <= _walk_speed) {
		timing = WALK_FOOT_TIMING;
	} else if (speed_xz <= _run_speed) {
		timing = RUN_FOOT_TIMING;
	} else {
		timing = SPRINT_FOOT_TIMING;
	}
	// Left is "down" (weight-bearing/trailing) from its own marker until
	// the Right marker; Right is down from its marker around to the next
	// Left (wrapping).
	if (timing.left_norm <= timing.right_norm) {
		return _gait_phase >= timing.left_norm && _gait_phase < timing.right_norm;
	}
	return _gait_phase >= timing.left_norm || _gait_phase < timing.right_norm;
}

// NEW: real cubic Hermite (via Bezier) evaluation, ported from Unreal's
// FRichCurve::Eval for RCIM_Cubic keys - NOT a lerp. Matches Unreal's own
// formula: tangents are scaled by (segment length / 3) to form Bezier
// control points, then evaluated with the standard cubic Bezier blend.
float PlayerController::_eval_rotation_curve(float p_t, const RotCurveKey *p_keys, int p_count) {
	if (p_t <= p_keys[0].time) {
		return p_keys[0].value;
	}
	for (int i = 0; i < p_count - 1; i++) {
		const RotCurveKey &k1 = p_keys[i];
		const RotCurveKey &k2 = p_keys[i + 1];
		if (p_t <= k2.time) {
			const float diff = k2.time - k1.time;
			if (diff <= 0.0001f) {
				return k2.value;
			}
			const float alpha = (p_t - k1.time) / diff;
			const float one_third = 1.0f / 3.0f;
			const float p0 = k1.value;
			const float p3 = k2.value;
			const float p1 = p0 + (k1.leave_tangent * diff * one_third);
			const float p2 = p3 - (k2.arrive_tangent * diff * one_third);
			const float a = 1.0f - alpha;
			return a * a * a * p0 + 3.0f * a * a * alpha * p1 + 3.0f * a * alpha * alpha * p2 + alpha * alpha * alpha * p3;
		}
	}
	return p_keys[p_count - 1].value;
}

// ── horizontal movement ───────────────────────────────────────────────────────
// This is a direct port of Unreal's real UCharacterMovementComponent::
// CalcVelocity() + ApplyVelocityBraking() - not an approximation. The
// earlier move_toward-based version blended direction and magnitude
// together using one accel value, which is NOT what Unreal does and is
// why it felt icy/slidey when turning. Unreal keeps them separate:
//   - No input (or over max speed): ApplyVelocityBraking - friction
//     (proportional drag) + BrakingDeceleration (flat opposing accel)
//     combine to slow the vector down, in whatever direction it's
//     already pointed.
//   - Input held: direction is reoriented toward the input direction at
//     a rate driven by FRICTION (not MaxAcceleration!), speed magnitude
//     is preserved during that step, and THEN Acceleration*dt is added
//     to change magnitude, clamped to max speed.
void PlayerController::_move_horizontal(float p_dt, const Vector3 &p_wish,
		float p_speed, Vector3 &r_vel) const {
	const float vy = r_vel.y;
	r_vel.y = 0.0f;

	float accel = _air_acceleration;
	float decel = _air_deceleration;
	float friction = 0.0f; // no ground friction term in the air
	if (_on_ground) {
		const float speed_xz = Math::sqrt(r_vel.x * r_vel.x + r_vel.z * r_vel.z);
		const float mapped = _get_mapped_speed(speed_xz);
		// NEW: dispatch by movement model - see MovementModel enum comment.
		switch (_movement_model) {
			case MovementModel::RESPONSIVE:
				accel = _eval_rotation_curve(mapped, RESPONSIVE_ACCEL_CURVE, 4);
				decel = _eval_rotation_curve(mapped, RESPONSIVE_DECEL_CURVE, 4);
				friction = _eval_rotation_curve(mapped, RESPONSIVE_FRICTION_CURVE, 4);
				break;
			case MovementModel::SLUGGISH:
				accel = _eval_rotation_curve(mapped, SLUGGISH_ACCEL_CURVE, 4);
				decel = _eval_rotation_curve(mapped, SLUGGISH_DECEL_CURVE, 4);
				friction = _eval_rotation_curve(mapped, SLUGGISH_FRICTION_CURVE, 4);
				break;
			case MovementModel::NORMAL:
			default:
				accel = _eval_movement_curve(mapped, ACCEL_CURVE, 5);
				decel = _eval_movement_curve(mapped, DECEL_CURVE, 4);
				friction = _eval_movement_curve(mapped, FRICTION_CURVE, 4);
				break;
		}
	}

	const Vector3 wish_dir = p_wish.length_squared() > 0.0001f ? p_wish.normalized() : Vector3();
	const Vector3 acceleration_vec = wish_dir * accel; // UE's "Acceleration" member
	const bool zero_acceleration = acceleration_vec.length_squared() < 0.0001f;

	Vector3 vel_xz(r_vel.x, 0.0f, r_vel.z);
	const float max_speed = p_speed;
	const bool velocity_over_max = vel_xz.length_squared() > (max_speed * max_speed) + 0.01f;

	if (zero_acceleration || velocity_over_max) {
		const Vector3 old_vel = vel_xz;
		// ApplyVelocityBraking: friction (proportional) + BrakingDeceleration
		// (flat, opposing current direction) combined, every step.
		if (vel_xz.length_squared() > 0.0001f && (friction > 0.0f || decel > 0.0f)) {
			const Vector3 rev_accel = decel > 0.0f ? -decel * vel_xz.normalized() : Vector3();
			Vector3 new_vel = vel_xz + (-friction * vel_xz + rev_accel) * p_dt;
			if (new_vel.dot(old_vel) <= 0.0f) { // don't reverse direction
				new_vel = Vector3();
			}
			vel_xz = new_vel;
		}
		// Don't let braking pull us below max speed if we started over it
		// and are still trying to move that way.
		if (velocity_over_max && vel_xz.length_squared() < max_speed * max_speed && old_vel.dot(acceleration_vec) > 0.0f) {
			vel_xz = old_vel.normalized() * max_speed;
		}
	} else {
		// Friction reorients velocity DIRECTION toward the input direction
		// (magnitude preserved here - acceleration changes magnitude below).
		const float vel_size = vel_xz.length();
		const Vector3 target_dir_vel = wish_dir * vel_size;
		const float blend_t = MIN(p_dt * friction, 1.0f);
		vel_xz = vel_xz - (vel_xz - target_dir_vel) * blend_t;
	}

	if (!zero_acceleration) {
		vel_xz += acceleration_vec * p_dt;
		if (vel_xz.length_squared() > max_speed * max_speed) {
			vel_xz = vel_xz.normalized() * max_speed;
		}
	}

	r_vel.x = vel_xz.x;
	r_vel.z = vel_xz.z;
	r_vel.y = vy;
}

// ── mesh rotation — body always faces the camera ──────────────────────────
// Turns toward camera yaw every frame at a constant deg/sec rate, with the
// per-frame step clamped to whatever's actually left to turn. That clamp
// (not a lerp) is what rules out overshoot: the step can never exceed the
// remaining error, regardless of frame time or how fast you flick the
// mouse - unlike the old fixed-length TURN_IN_PLACE clip, which had no such
// clamp and is why turns used to overshoot.
//
// This also fixes a second bug: the body previously faced velocity
// direction while moving, not the camera, which pinned blend_direction to
// roughly (0, speed) any time the body was moving and meant the 6-way
// strafe blend space (LF/RF/LB/RB/L/R) could never actually trigger.
// Tracking the camera at all times means strafing/backpedaling now produces
// real lateral/backward blend_direction values.
void PlayerController::_rotate_mesh(float p_dt) {
	if (!_mesh_root || !_camera_pivot) {
		return;
	}

	const Transform3D cam_xform = _camera_pivot->get_global_transform();
	const float camera_yaw_deg = _yaw_deg_from_forward(-cam_xform.basis.get_column(2));
	const float camera_pitch_deg = Math::rad_to_deg(cam_xform.basis.get_euler().x);
	const float body_yaw_deg = Math::rad_to_deg(_mesh_yaw);

	const Vector3 vel = get_velocity();
	const bool moving = _has_move_input || (vel.x * vel.x + vel.z * vel.z) > 0.04f;

	// NEW (Rotation Mode, reworked again): moving ALWAYS faces the camera
	// now, regardless of rotation mode - "when running, face always
	// follows camera direction". Velocity Direction's distinct behavior is
	// idle-only.
	//
	// REWORKED threshold behavior: below _turn_trigger_deg, body holds
	// completely still (spine leans to follow instead, see below). Beyond
	// it, the body follows the camera at a constant LAG of exactly
	// _turn_trigger_deg - not "snap all the way to match the camera, then
	// hold again" like the previous version. Recomputed fresh every frame
	// from the current divergence, so it's a continuous follow-at-a-fixed-
	// offset rather than a discrete catch-up cycle - "goes toward the
	// direction I'm looking with the threshold" instead of fully closing
	// the gap. This also means no separate hysteresis state is needed
	// anymore (removed _idle_catching_up_to_camera entirely) - the
	// behavior is just a pure function of the current angle each frame.
	bool have_target = true;
	float target_yaw_deg = camera_yaw_deg;

	// REWORKED: LOOKING_DIRECTION used to track the camera continuously
	// even at idle - correct for MOVING (that part's unchanged below), but
	// at idle it meant the entire body (hips included) physically spun in
	// place every time the camera moved, with nothing but a static Idle
	// pose underneath. That's what was sweeping the feet in circles - not
	// a foot-IK bug, the whole rig was actually rotating. Real ALS never
	// continuously re-yaws an idle body to chase the camera either way -
	// it waits past a threshold, then plays a discrete Turn In Place clip
	// with real stepping. So: idle now uses the SAME threshold+lag
	// behavior for BOTH rotation modes - only MOVING (or aiming) still
	// tracks the camera instantly.
	if (moving || _aiming) {
		target_yaw_deg = camera_yaw_deg;
		have_target = true;
	} else {
		// Idle, either rotation mode now.
		const float raw_camera_diff_deg = angle_difference_deg(body_yaw_deg, camera_yaw_deg);
		if (Math::abs(raw_camera_diff_deg) > _turn_trigger_deg) {
			const float lag_sign = raw_camera_diff_deg < 0.0f ? -1.0f : 1.0f;
			target_yaw_deg = camera_yaw_deg - lag_sign * _turn_trigger_deg;
			have_target = true;
		} else {
			have_target = false; // below threshold - hold; spine follows instead, see below
		}
	}

	const float diff_deg = have_target ? angle_difference_deg(body_yaw_deg, target_yaw_deg) : 0.0f;

	// How many degrees the mesh actually turns THIS frame - needed both to
	// apply the rotation below and later (turn-rate lean contribution), so
	// it has to live outside the moving/idle branches, not just inside one
	// of them.
	float step_deg = 0.0f;
	if (moving) {
		// NEW: real ALS RInterpTo-style turn, using the NormalRotation
		// curve evaluated at the current mapped speed - replaces the old
		// flat _move_turn_speed clamp-step for the moving case. Unreal's
		// FMath::RInterpTo does: t = clamp(dt * InterpSpeed, 0, 1); result
		// = Lerp(current, target, t) - a proportional-remaining-distance
		// closer, not a fixed degrees/sec cap, so it naturally eases
		// rather than moving at constant angular speed.
		const Vector3 v = get_velocity();
		const float speed_xz = Math::sqrt(v.x * v.x + v.z * v.z);
		const float mapped = _get_mapped_speed(speed_xz);
		// NEW: dispatch by movement model - see MovementModel enum comment.
		float interp_speed;
		switch (_movement_model) {
			case MovementModel::RESPONSIVE:
				interp_speed = _eval_rotation_curve(mapped, RESPONSIVE_ROTATION_CURVE, 4);
				break;
			case MovementModel::SLUGGISH:
				interp_speed = _eval_rotation_curve(mapped, SLUGGISH_ROTATION_CURVE, 4);
				break;
			case MovementModel::NORMAL:
			default:
				interp_speed = _eval_rotation_curve(mapped, ROTATION_CURVE, 4);
				break;
		}
		const float t = CLAMP(interp_speed * p_dt, 0.0f, 1.0f);
		step_deg = diff_deg * t;
	} else {
		// Idle keeps the existing threshold+lag system - see the ROTATION_CURVE
		// comment in the header for why (ALS pairs its idle value with a
		// dedicated Turn-In-Place anim this project doesn't have).
		const float turn_speed_deg_s = _mesh_turn_speed;
		const float max_step_deg = turn_speed_deg_s * p_dt;
		// Clamp, don't lerp - this is the actual anti-overshoot guarantee.
		step_deg = CLAMP(diff_deg, -max_step_deg, max_step_deg);
	}
	_mesh_yaw += Math::deg_to_rad(step_deg);
	_mesh_root->set_rotation(Vector3(0.0f, _mesh_yaw, 0.0f));

	// NEW (Rotation Mode): head/spine look-follow must always track the
	// CAMERA specifically, never the body's turn target - those are the
	// same thing in LOOKING_DIRECTION mode, but diverge in
	// VELOCITY_DIRECTION mode (where diff_deg above tracks velocity
	// direction instead). Computed AFTER the step above using the fresh
	// post-step _mesh_yaw, so it still means "whatever's left after this
	// frame's rotation" (matching the original semantics) regardless of
	// which direction the body was actually turning toward this frame.
	const float camera_diff_deg = angle_difference_deg(Math::rad_to_deg(_mesh_yaw), camera_yaw_deg);

	if (_look_ik) {
		// NEW: head now tracks the camera directly, continuously, always -
		// not gated by the idle threshold system at all (that's body/spine
		// only). Clamped to _head_look_max_deg purely as a sanity limit
		// against a physically implausible neck twist, not a "how far can
		// it lead" tuning knob - unlike the spine below, this isn't
		// smoothed, since "always follow" means exactly that; the IK
		// modifier sets an absolute angle each frame rather than
		// integrating anything, so there's no runaway risk from applying
		// it directly.
		//
		// FIX (pitch inverted looking up/down): HeadLookFootIkModifier's
		// internal pitch convention runs opposite to the camera's - negate
		// here rather than touching that class, since this is the only
		// place camera pitch feeds into a head/neck rotation.
		const float head_yaw_deg = CLAMP(camera_diff_deg, -_head_look_max_deg, _head_look_max_deg);
		// CHANGED BACK: the head bone owns pitch directly again (see the fix
		// notes for _apply_head_look() above) - it no longer relies on the
		// Look additive layer for pitch. Still calling set_look_pitch() below
		// so LookSource keeps updating dynamically, in case the Look_*_Sweep
		// clips carry useful spine/neck data beyond the head bone - harmless
		// to keep even if it turns out those clips are head-only.
		_look_ik->set_look(head_yaw_deg, -camera_pitch_deg);
		_anim_driver.set_look_pitch(-camera_pitch_deg);

		// NEW: additive leaning (ALS terminology). Independent of the
		// set_look() call above - HeadLookFootIkModifier's spine-rotation
		// job and its head-look job are entirely separate code paths.
		//
		// FIX (spine rotating too far): _apply_spine_rotation applies the
		// SAME full delta to Hips, Spine1, Spine2, AND Spine3 - four bones,
		// each rotation relative to its parent, so it compounds to roughly
		// 4x the configured angle by the time it reaches the top of the
		// chain. Previously only _lean_amount_deg/_forward_lean_amount_deg
		// were manually pre-divided by you to compensate, while the spine
		// look-follow value below wasn't divided at all - dividing
		// everything here, in code, uniformly, so every tunable
		// consistently means "real visible degrees" and none of them need
		// manual compensation anymore.
		constexpr float kSpineChainBoneCount = 4.0f;

		// Banking roll: how hard we're strafing right now, taken from the
		// same blend-direction math the animation tree uses (so this and
		// the animation you see always agree on "how sideways" the motion
		// currently is). Normalized against sprint_speed as a rough "how
		// close to max lateral speed" reference - doesn't need to be exact,
		// it's a lean, not a physics simulation.
		const Vector2 blend = compute_blend_direction(vel, _move_yaw);
		const float strafe_ratio = CLAMP(blend.x / MAX(_sprint_speed, 0.01f), -1.0f, 1.0f);
		const float target_lean_deg = strafe_ratio * _lean_amount_deg;
		// move_toward, not lerp - same anti-snap reasoning as the turn-rate
		// clamp above: the lean can only change by a bounded amount per
		// frame, so it can't visibly pop even if strafe direction reverses
		// instantly (e.g. quickly tapping A then D).
		_current_lean_deg = Math::move_toward(_current_lean_deg, target_lean_deg, _lean_smoothing * p_dt);

		// NEW: forward/backward lean - same shape as the strafe roll
		// above, just reading blend.y (forward/back) instead of blend.x
		// (strafe), and writing to the pitch axis instead of roll. See the
		// header comment on _forward_lean_amount_deg for the sign caveat.
		const float forward_ratio = CLAMP(blend.y / MAX(_sprint_speed, 0.01f), -1.0f, 1.0f);
		const float target_forward_lean_deg = forward_ratio * _forward_lean_amount_deg;
		_current_forward_lean_deg = Math::move_toward(_current_forward_lean_deg, target_forward_lean_deg, _lean_smoothing * p_dt);

		// NEW: gate the lean to Run/Sprint only, matching the real ALS
		// AnimBP exactly (confirmed from the actual exported graph -
		// "Apply Leaning Additive to only the Run and Sprint animations").
		// Approximated here via actual XZ speed vs _walk_speed, since
		// _rotate_mesh runs before _resolve_motion_state has classified
		// this frame's MotionState - close enough in practice, and also
		// disabled while crouching (crouch's own gait tiers weren't
		// confirmed from the graph, safer to leave off than guess).
		const float speed_xz = Math::sqrt(vel.x * vel.x + vel.z * vel.z);
		const bool lean_gait_active = !_crouching && speed_xz > _walk_speed + 0.1f;
		const float lean_alpha_target = lean_gait_active ? 1.0f : 0.0f;

		// NEW: direction-scoped rise rate, matching ALS's per-direction
		// interp speeds rather than one flat value for every gait
		// direction. Uses blend.x/blend.y (already computed just above for
		// the banking/forward-lean targets) rather than re-deriving
		// direction from raw input - same convention the rest of this
		// function already follows for "which way is the body actually
		// moving," so a sprinting diagonal strafe is classified exactly
		// the same way here as it is for the lean amount itself.
		//
		// abs(blend.x) > abs(blend.y) -> strafe-dominant (left or right).
		// Otherwise forward/backward-dominant, split by sign: blend.y > 0
		// is forward (fast), blend.y <= 0 is backward/holding S (slowest).
		float rise_speed;
		if (Math::abs(blend.x) > Math::abs(blend.y)) {
			rise_speed = _lean_alpha_in_speed_strafe;
		} else if (blend.y > 0.0f) {
			rise_speed = _lean_alpha_in_speed_forward;
		} else {
			rise_speed = _lean_alpha_in_speed_backward;
		}

		// NEW: hard snap to zero when fully stationary, rather than easing
		// out at _lean_alpha_out_speed - that slow fade exists for
		// gait-to-gait transitions (Sprint->Walk), where you still want a
		// visible ease. At a genuine stop there's no gait to ease FROM,
		// so the lingering lean just reads as "stuck facing left/right."
		if (speed_xz < 0.05f) {
			_current_lean_alpha = 0.0f;
			_current_lean_deg = 0.0f;
			_current_forward_lean_deg = 0.0f;
		} else {
			const float alpha_speed = (lean_alpha_target > _current_lean_alpha) ? rise_speed : _lean_alpha_out_speed;
			_current_lean_alpha = Math::move_toward(_current_lean_alpha, lean_alpha_target, alpha_speed * p_dt);
		}

		// NEW: spine look-follow, simplified again now that the body's
		// threshold behavior itself changed. Since the body now maintains
		// a constant lag of _turn_trigger_deg (much larger than the
		// spine's own _spine_look_clamp_deg) for as long as it's actively
		// following, smoothed_camera_diff_deg (below) naturally stays
		// saturated at the spine's clamp for that whole duration - the
		// plain CLAMP below already gives "stays at the threshold when I
		// go over it" for free, no special-case pin state needed anymore.
		// It only eases back toward neutral once the body actually stops
		// following (divergence drops back under _turn_trigger_deg).
		// NEW: real ALS smooths the ROTATION itself (RInterpTo on the raw
		// camera yaw, byte-exact SmoothedAimingRotationInterpSpeed=10.0
		// from the AnimBP's CDO) and THEN computes the angle from that -
		// not the angle directly. This matters specifically when the BODY
		// snaps/turns quickly while the aim direction itself is changing
		// slowly: smoothing the angle directly re-couples it to every body
		// yaw change immediately, while smoothing the rotation first keeps
		// it independent. The previous version here had no smoothing at
		// all (a hard instantaneous snap to spine_target_deg) - this
		// replaces that, not just refines it.
		const float smooth_t = CLAMP(p_dt * _spine_look_smoothing, 0.0f, 1.0f);
		_smoothed_camera_yaw_deg = Math::rad_to_deg(Math::lerp_angle(
				Math::deg_to_rad(_smoothed_camera_yaw_deg), Math::deg_to_rad(camera_yaw_deg), smooth_t));
		const float smoothed_camera_diff_deg = angle_difference_deg(Math::rad_to_deg(_mesh_yaw), _smoothed_camera_yaw_deg);
		const float spine_target_deg = CLAMP(smoothed_camera_diff_deg, -_spine_look_clamp_deg, _spine_look_clamp_deg);
		if (speed_xz < 0.05f) {
			_current_spine_look_deg = 0.0f;
		} else {
			_current_spine_look_deg = spine_target_deg;
		}

		// NEW: real ALS horizontal look-sweep scrub (ForwardYawTime's
		// formula: MapRangeClamped(yaw, -180, 180, 0, 1)), reusing the
		// SAME smoothed yaw as the spine-look fix just above - both
		// ultimately come from the same SmoothedAimingAngle concept in
		// real ALS. See AnimationDriver::set_look_yaw_time for the
		// wrap-avoidance simplification this makes.
		//
		// NEW: real ALS actually switches between TWO sources for this,
		// confirmed from the AnimBP's own top-level state machine (its
		// transition condition literally reads RotationMode): camera-based
		// while LOOKING_DIRECTION, movement-INPUT-based while
		// VELOCITY_DIRECTION (so the spine/look anticipates where you're
		// about to move, not where the camera happens to point). Reuses
		// _move_yaw (the existing world-space input-direction yaw) and the
		// same smooth-then-derive-angle technique, with its own real
		// interp speed (InputYawOffsetInterpSpeed = 8.0, byte-exact).
		// Falls back to neutral (0.5, dead-center pose) with no input at
		// all, matching the real "No Input" sub-state.
		float look_yaw_time;
		if (_rotation_mode == RotationMode::VELOCITY_DIRECTION) {
			if (_has_move_input) {
				const float input_smooth_t = CLAMP(p_dt * 8.0f, 0.0f, 1.0f); // InputYawOffsetInterpSpeed
				_smoothed_input_yaw_deg = Math::rad_to_deg(Math::lerp_angle(
						Math::deg_to_rad(_smoothed_input_yaw_deg), _move_yaw, input_smooth_t));
				const float input_diff_deg = angle_difference_deg(Math::rad_to_deg(_mesh_yaw), _smoothed_input_yaw_deg);
				look_yaw_time = CLAMP((input_diff_deg + 180.0f) / 360.0f, 0.0f, 1.0f);
			} else {
				look_yaw_time = 0.5f; // real ALS's "No Input" neutral pose
			}
		} else {
			look_yaw_time = CLAMP((smoothed_camera_diff_deg + 180.0f) / 360.0f, 0.0f, 1.0f);
		}
		_anim_driver.set_look_yaw_time(look_yaw_time);

		// NEW: ALS-style Orientation Warping correction. Investigation
		// across many sprint-stop tests (including with camera held
		// perfectly still, ruling out every runtime turn/lean system)
		// showed the torso consistently twists the same direction on
		// EVERY stop, alternating lead foot or not - meaning the bias is
		// baked directly into the Stop_L/Stop_R clips' Spine keyframes
		// themselves, not something any of our runtime code was causing.
		// Rather than re-author the source mocap, apply a brief corrective
		// counter-rotation on top of the animated pose right when a stop
		// begins - the same principle real ALS uses (never trust the raw
		// clip's rotation output directly; force it toward the intended
		// facing). Edge-detected: starts a timed window the instant speed
		// crosses below the stop threshold, decays back to 0 after
		// _stop_correction_duration.
		const bool below_stop_threshold = speed_xz < 0.05f;
		if (below_stop_threshold && !_prev_speed_below_stop_threshold) {
			_stop_correction_timer = _stop_correction_duration;
		}
		_prev_speed_below_stop_threshold = below_stop_threshold;
		if (_stop_correction_timer > 0.0f) {
			_stop_correction_timer -= p_dt;
		}
		// REVERTED: suppressing the additive to alpha=0 correctly proved the
		// twist ISN'T coming from our spine system (it does nothing on top of
		// Hips when alpha=0, so if the twist persisted, it was already baked into
		// AnimationTree's own output). Combined with ruling out crossfade timing
		// on both the entry and exit transitions, and Ragdoll never firing, the
		// remaining conclusion is the Stop_L_Down/Stop_R_Down clips genuinely
		// rotate Hips in their own keyframes during real playback - contradicting
		// what scrubbing suggested, but that was very likely just hard to
		// perceive by eye. A counter-rotation on top is the correct fix after
		// all, since the twist needs to be CANCELED, not suppressed - resume
		// bisecting _stop_pose_correction_deg's sign/magnitude from here.
		const float stop_correction_y = (_stop_correction_timer > 0.0f) ? _stop_pose_correction_deg : 0.0f;
		// CHANGED: lean (forward/back pitch + left/right roll) no longer goes
		// through procedural spine-bone rotation - it's the real authored
		// LeanPose_* blend space now, layered additively in the AnimationTree
		// (see build_lean_blend_space()/AnimationDriver::set_lean()). Only the
		// yaw look-follow + stop-twist correction stay on this bone-IK path -
		// there's no authored equivalent for those in the real data.
		_look_ik->set_spine_rotation(Vector3(
											 0.0f,
											 (_current_spine_look_deg + stop_correction_y) / kSpineChainBoneCount,
											 0.0f),
				1.0f);

		// NEW: feed the real Lean blend space - reuses strafe_ratio/
		// forward_ratio computed just above (already clamped -1..1, exactly
		// what the blend space's axes expect), and _current_lean_alpha as the
		// gate (same Run/Sprint-only gating the bone rotation used to have).
		// NEW: turn-rate contribution - step_deg (computed above, this frame's
		// actual turn amount) divided by dt gives deg/sec. Combined with the
		// existing strafe-based value rather than replacing it, so strafing
		// and turning both still contribute when they happen together.
		//
		// VERIFY THE SIGN: turning right while running should lean the body
		// right. If it leans the wrong way when you test this, negate
		// turn_rate_deg_s below (Godot's Y-rotation sign convention can go
		// either way depending on how _mesh_yaw/_yaw_deg_from_forward are
		// defined in this project, and I don't have enough visibility into
		// that specific convention to guarantee it from here).
		const float turn_rate_deg_s = -step_deg / MAX(p_dt, 0.0001f);
		const float turn_lean = CLAMP(turn_rate_deg_s / _turn_lean_reference_deg_s, -1.0f, 1.0f);
		const float lean_lr = CLAMP(strafe_ratio * _lean_pose_scale + turn_lean * _turn_lean_scale, -1.0f, 1.0f);
		_anim_driver.set_lean(lean_lr, forward_ratio * _lean_pose_scale, _current_lean_alpha);
	}
}

// NEW: real ALS mantle, now fully traced (not approximated) from the actual
// MantleUpdate/MantleStart functions via a Ctrl+C text export:
//   1. AnimatedOffset = a CONSTANT offset relative to the target (0.65m
//      back, 2.0m down, same rotation as target) - "where the animation
//      assumes you started".
//   2. XY+Rotation blend independently from Z blend (ActualOffset toward
//      AnimatedOffset), each via its own curve-driven alpha.
//   3. Composite those, then blend the composite AWAY toward the pure
//      target (zero offset) via PositionAlpha - by curve's end you land
//      exactly on the ledge with no residual error.
//   4. A master BlendIn wraps all of that: blends from "just use my real
//      start offset, no correction at all" toward step 3's result -
//      prevents a pop right as the mantle begins.
void PlayerController::_apply_mantle_correction(float p_dt, bool p_high) {
	// Still consume root motion (even though we don't apply its
	// translation) so Godot's internal accumulator doesn't drift once the
	// one-shot ends and normal root-motion consumption resumes elsewhere.
	(void)_anim_driver.consume_root_motion_position();
	(void)_anim_driver.consume_root_motion_rotation();

	_mantle_elapsed += p_dt;

	const RotCurveKey *pos_curve = p_high ? MANTLE_HIGH_POSITION_CURVE : MANTLE_LOW_POSITION_CURVE;
	const RotCurveKey *xy_curve = p_high ? MANTLE_HIGH_XY_CURVE : MANTLE_LOW_XY_CURVE;
	const RotCurveKey *z_curve = p_high ? MANTLE_HIGH_Z_CURVE : MANTLE_LOW_Z_CURVE;
	const int pos_count = 4;
	const int xy_count = 2;
	const int z_count = p_high ? 3 : 2;

	// CORRECTED (pin-traced from MantleUpdate): the correction curves are
	// sampled at StartingPosition + Timeline.PlaybackPosition - i.e. in
	// ANIMATION time, offset by where the montage started - and the timeline
	// itself runs at PlayRate. The BlendIn track belongs to the timeline, so it
	// uses timeline time (no start offset). The previous pass sampled all of
	// them at raw elapsed seconds.
	const float timeline_t = _mantle_elapsed * _mantle_play_rate;
	const float anim_t = _mantle_start_position_s + timeline_t;
	const float pos_alpha = _eval_rotation_curve(anim_t, pos_curve, pos_count);
	const float xy_alpha = _eval_rotation_curve(anim_t, xy_curve, xy_count);
	const float z_alpha = _eval_rotation_curve(anim_t, z_curve, z_count);
	const float blend_in = _eval_rotation_curve(timeline_t, MANTLE_BLEND_IN_CURVE, 2);

	// Animated start offset, target-local (constant: same for Low/High).
	const Vector3 animated_offset(-MANTLE_ANIM_START_FORWARD, -MANTLE_ANIM_START_DOWN, 0.0f);
	const float animated_offset_yaw = 0.0f; // same rotation as target

	// Step 1/2: XY+Rotation and Z blend independently (ActualOffset -> AnimatedOffset).
	const float composite_x = Math::lerp(_mantle_actual_offset.x, animated_offset.x, xy_alpha);
	const float composite_z = Math::lerp(_mantle_actual_offset.z, animated_offset.z, xy_alpha);
	const float composite_yaw_rel = Math::lerp_angle(_mantle_actual_offset_yaw, animated_offset_yaw, xy_alpha);
	const float composite_y = Math::lerp(_mantle_actual_offset.y, animated_offset.y, z_alpha);

	// Step 3: blend the composite offset away toward zero (pure target) via PositionAlpha.
	const float corrected_x = Math::lerp(composite_x, 0.0f, pos_alpha);
	const float corrected_y = Math::lerp(composite_y, 0.0f, pos_alpha);
	const float corrected_z = Math::lerp(composite_z, 0.0f, pos_alpha);
	const float corrected_yaw_rel = Math::lerp_angle(composite_yaw_rel, 0.0f, pos_alpha);

	// Step 4: master BlendIn - from "just my real offset, uncorrected" to the above.
	const float raw_x = Math::lerp(_mantle_actual_offset.x, corrected_x, blend_in);
	const float raw_y = Math::lerp(_mantle_actual_offset.y, corrected_y, blend_in);
	const float raw_z = Math::lerp(_mantle_actual_offset.z, corrected_z, blend_in);
	const float final_yaw_rel = Math::lerp_angle(_mantle_actual_offset_yaw, corrected_yaw_rel, blend_in);

	// Rotate the target-local offset back into world space by the target's yaw.
	const float cos_y = Math::cos(_mantle_target_yaw);
	const float sin_y = Math::sin(_mantle_target_yaw);
	const Vector3 world_offset(
			raw_x * cos_y - raw_z * sin_y,
			raw_y,
			raw_x * sin_y + raw_z * cos_y);

	set_global_position(_mantle_target_pos + world_offset);

	_mesh_yaw = _mantle_target_yaw + final_yaw_rel;
	if (_mesh_root) {
		_mesh_root->set_rotation(Vector3(0.0f, _mesh_yaw, 0.0f));
	}
}

// ── root motion application (mantle / get-up / turn-in-place) ────────────────
void PlayerController::_apply_root_motion(float p_dt) {
	if (p_dt <= 0.0f) {
		return;
	}
	const Vector3 rm_pos = _anim_driver.consume_root_motion_position();
	const Quaternion rm_rot = _anim_driver.consume_root_motion_rotation();

	// translate: rotate the clip's local-space root delta into world space
	// using the mesh's current facing, then convert to a velocity for
	// move_and_slide (which internally applies velocity * physics delta)
	const Basis facing(Vector3::UP, _mesh_yaw);
	const Vector3 world_delta = facing.xform(rm_pos);
	set_velocity(world_delta / p_dt);
	move_and_slide();

	// rotate: accumulate root motion yaw into our own yaw tracking so
	// _rotate_mesh picks up cleanly once the one-shot ends
	_mesh_yaw += rm_rot.get_euler().y;
	if (_mesh_root) {
		_mesh_root->set_rotation(Vector3(0.0f, _mesh_yaw, 0.0f));
	}
}

// ── animation state resolution ────────────────────────────────────────────────
LocomotionFrame PlayerController::_resolve_motion_state(const Vector3 &p_vel) {
	LocomotionFrame frame;
	frame.stance = _crouching ? Stance::CROUCHING : Stance::STANDING;
	frame.blend_direction = compute_blend_direction(p_vel, _move_yaw);
	// NEW: actual current XZ speed, for stride/play-rate matching -
	// anim_speed (the reference/authored side of the ratio) gets set per
	// gait further down, once we know which one was actually chosen.
	frame.speed = Math::sqrt(p_vel.x * p_vel.x + p_vel.z * p_vel.z);

	// NEW: continuous gait blend for the nested WalkRun blend space (Stand
	// only) - independent of the discrete _sprinting toggle below, which
	// still governs which MotionState/clip set is picked. This ramps 0->1
	// by ACTUAL speed between _walk_speed and _run_speed, so the nested
	// blend space smoothly morphs WalkPose->Walk->RunPose->Run as you
	// accelerate, matching real ALS's continuous gait blending instead of
	// a hard cut between two states.
	frame.blend_gait = CLAMP((frame.speed - _walk_speed) / MAX(_run_speed - _walk_speed, 0.01f), 0.0f, 1.0f);

	// NEW: absolute highest priority - a ragdolling character shouldn't be
	// considered for GetUp/Land/Mantle/etc while physics still owns the
	// skeleton. This just keeps AnimationDriver's state machine parked on
	// the "Ragdoll" leaf (see animation_tree_builder.cpp) for the whole
	// ACTIVE+BLEND_OUT duration; RagdollController is what's actually
	// driving bone poses meanwhile, not this tree.
	if (_ragdoll_active) {
		frame.motion = MotionState::RAGDOLL;
		return frame;
	}

	// highest priority otherwise: an explicit knockdown request always wins
	if (_knocked_down) {
		_knocked_down = false;
		frame.motion = MotionState::GET_UP;
		frame.get_up_from_back = _get_up_from_back;
		_one_shot_active = true;
		_one_shot_state = MotionState::GET_UP;
		return frame;
	}

	if (_land_timer > 0.0f) {
		frame.motion = MotionState::LAND;
		frame.land_speed_ratio = _land_speed_ratio;
		return frame;
	}

	if (!_on_ground) {
		MotionState mantle_state;
		const bool moving_forward = frame.blend_direction.y > 0.5f;
		// NEW: airborne ledge grab uses ALS's real Falling profile.
		if (moving_forward && _update_mantle_probe(MantleContext::FALLING, mantle_state)) {
			frame.motion = mantle_state;
			frame.mantle_use_right_hand = _last_mantle_right_hand;
			frame.mantle_start_position_s = _mantle_start_position_s;
			_mantle_clip_right_hand = frame.mantle_use_right_hand;
			_last_mantle_right_hand = !_last_mantle_right_hand;
			_one_shot_active = true;
			_one_shot_state = mantle_state;
			return frame;
		}
		frame.motion = p_vel.y > 0.1f ? MotionState::JUMP : MotionState::FALL;
		// NEW: continuous FallLoop -> FallLoop_Fast blend, matching the same
		// _land_heavy_fall_speed threshold already used to pick Land Heavy
		// vs Light - a fast landing implies you were fast-falling on the
		// way down too, so reusing it keeps the two consistent instead of
		// introducing a second, separately-tuned threshold.
		frame.fall_speed_ratio = CLAMP(Math::abs(p_vel.y) / MAX(_land_heavy_fall_speed, 0.01f), 0.0f, 1.0f);
		// Real ALS Fall graph inputs (see AnimationDriver::update).
		frame.fall_velocity = p_vel.y;
		frame.land_prediction = (frame.motion == MotionState::FALL) ? _calculate_land_prediction() : 0.0f;
		return frame;
	}

	const bool moving = _has_move_input || (p_vel.x * p_vel.x + p_vel.z * p_vel.z) > 0.04f;

	// NEW: grounded mantle - didn't exist before (the probe only ever ran
	// while airborne). Real ALS has two grounded contexts: a manual
	// button-held one (Grounded, 0.5-2.5m, can reach High) and an
	// automatic no-input one for short ledges (Automatic, 0.4-0.8m, Low
	// only). Manual is checked first since its range is strictly larger.
	{
		MotionState mantle_state;
		const bool moving_forward = frame.blend_direction.y > 0.5f;
		const bool manual_hit = _wants_mantle && _update_mantle_probe(MantleContext::GROUNDED, mantle_state);
		const bool auto_hit = !manual_hit && moving && moving_forward &&
				_update_mantle_probe(MantleContext::AUTOMATIC, mantle_state);
		if (manual_hit || auto_hit) {
			frame.motion = mantle_state;
			frame.mantle_use_right_hand = _last_mantle_right_hand;
			frame.mantle_start_position_s = _mantle_start_position_s;
			_mantle_clip_right_hand = frame.mantle_use_right_hand;
			_last_mantle_right_hand = !_last_mantle_right_hand;
			_one_shot_active = true;
			_one_shot_state = mantle_state;
			return frame;
		}
	}

	if (!moving) {
		// FIX: TurnInPlace no longer sets _one_shot_active. Unlike
		// Mantle/GetUp (which genuinely need to own movement while root
		// motion translates the capsule through space), turn-in-place is
		// legs swiveling on a stationary character - there's no reason
		// input should be locked out while it plays, and doing so was
		// exactly what caused input to intermittently stop responding.
		//
		// Reported every tick while active (not just on the triggering
		// edge) so AnimationDriver's motion_changed bookkeeping doesn't
		// see IDLE the very next frame and yank the state machine back
		// before the clip's own internal AUTO-transition finishes on its
		// own - see the is_current_motion() poll in _update_anim that
		// clears _turn_in_place_active once that's actually happened.
		if (_turn_in_place_active) {
			frame.motion = MotionState::TURN_IN_PLACE;
			return frame;
		}
		const float turn_delta_deg = _turn_delta_from_camera();
		const TurnBucket bucket = classify_turn(turn_delta_deg);
		if (bucket != TurnBucket::NONE) {
			frame.motion = MotionState::TURN_IN_PLACE;
			frame.turn_delta_deg = turn_delta_deg;
			_turn_in_place_active = true; // edge-triggered - won't re-fire until cleared below
			return frame;
		}
		frame.motion = MotionState::IDLE;
		// NEW: real foot-phase, sampled right at the moment IDLE is
		// requested - see GaitFootTiming/_left_foot_down().
		frame.left_foot_down = _left_foot_down();
		return frame;
	}

	if (_crouching) {
		frame.motion = MotionState::WALK; // crouch has no run/sprint clips
		frame.anim_speed = _crouch_anim_speed;
		return frame;
	}

	// (Replaces the old direction-cone test, which compared velocity against the MESH's facing.)
	// Sprint = sprint key held AND real CanSprint (input based), AND real ActualGait: ALS only
	// animates Sprinting once speed exceeds RunSpeed + 10 cm/s. The latch adds hysteresis (leave
	// below RunSpeed - 10 cm/s) so noise around the threshold can't flap the state.
	const bool sprint_wanted = _sprinting && _can_sprint();
	_sprint_latched = sprint_wanted && (_sprint_latched ? frame.speed > (_run_speed - 0.10f) : frame.speed > (_run_speed + 0.10f));
	if (_sprint_latched) {
		// only the pure-forward Sprint clip exists - fall back to Run if
		// the player is sprint-strafing at an angle
		frame.motion = MotionState::SPRINT;
		frame.anim_speed = _sprint_anim_speed;
	} else {
		frame.motion = _sprinting ? MotionState::RUN : MotionState::WALK;
		frame.anim_speed = _sprinting ? _run_anim_speed : _walk_anim_speed;
	}
	return frame;
}

void PlayerController::_update_anim(float p_dt, const Vector3 &p_vel) {
	if (!_anim_tree) {
		return;
	}
	if (_land_timer > 0.0f) {
		_land_timer -= p_dt;
	}
	const LocomotionFrame frame = _resolve_motion_state(p_vel);
	_anim_driver.update(frame, p_dt);

	// NEW: real ALS directional lean while falling - reuses
	// frame.blend_direction (already computed from air velocity by
	// _resolve_motion_state), same normalization convention the grounded
	// lean uses for strafe/forward ratio. The alpha is no longer a flat
	// 1.0/0.0 while airborne - it's the real LeanInAirAmount curve, keyed
	// by vertical velocity (found via the actual AnimBP's
	// CalculateInAirLeanAmount node): full lean at zero vertical speed,
	// dipping through a reversed lean mid-fall, fading out at extreme
	// fall speed. Zero whenever grounded either way.
	const float fall_alpha = _on_ground ? 0.0f : _eval_rotation_curve(p_vel.y, LEAN_IN_AIR_CURVE, 5);
	const float fall_lr = CLAMP(frame.blend_direction.x / MAX(_sprint_speed, 0.01f), -1.0f, 1.0f);
	const float fall_fb = CLAMP(frame.blend_direction.y / MAX(_sprint_speed, 0.01f), -1.0f, 1.0f);
	_anim_driver.set_fall_lean(fall_lr, fall_fb, fall_alpha);
	if (_look_ik) {
		const char *clip_name = nullptr;
		float clip_time = -1.0f; // >= 0 overrides the driver's elapsed time (mantle starts mid-clip)
		switch (frame.motion) {
			case MotionState::GET_UP:
				clip_name = frame.get_up_from_back ? "ALS_CLF_GetUp_Back" : "ALS_CLF_GetUp_Front";
				break;
			case MotionState::LAND_ROLL:
				clip_name = "ALS_N_LandRoll_F";
				break;
			// NEW: mantles. The real FootLock / Enable_FootIK curves live on the
			// MONTAGES wrapping these clips (regenerated JSON aliases them onto the
			// sequence names), keyed in animation time - and a mantle starts
			// MID-clip at its height-dependent start position, playing at PlayRate.
			case MotionState::MANTLE_LOW:
				clip_name = _mantle_clip_right_hand ? "ALS_N_Mantle_1m_RH" : "ALS_N_Mantle_1m_LH";
				clip_time = _mantle_start_position_s + _mantle_elapsed * _mantle_play_rate;
				break;
			case MotionState::MANTLE_HIGH:
				clip_name = "ALS_N_Mantle_2m";
				clip_time = _mantle_start_position_s + _mantle_elapsed * _mantle_play_rate;
				break;
			default:
				break;
		}
		// NEW: states driven by the STANCE MACHINE (Stop, turn-in-place, stance
		// transitions) are identified by its current leaf rather than by MotionState
		// - the driver picks the L/R / bucket variant internally. Action motions
		// above take priority. Real clip play position is used for the time (curves
		// are keyed in clip time; the Stop clips play at 1.5x, so elapsed REAL time -
		// what the old Stop-only code used - made the lock engage late).
		CharString clip_storage;
		if (!clip_name) {
			const StringName leaf = _anim_driver.get_current_stance_leaf();
			bool use_turn_position = false;
			float fallback_rate = 1.0f;
			if (leaf == StringName("Stand_StopL")) {
				clip_name = "ALS_N_Stop_L_Down";
				fallback_rate = 1.5f;
			} else if (leaf == StringName("Stand_StopR")) {
				clip_name = "ALS_N_Stop_R_Down";
				fallback_rate = 1.5f;
			} else if (leaf == StringName("StandToCrouch")) {
				clip_name = "ALS_N_to_CLF";
			} else if (leaf == StringName("CrouchToStand")) {
				clip_name = "ALS_CLF_to_N";
			} else if (leaf == StringName("Stand_TurnInPlace") || leaf == StringName("Crouch_TurnInPlace")) {
				const StringName bucket = _anim_driver.get_turn_leaf();
				if (!String(bucket).is_empty()) {
					clip_storage = vformat("ALS_%s_TurnIP_%s", leaf == StringName("Stand_TurnInPlace") ? "N" : "CLF", String(bucket)).utf8();
					clip_name = clip_storage.get_data();
					use_turn_position = true;
				}
			}
			if (clip_name) {
				const float pos = use_turn_position ? _anim_driver.get_turn_leaf_position() : _anim_driver.get_stance_leaf_position();
				clip_time = (pos >= 0.0f) ? pos : _anim_driver.get_motion_elapsed() * fallback_rate;
			}
		}
		if (clip_name) {
			const float t = (clip_time >= 0.0f) ? clip_time : _anim_driver.get_motion_elapsed();
			const float lock_l = _als_curves.sample(clip_name, "FootLock_L", t, 0.0f);
			const float lock_r = _als_curves.sample(clip_name, "FootLock_R", t, 0.0f);
			_look_ik->set_curve_foot_lock(lock_l, lock_r);
			// NEW: Enable_FootIK_L/R - on the action montages it ramps 0 -> 1
			// near the END (IK is OFF while getting up / rolling / climbing,
			// then fades in). Clips without the curve (the Stop clips) fall back
			// to 1.0 = normal, fully-on locomotion IK.
			const float ik_l = _als_curves.sample(clip_name, "Enable_FootIK_L", t, 1.0f);
			const float ik_r = _als_curves.sample(clip_name, "Enable_FootIK_R", t, 1.0f);
			_look_ik->set_curve_foot_ik_enable(ik_l, ik_r);
		} else {
			_look_ik->set_curve_foot_lock(0.0f, 0.0f);
			_look_ik->set_curve_foot_ik_enable(1.0f, 1.0f);
		}
	}
	// NEW: clears once the TurnInPlace sub-machine's own internal
	// AUTO-transition has actually carried it back to Idle - not
	// something PlayerController drives, just observed.
	if (_turn_in_place_active && !_anim_driver.is_current_motion(MotionState::TURN_IN_PLACE)) {
		_turn_in_place_active = false;
	}
}
