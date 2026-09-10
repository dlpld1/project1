#pragma once

#include "animation_module/als_curve_data.h"
#include "animation_module/animation_driver.h"
#include "animation_module/climb_controller.h"
#include "animation_module/dodge_roll_controller.h"
#include "animation_module/locomotion_types.h"
#include "animation_module/ragdoll_controller.h"
#include "animation_module/swim_controller.h"
#include "animation_module/weapon_aim_ik.h"
#include "head_look_foot_ik_modifier.h"

#include "core/input/input.h"
#include "core/object/class_db.h"
#include "core/string/string_name.h"
#include "scene/3d/node_3d.h"
#include "scene/3d/physics/character_body_3d.h"
#include "scene/3d/physics/collision_shape_3d.h"
#include "scene/3d/physics/ray_cast_3d.h"
#include "scene/animation/animation_player.h"
#include "scene/animation/animation_tree.h"
#include "scene/resources/3d/capsule_shape_3d.h"

class PlayerController : public CharacterBody3D {
	GDCLASS(PlayerController, CharacterBody3D)

public:
	// NEW: matches the real ALS mechanic exactly (confirmed from the
	// actual exported AnimBP/CharacterBP: "Select Rotation Mode: Switch the
	// desired (default) rotation mode to Velocity or Looking Direction.
	// This will be the mode the character reverts back to when
	// un-aiming"). LOOKING_DIRECTION is what this class has always done -
	// body always turns to face the camera. VELOCITY_DIRECTION instead
	// faces wherever the character is actually moving, and holds its
	// current facing while idle (it does NOT snap to camera when you stop
	// - that's deliberate, matching ALS). Aiming (see set_aiming) always
	// forces LOOKING_DIRECTION regardless of this setting, then reverts to
	// whichever mode was selected here on release.
	enum class RotationMode : uint8_t {
		VELOCITY_DIRECTION,
		LOOKING_DIRECTION,
	};

private:
	// NEW: one keyframe of ALS's ground-movement curves (MaxAcceleration /
	// BrakingDeceleration), keyed by "MappedSpeed" (0=idle,1=walk,2=run,
	// 3=sprint). `step` mirrors Unreal's RCIM_Constant interp mode: hold
	// this key's value flat until the next key's time, then jump - instead
	// of lerping toward it. See ACCEL_CURVE/DECEL_CURVE and
	// _eval_movement_curve below.
	struct CurveKey {
		float time;
		float value;
		bool step;
	};
	// NEW: rotation-rate curves use cubic Hermite interpolation with real
	// tangent data (verified: all keys in NormalRotation.uasset are
	// RCIM_Cubic, unlike the movement curves above which are linear/step) -
	// a different struct because it needs both tangents, not a bool step
	// flag.
	struct RotCurveKey {
		float time;
		float value;
		float arrive_tangent;
		float leave_tangent;
	};

	AlsCurveData _als_curves;
	// ── tunables ─────────────────────────────────────────────────────────────
	// Matched to the Unreal ALS project's MovementModelTable ("Normal" row,
	// Standing stance), parsed from the DataTable's raw floats: Walk=175,
	// Run=375, Sprint=650 (Unreal units are cm/s, so /100 for m/s here).
	float _walk_speed = 1.75f; // ALS Standing Walk = 175 cm/s
	float _sprint_speed = 6.5f; // ALS Standing Sprint = 650 cm/s
	// NEW: separate speed for the RUN state - previously RUN reused
	// _sprint_speed (since RUN only ever triggered as the "sprint but
	// off-axis" fallback), which meant the Run clip - authored for a
	// slower gait - played while the character physically moved at full
	// sprint speed, i.e. visible foot sliding on top of the classification
	// bug fixed in _resolve_motion_state. Default sits between walk and
	// sprint; tune to whatever your Run clip was actually authored for.
	float _run_speed = 3.75f; // ALS Standing Run = 375 cm/s
	// ALS has no crouched Sprint (disabled while crouched); this single
	// crouch speed matches ALS's Crouching "Run" gait (200 cm/s), which is
	// the speed you get holding full forward input while crouched.
	float _crouch_speed = 2.0f; // ALS Crouching Run = 200 cm/s

	// NEW: whether a movement key was actually pressed THIS tick - cached
	// once, read by both _resolve_motion_state() and _rotate_mesh() so
	// neither has to rely on velocity magnitude alone to decide "moving,"
	// which flickers false for a frame or two during fast direction
	// reversals (velocity vector swings through ~0 magnitude even with
	// input still held). See the fix notes for the 0.04-threshold bug.
	bool _has_move_input = false;

	// NEW: how much the body's own turn rate contributes to Lean, on top of
	// the existing strafe-based contribution - see the fix notes for why
	// strafe alone barely shows anything while running forward and turning
	// the camera. _turn_lean_reference_deg_s is the turn rate (deg/sec)
	// that produces FULL lean contribution from this source - a reasonable
	// starting point is whatever _move_turn_speed is, since that's the
	// fastest the body can actually turn while moving.
	float _turn_lean_scale = 0.6f;
	float _turn_lean_reference_deg_s = 180.0f;

	enum class PivotPhase : uint8_t { NONE,
		FIRST,
		SECOND };
	PivotPhase _pivot_phase = PivotPhase::NONE;
	float _pivot_phase_timer = 0.0f;
	float _pivot_first_duration = 0.2f;
	float _pivot_second_duration = 0.25f;
	float _pivot_speed_limit = 2.0f;

	Stance _cached_frame_stance = Stance::STANDING;
	MotionState _cached_frame_motion = MotionState::IDLE;
	float _cached_strafe_ratio = 0.0f;
	float _cached_forward_ratio = 0.0f;

	// NEW: stride/play-rate matching (see LocomotionFrame::anim_speed and
	// wrap_with_time_scale() in animation_tree_builder.cpp). This is
	// "whatever speed the actual clip was mocapped/authored at" - NOT
	// necessarily the same as the movement speed above. Defaults equal
	// their movement-speed counterparts, so play rate = 1.0 (no change in
	// feel) until you actually measure your clips and correct these to
	// match - at which point the animation stops sliding any time the
	// character's real speed drifts from these (a speed buff, a slope,
	// sprint acceleration ramping up, etc). If you don't know your clips'
	// authored speed, leave these alone.
	float _walk_anim_speed = 1.75f; // = _walk_speed (ALS Walk = 175 cm/s)
	float _run_anim_speed = 3.75f; // = _run_speed (ALS Run = 375 cm/s)
	float _sprint_anim_speed = 6.5f; // ALS's real SprintSpeed (650 cm/s, per MovementModelTable's "Normal" row - not the Sluggish row's 600), matches _sprint_speed
	// Crouch clip's authored/mocap speed isn't in ALS's move-speed table
	// (that's baked into the clip's own root motion), so this keeps the
	// same anim_speed/_crouch_speed ratio as before rather than guessing
	// a new absolute number: 1.3022 / 2.5 (old speed) -> scaled to the new
	// 2.0 crouch speed.
	float _crouch_anim_speed = 1.0418f; // was 1.3022f (for old _crouch_speed = 2.5f)

	// NEW: see the RotationMode enum comment above.
	RotationMode _rotation_mode = RotationMode::LOOKING_DIRECTION; // default preserves existing behavior
	bool _aiming = false; // set via set_aiming() - wire to your own "hold to aim" input action

	// NEW: replaced the old flat ground accel/decel + two hand-tuned "stop
	// scale" hacks below with the real curve ALS uses. Parsed byte-exact
	// from the Unreal project's NormalMovement.uasset (a CurveVector keyed
	// by "MappedSpeed": 0=idle, 1=walk, 2=run, 3=sprint). Values converted
	// from Unreal's cm/s^2 to Godot's m/s^2 (/100). See _eval_movement_curve
	// and _get_mapped_speed in the .cpp. The old flat _acceleration/
	// _deceleration/_sprint_stop_decel_scale/_run_stop_decel_scale fields
	// are gone - this curve produces that same "sprint takes longer to
	// stop" feel, but for real (it's ALS's actual authored curve, not an
	// approximation), and now also varies ACCELERATION by speed, which the
	// flat constant never did.
	//
	// MaxAcceleration: flat 20 m/s^2 through walk+run, holds (RCIM_Constant
	// in the source curve - the drop is a step, not a ramp) right up until
	// just past run speed, then drops to 7.5 m/s^2 for sprint.
	static constexpr CurveKey ACCEL_CURVE[5] = {
		{ 0.0f, 20.0f, true }, { 1.0f, 20.0f, true }, { 2.0f, 20.0f, true },
		{ 2.1f, 7.5f, false }, { 3.0f, 7.5f, false }
	};
	// BrakingDeceleration: smooth linear ramp-down, 15 -> 12.5 -> 5 m/s^2.
	static constexpr CurveKey DECEL_CURVE[4] = {
		{ 0.0f, 15.0f, false }, { 1.0f, 15.0f, false },
		{ 2.0f, 12.5f, false }, { 3.0f, 5.0f, false }
	};
	// GroundFriction: this is the piece the first pass at this dropped,
	// which is why it felt icy - Unreal's real ApplyVelocityBraking()
	// combines THIS (a proportional/exponential drag on velocity) with
	// BrakingDeceleration (a constant term) every physics step; friction
	// alone is what actually kills the slide at walk/run speed, not
	// BrakingDeceleration. Also smooth linear ramp-down, 5 -> 4 -> 0.5.
	static constexpr CurveKey FRICTION_CURVE[4] = {
		{ 0.0f, 5.0f, false }, { 1.0f, 5.0f, false },
		{ 2.0f, 4.0f, false }, { 3.0f, 0.5f, false }
	};
	// NEW: ALS's real rotation interp-speed curve (NormalRotation.uasset),
	// keyed by the same MappedSpeed axis (0=idle,1=walk,2=run,3=sprint).
	// These are RInterpTo-style "interp speed" values, NOT degrees/second -
	// see _eval_rotation_curve/_rinterp_to_deg in the .cpp for how they're
	// actually used. Byte-exact from the asset, tangents included since
	// this curve is genuinely cubic (unlike the movement curves).
	// NOTE: these values are much slower than this project's existing
	// _move_turn_speed/_mesh_turn_speed (3600/2400 deg/s, deliberately
	// bumped up to KILL turn-lag per the comment above those fields) -
	// wiring this in for real will make turning noticeably slower/softer
	// than what this project currently has, reversing that earlier
	// tuning. Only applied to the MOVING case below; idle still uses the
	// existing threshold+lag system, since ALS pairs this curve's very
	// slow idle value (0.5) with a dedicated Turn-In-Place animation this
	// project doesn't have - using it raw at idle would look broken, not
	// authentic.
	static constexpr RotCurveKey ROTATION_CURVE[4] = {
		{ 0.0f, 0.5f, 6.489353f, 6.489353f },
		{ 1.0f, 4.0f, 0.0f, 0.0f },
		{ 2.0f, 5.0f, 3.792662f, 3.792662f },
		{ 3.0f, 20.0f, 26.585165f, 26.585165f }
	};
	float _air_acceleration = 6.0f;
	float _air_deceleration = 4.0f;
	float _jump_velocity = 6.5f;
	float _gravity_scale = 2.4f;
	float _coyote_time = 0.15f;
	float _jump_buffer_time = 0.12f;
	float _crouch_height = 0.9f;
	float _stand_height = 1.8f; // NOTE: no longer used by _handle_crouch - see _stand_col_height, captured from the actual scene in _on_ready instead. Left here in case you want it for something else; not inspector-exposed.
	// NOTE: these are real degrees-per-second turn rates. Bumped again from
	// 540/720 - now that camera follow is smooth (see PlayerCamera's
	// top_level position glide), the mesh's turn-rate cap became the most
	// noticeable source of lag when whipping the camera fast. Raised high
	// enough to read as near-instant while keeping the clamp mechanism
	// intact (still technically can never overshoot, per _rotate_mesh's
	// CLAMP - it just essentially never hits the cap now). Still exposed
	// in the Inspector (Animation group) if you want more of a deliberate
	// trailing-turn feel instead.
	float _mesh_turn_speed = 2400.0f; // idle turn rate, deg/sec (~6.7 rev/sec)
	float _move_turn_speed = 3600.0f; // moving turn rate, deg/sec (10 rev/sec)

	// mantle probe tunables - see _update_mantle_probe. All in meters.
	float _mantle_min_height = 0.4f; // below this, just walk over it, don't mantle
	float _mantle_low_max_height = 1.3f;
	float _mantle_high_max_height = 2.2f;

	// heavy vs light landing threshold - |velocity.y| at the moment of impact
	float _land_heavy_fall_speed = 8.0f;

	// REWORKED: in VELOCITY_DIRECTION mode while idle, this is the
	// threshold - how far the camera can diverge from body yaw before the
	// body starts turning at all. Below it, the body holds completely
	// still (only the spine leans to follow, see _spine_look_clamp_deg).
	// Beyond it, the body follows the camera at a constant LAG of exactly
	// this many degrees - not a "catch all the way up, then hold again"
	// cycle like the previous version. That continuous-lag model is also
	// what keeps the spine pinned at its own (smaller) clamp for the whole
	// time the body is actively following, with no special-case state
	// needed for it - see _rotate_mesh.
	float _turn_trigger_deg = 100.0f;

	// RENAMED from _head_look_clamp_deg - it was always the SPINE's
	// threshold, never the head's; misleading now that the head gets its
	// own real, separate tracking below. REDUCED again, 30 -> 18.
	float _spine_look_clamp_deg = 18.0f;

	// NEW: the head's own limit - separate from the spine's smaller
	// threshold above. The head now tracks the camera continuously and
	// always (not gated by the idle threshold system at all - that's
	// body/spine-only), so this exists purely as a sanity clamp against
	// a physically implausible neck twist, not a "how much can it lead"
	// tuning knob like the spine's. REDUCED 80 -> 55, still generous but
	// noticeably less head rotation than before.
	float _head_look_max_deg = 55.0f;

	// NEW: ALS-style "additive leaning" - drives
	// HeadLookFootIkModifier::set_spine_rotation(), which existed and was
	// fully implemented but never actually called until now. Two
	// components, combined into one spine rotation per frame:
	//   - Banking roll, proportional to how hard you're strafing (the
	//     local right/left component of velocity) - leans the torso INTO
	//     the sideways motion, same idea as a motorcycle leaning into a
	//     turn. Smoothed with move_toward (clamped step, not a lerp) for
	//     the same anti-snap reason turn speed itself is clamped rather
	//     than lerped elsewhere in this file.
	//   - Look-follow yaw: the spine leans toward the camera within its own
	//     clamp (_spine_look_clamp_deg), SMOOTHED the same way the banking
	//     roll is - previously this tracked the raw remaining angle
	//     directly with no smoothing at all, so when the body itself
	//     started a fast catch-up turn (near-instant turn speed), the
	//     remaining angle shrank just as fast, and the spine's lean
	//     "snapped back" to neutral in lockstep - technically continuous,
	//     but far too fast to read as anything but a snap. Smoothing the
	//     spine's own value independently means it eases back at its own
	//     pace regardless of how fast the body itself is rotating.
	// REWORKED: previously you had to manually pre-divide this by ~4
	// yourself to compensate for chain compounding (see
	// HeadLookFootIkModifier::_apply_spine_rotation - the same delta hits
	// Hips, Spine1, Spine2, AND Spine3, so a raw value here would show up
	// ~4x stronger by the time it reaches the top of the chain). That
	// division now happens in code (see kSpineChainBoneCount in
	// _rotate_mesh) instead, so this represents REAL VISIBLE degrees of
	// lean directly - consistent with _spine_look_clamp_deg and
	// _turn_trigger_deg, which were already real angles. Restored to a
	// value in that same real-degree scale.
	float _lean_amount_deg = 10.0f;
	float _lean_smoothing = 24.0f; // deg/sec the raw lean target can change by - separate from the alpha gate below
	// REWORKED: spine look-follow now gets its OWN, much faster rate -
	// it used to share _lean_smoothing with the banking/forward lean, but
	// that rate is intentionally slow (leans should ease, not snap). The
	// spine is supposed to track the camera closely, similar in spirit to
	// how the head tracks it with zero smoothing at all - sharing the
	// lean's slow rate was why the spine visibly lagged behind the head.
	// Default set high enough to read as near-instant while still being a
	// clamped move_toward (not a raw assignment like the head), so it
	// can't pop if you want a little easing left in it - push this even
	// higher (150-200) or drop the easing entirely (see _rotate_mesh) if
	// you want it to match the head exactly.
	float _spine_look_smoothing = 100.0f; // deg/sec
	float _current_spine_look_deg = 0.0f;
	// NEW: matches the real ALS AnimBP exactly (confirmed from the actual
	// exported graph) - leaning is masked OFF entirely below Run speed
	// ("Apply Leaning Additive to only the Run and Sprint animations"),
	// not continuously scaled from zero like our first pass did. That
	// meant plain walking was getting partial lean it was never supposed
	// to have. The mask itself also fades asymmetrically - fast ON, slow
	// OFF (ALS's real curve uses InterpSpeedIncreasing=20,
	// InterpSpeedDecreasing=1) - which is what actually prevents the
	// forward-then-backward throw: the lean snaps in almost instantly
	// when you cross into Run/Sprint, but eases back out gradually
	// instead of yanking back the moment you drop below that speed.
	// REWORKED: split into three direction-scoped rates instead of one flat
	// value - matches real ALS more closely, where the leaning additive's
	// mask doesn't turn on at the same rate for every gait direction.
	// Forward is snappiest (the "hero" direction, most polished clips),
	// strafe is a bit slower to ease in, and holding S (backward) is
	// slowest of all - backward gaits read as weightier/less responsive in
	// the source material, and easing the lean in slower there reads as
	// consistent with that rather than fighting it.
	float _lean_alpha_in_speed_forward = 20.0f; // per second, alpha rising while moving forward-dominant
	float _lean_alpha_in_speed_strafe = 12.0f; // per second, alpha rising while strafing left/right
	float _lean_alpha_in_speed_backward = 6.0f; // per second, alpha rising while holding S (backward-dominant)
	float _lean_alpha_out_speed = 1.0f;
	// per second, alpha falling (dropping back to Walk/Idle) - shared, direction doesn't matter on the way out
	// NEW: scales strafe_ratio/forward_ratio (both -1..1) before they reach
	// the real Lean blend space - lower = less extreme lean pose. The old
	// _lean_amount_deg/_forward_lean_amount_deg tunables no longer apply
	// here (those only ever fed the old procedural bone rotation) - this is
	// the one that controls lean intensity now.
	float _lean_pose_scale = 0.5f;

	// NEW: forward/backward lean - tips the torso forward while
	// accelerating/moving forward, and back while moving backward, the
	// same shape as the strafe roll above but on the pitch axis instead of
	// roll. Shares _lean_smoothing rather than adding a second smoothing
	// knob - no strong reason for these two to move at different rates.
	// NOTE ON SIGN: which way "positive" tips is determined by your rig's
	// bone axes, not something derivable from this code - if it leans
	// backward while moving forward, just flip the sign on this value
	// (negative is a valid, intended way to use this field). REWORKED same
	// as _lean_amount_deg above - real visible degrees now, code divides
	// internally.
	float _forward_lean_amount_deg = 10.0f;

	// NEW: how long RagdollController blends the ragdoll's resting pose back
	// into whatever the AnimationTree is animating (typically GetUp) once
	// request_ragdoll(false) is called. See RagdollController::stop_ragdoll().
	float _ragdoll_blend_out_time = 0.35f;
	bool _prev_speed_below_stop_threshold = true;
	float _stop_correction_timer = 0.0f;
	float _stop_correction_duration = 0.4f;
	float _stop_pose_correction_deg = 8.0f;

	NodePath _camera_path;
	NodePath _anim_player_path;
	NodePath _anim_tree_path;
	NodePath _mesh_path;
	NodePath _mantle_forward_path; // RayCast3D, roughly chest height, pointing forward
	NodePath _mantle_ledge_path; // RayCast3D, repositioned in code, points down
	NodePath _look_ik_path; // HeadLookFootIkModifier, must be a child of your Skeleton3D
	NodePath _ragdoll_path; // NEW: RagdollController, must ALSO be a child of your Skeleton3D

	// ── cached pointers (resolved once in _on_ready) ──────────────────────
	Node3D *_camera_pivot = nullptr;
	Node3D *_mesh_root = nullptr;
	CollisionShape3D *_col = nullptr;
	CapsuleShape3D *_cap = nullptr;
	// Captured once in _on_ready, from whatever's actually authored in the
	// scene - see _handle_crouch for why this replaced a hardcoded
	// Vector3(0,0,0)/_stand_height assumption.
	Vector3 _stand_col_position;
	float _stand_col_height = 0.0f;
	AnimationPlayer *_anim = nullptr;
	AnimationTree *_anim_tree = nullptr;
	RayCast3D *_mantle_forward = nullptr;
	RayCast3D *_mantle_ledge = nullptr;
	HeadLookFootIkModifier *_look_ik = nullptr;
	RagdollController *_ragdoll = nullptr; // NEW

	AnimationDriver _anim_driver;

	// ── cached input StringNames (hashed once, int-compared every tick) ──────
	StringName _sn_fwd, _sn_back, _sn_left, _sn_right;
	StringName _sn_jump, _sn_sprint, _sn_crouch;

	// ── cached gravity ────────────────────────────────────────────────────────
	float _gravity = 9.8f;

	// ── state ─────────────────────────────────────────────────────────────────
	bool _on_ground = false;
	bool _sprinting = false;
	bool _crouching = false;
	float _coyote_timer = 0.0f;
	float _jump_buffer = 0.0f;
	float _land_timer = 0.0f;
	bool _land_heavy = false;
	float _mesh_yaw = 0.0f;
	// NEW: the yaw wish/velocity was actually built from this physics tick -
	// deliberately NOT the same as the live _mesh_yaw, which can keep
	// rotating (chasing the camera at near-instant rate) several times per
	// physics tick at high refresh rates. Decomposing velocity against a
	// _mesh_yaw that's since moved on introduces a phantom strafe component
	// that never actually happened - this snapshot is what blend_direction
	// should actually be measured against, for both MotionState
	// classification and the banking lean target.
	float _move_yaw = 0.0f;
	float _current_lean_deg = 0.0f; // smoothed banking roll, see _lean_smoothing
	float _current_forward_lean_deg = 0.0f; // smoothed forward/back lean, see _forward_lean_amount_deg
	float _current_lean_alpha = 0.0f; // 0-1, gates both of the above - see _lean_alpha_in_speed/_lean_alpha_out_speed

	// one-shot bookkeeping - while true, normal input-driven movement/rotation
	// is suspended in favor of root motion (see _apply_root_motion)
	bool _one_shot_active = false;
	MotionState _one_shot_state = MotionState::IDLE;

	bool _knocked_down = false;
	bool _get_up_from_back = false;
	bool _last_mantle_right_hand = false; // alternated for visual variety

	// NEW: true for the duration RagdollController owns the skeleton
	// (ACTIVE or BLEND_OUT) - while true, _on_physics_process/_update_anim
	// should skip normal movement/animation-state resolution the same way
	// _one_shot_active already suspends it for root-motion one-shots. See
	// request_ragdoll() and the integration notes at the bottom of this file.
	bool _ragdoll_active = false;

	// ── private methods ───────────────────────────────────────────────────────
	void _on_ready();
	void _on_physics_process(double p_dt);
	void _on_process(double p_dt);

	struct InputFrame {
		float fwd, right;
		bool jump_just, sprint, crouch;
	};
	InputFrame _sample_input(Input *p_inp) const;

	void _apply_gravity(float p_dt, Vector3 &r_vel) const;
	void _handle_jump(Vector3 &r_vel);
	void _handle_crouch(bool p_want);
	void _move_horizontal(float p_dt, const Vector3 &p_wish,
			float p_speed, Vector3 &r_vel) const;
	// NEW: real ALS ground accel/decel, replacing the old flat constants -
	// see the ACCEL_CURVE/DECEL_CURVE comment above for where the numbers
	// come from.
	static float _eval_movement_curve(float p_t, const CurveKey *p_keys, int p_count);
	static float _eval_rotation_curve(float p_t, const RotCurveKey *p_keys, int p_count);
	float _get_mapped_speed(float p_speed_xz) const;
	void _rotate_mesh(float p_dt);

	// new animation-side logic
	void _update_anim(float p_dt, const Vector3 &p_vel);
	LocomotionFrame _resolve_motion_state(const Vector3 &p_vel);
	bool _update_mantle_probe(MotionState &r_mantle_state) const;
	float _turn_delta_from_camera() const;
	void _apply_root_motion(float p_dt);

	bool _turn_in_place_active = false; // NEW: polled, but never blocks input - see _resolve_motion_state
protected:
	static void _bind_methods();

public:
	PlayerController() {}
	~PlayerController() {}

	void _notification(int p_what);

	// call this from wherever your damage/fall/stagger system decides the
	// character is knocked down - there's no ragdoll system here, so this is
	// the manual trigger point for GetUp.
	void request_get_up(bool p_from_back);

	// NEW: manual trigger point for physical-bones ragdoll, mirrors
	// request_get_up() above. p_enable=true calls RagdollController::start_ragdoll()
	// and sets _ragdoll_active so _on_physics_process/_update_anim stop
	// driving normal movement/animation (same pattern _one_shot_active
	// already uses for root-motion one-shots). p_enable=false calls
	// RagdollController::stop_ragdoll(p_blend_time), which snapshots the
	// ragdoll's resting pose and starts blending it toward the animated
	// pose (presumably GetUp, via request_get_up()) over p_blend_time
	// seconds; _ragdoll_active should stay true until RagdollController's
	// state reaches State::NONE (poll get_state() once per frame), THEN
	// resume normal control.
	//
	// player_controller.cpp wasn't part of the files handed to me, so the
	// body isn't implemented here - see INTEGRATION_NOTES.md for the exact
	// call sites (request_ragdoll() itself, plus the _ragdoll_active guards
	// in _on_physics_process/_update_anim and the RAGDOLL travel() request
	// in _resolve_motion_state).
	void request_ragdoll(bool p_enable, float p_blend_time = 0.35f);

	bool is_ragdoll_active() const { return _ragdoll_active; }

	// NEW: Rotation Mode + aiming, matching real ALS. Call set_aiming(true)
	// from whatever input action you want to use for aim-down-sights/
	// aiming; it overrides rotation_mode with LOOKING_DIRECTION for as
	// long as it's held, then reverts automatically. rotation_mode itself
	// is what "reverts back to" - toggle it (e.g. from a gameplay ability,
	// a menu, always-VELOCITY for a melee character, etc.) independent of
	// aiming.
	RotationMode get_rotation_mode() const { return _rotation_mode; }
	void set_rotation_mode(RotationMode v) { _rotation_mode = v; }
	void set_aiming(bool v) { _aiming = v; }
	bool is_aiming() const { return _aiming; }
	// (idle realign is now angle-threshold based - see get/set_turn_trigger_deg)

	// inspector getters/setters — only what the editor actually needs
	float get_walk_speed() const { return _walk_speed; }
	void set_walk_speed(float v) { _walk_speed = v; }
	float get_sprint_speed() const { return _sprint_speed; }
	void set_sprint_speed(float v) { _sprint_speed = v; }
	float get_run_speed() const { return _run_speed; }
	void set_run_speed(float v) { _run_speed = v; }
	float get_walk_anim_speed() const { return _walk_anim_speed; }
	void set_walk_anim_speed(float v) { _walk_anim_speed = v; }
	float get_run_anim_speed() const { return _run_anim_speed; }
	void set_run_anim_speed(float v) { _run_anim_speed = v; }
	float get_sprint_anim_speed() const { return _sprint_anim_speed; }
	void set_sprint_anim_speed(float v) { _sprint_anim_speed = v; }
	float get_crouch_anim_speed() const { return _crouch_anim_speed; }
	void set_crouch_anim_speed(float v) { _crouch_anim_speed = v; }
	float get_crouch_speed() const { return _crouch_speed; }
	void set_crouch_speed(float v) { _crouch_speed = v; }
	// (ground accel/decel are no longer exposed as flat float tunables -
	// see ACCEL_CURVE/DECEL_CURVE above)
	float get_air_acceleration() const { return _air_acceleration; }
	void set_air_acceleration(float v) { _air_acceleration = v; }
	float get_air_deceleration() const { return _air_deceleration; }
	void set_air_deceleration(float v) { _air_deceleration = v; }
	float get_jump_velocity() const { return _jump_velocity; }
	void set_jump_velocity(float v) { _jump_velocity = v; }
	float get_gravity_scale() const { return _gravity_scale; }
	void set_gravity_scale(float v) { _gravity_scale = v; }
	float get_coyote_time() const { return _coyote_time; }
	void set_coyote_time(float v) { _coyote_time = v; }
	float get_jump_buffer_time() const { return _jump_buffer_time; }
	void set_jump_buffer_time(float v) { _jump_buffer_time = v; }
	float get_mesh_turn_speed() const { return _mesh_turn_speed; }
	void set_mesh_turn_speed(float v) { _mesh_turn_speed = v; }
	float get_move_turn_speed() const { return _move_turn_speed; }
	void set_move_turn_speed(float v) { _move_turn_speed = v; }

	float get_mantle_min_height() const { return _mantle_min_height; }
	void set_mantle_min_height(float v) { _mantle_min_height = v; }
	float get_mantle_low_max_height() const { return _mantle_low_max_height; }
	void set_mantle_low_max_height(float v) { _mantle_low_max_height = v; }
	float get_mantle_high_max_height() const { return _mantle_high_max_height; }
	void set_mantle_high_max_height(float v) { _mantle_high_max_height = v; }
	float get_land_heavy_fall_speed() const { return _land_heavy_fall_speed; }
	void set_land_heavy_fall_speed(float v) { _land_heavy_fall_speed = v; }
	float get_turn_trigger_deg() const { return _turn_trigger_deg; }
	void set_turn_trigger_deg(float v) { _turn_trigger_deg = v; }
	float get_spine_look_clamp_deg() const { return _spine_look_clamp_deg; }
	void set_spine_look_clamp_deg(float v) { _spine_look_clamp_deg = v; }
	float get_spine_look_smoothing() const { return _spine_look_smoothing; }
	void set_spine_look_smoothing(float v) { _spine_look_smoothing = v; }
	float get_head_look_max_deg() const { return _head_look_max_deg; }
	void set_head_look_max_deg(float v) { _head_look_max_deg = v; }
	float get_lean_amount_deg() const { return _lean_amount_deg; }
	void set_lean_amount_deg(float v) { _lean_amount_deg = v; }
	float get_lean_smoothing() const { return _lean_smoothing; }
	void set_lean_smoothing(float v) { _lean_smoothing = v; }
	float get_forward_lean_amount_deg() const { return _forward_lean_amount_deg; }
	void set_forward_lean_amount_deg(float v) { _forward_lean_amount_deg = v; }
	float get_lean_alpha_in_speed_forward() const { return _lean_alpha_in_speed_forward; }
	void set_lean_alpha_in_speed_forward(float v) { _lean_alpha_in_speed_forward = v; }
	float get_lean_alpha_in_speed_strafe() const { return _lean_alpha_in_speed_strafe; }
	void set_lean_alpha_in_speed_strafe(float v) { _lean_alpha_in_speed_strafe = v; }
	float get_lean_alpha_in_speed_backward() const { return _lean_alpha_in_speed_backward; }
	void set_lean_alpha_in_speed_backward(float v) { _lean_alpha_in_speed_backward = v; }
	float get_lean_alpha_out_speed() const { return _lean_alpha_out_speed; }
	void set_lean_alpha_out_speed(float v) { _lean_alpha_out_speed = v; }
	float get_ragdoll_blend_out_time() const { return _ragdoll_blend_out_time; }
	void set_ragdoll_blend_out_time(float v) { _ragdoll_blend_out_time = v; }

	NodePath get_camera_path() const { return _camera_path; }
	void set_camera_path(const NodePath &p) { _camera_path = p; }
	NodePath get_anim_player_path() const { return _anim_player_path; }
	void set_anim_player_path(const NodePath &p) { _anim_player_path = p; }
	NodePath get_anim_tree_path() const { return _anim_tree_path; }
	void set_anim_tree_path(const NodePath &p) { _anim_tree_path = p; }
	NodePath get_mesh_path() const { return _mesh_path; }
	void set_mesh_path(const NodePath &p) { _mesh_path = p; }
	NodePath get_mantle_forward_path() const { return _mantle_forward_path; }
	void set_mantle_forward_path(const NodePath &p) { _mantle_forward_path = p; }
	NodePath get_mantle_ledge_path() const { return _mantle_ledge_path; }
	void set_mantle_ledge_path(const NodePath &p) { _mantle_ledge_path = p; }
	NodePath get_look_ik_path() const { return _look_ik_path; }
	void set_look_ik_path(const NodePath &p) { _look_ik_path = p; }
	NodePath get_ragdoll_path() const { return _ragdoll_path; }
	void set_ragdoll_path(const NodePath &p) { _ragdoll_path = p; }

	bool is_sprinting() const { return _sprinting; }
	bool is_crouching() const { return _crouching; }
	bool is_on_ground() const { return _on_ground; }
};

VARIANT_ENUM_CAST(PlayerController::RotationMode);
