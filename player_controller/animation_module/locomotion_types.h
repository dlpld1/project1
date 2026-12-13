#ifndef LOCOMOTION_TYPES_H
#define LOCOMOTION_TYPES_H

#include "core/math/vector2.h"
#include "core/math/vector3.h"

// ── stance ────────────────────────────────────────────────────────────────────
// Which nested branch of the AnimationTree state machine is active.
enum class Stance : uint8_t {
	STANDING,
	CROUCHING,
};

// ── motion state ──────────────────────────────────────────────────────────────
// One entry per state-machine node name. The strings these map to (see
// AnimationDriver::motion_state_debug_name) must match your AnimationTree state
// names EXACTLY (case-sensitive) - that's the only place clip-name creep can
// break things silently.
//
// NOTE: there is deliberately no RAGDOLL entry here. Ragdoll (see
// animation_module/ragdoll_controller.h) is handled entirely outside this
// state machine: RagdollController is a SkeletonModifier3D that runs AFTER
// AnimationTree and fully overwrites the skeleton pose while active (physics
// bones during ACTIVE, a pose-snapshot slerp during BLEND_OUT), so there is
// nothing for the tree to usefully "be" while it's happening - Player
// Controller simply stops calling AnimationDriver::update() for the
// duration (see PlayerController::_update_anim's _ragdoll_active guard)
// rather than travelling the tree to a dedicated parked state.
enum class MotionState : uint8_t {
	IDLE,
	WALK,
	RUN,
	SPRINT,
	TURN_IN_PLACE,
	ROTATE,
	JUMP,
	FALL,
	LAND,
	LAND_ROLL,
	MANTLE_LOW,
	MANTLE_HIGH,
	GET_UP,
	RAGDOLL,
};

// ── per-frame snapshot ────────────────────────────────────────────────────────
// Built once per _process call from movement state, then handed to
// AnimationDriver::update(). Keeping this as a plain struct (not a Dictionary
// or Variant) means the whole handoff is stack-allocated, zero heap traffic.
//
// Note the split of responsibilities: PlayerController decides WHAT state to
// be in (it owns the raycasts, camera yaw comparison, input) and fills these
// fields; AnimationDriver only decides HOW to express that state in the tree
// (which nested leaf, which parameter path). Neither side needs to know the
// other's internals.
struct LocomotionFrame {
	Stance stance = Stance::STANDING;
	MotionState motion = MotionState::IDLE;

	// Local-space velocity (x = strafe, y = forward), in m/s, already rotated
	// into the mesh's facing direction. Feeds directly into whichever
	// BlendSpace2D is active for Walk/Run - no further transform needed there.
	Vector2 blend_direction;

	// NEW: continuous 0..1 gait blend for the nested WalkRun blend space
	// (Stand only) - 0 at/below _walk_speed, 1 at/above _run_speed, ramping
	// smoothly between. Independent of the discrete _sprinting toggle,
	// which still governs which MotionState/clip set gets picked - see
	// PlayerController::_resolve_motion_state().
	float blend_gait = 0.0f;

	// NEW: stride/play-rate matching (see wrap_with_time_scale() in
	// animation_tree_builder.cpp). anim_speed is whatever speed the active
	// clip/blend-space was actually authored/mocapped at - PlayerController
	// owns that value (it's one of its speed tunables), not this struct.
	// AnimationDriver divides speed by anim_speed each frame and feeds the
	// result into the matching TimeScale node, so the animation always
	// tracks how fast the character is actually moving instead of sliding
	// whenever movement speed doesn't exactly match the clip's authored
	// pace. Only meaningful when motion is WALK/RUN/SPRINT; leave anim_speed
	// at its default (1.0) for anything else and the driver just won't find
	// a matching TimeScale path to write to (Idle/Rotate/etc aren't wrapped).
	float speed = 0.0f;
	float anim_speed = 1.0f;

	// NEW: continuous FallLoop -> FallLoop_Fast blend (0 = FallLoop, 1 =
	// FallLoop_Fast), only meaningful when motion == FALL. See
	// PlayerController::_resolve_motion_state() for how it's derived.
	float fall_speed_ratio = 0.0f;

	// NEW: real foot-phase tracking (see PlayerController::GaitFootTiming) -
	// which foot is currently planted, sampled at the moment a stop is
	// about to be requested. Replaces the old "just alternate" heuristic
	// for choosing Stop_L_Down vs Stop_R_Down in AnimationDriver.
	bool left_foot_down = false;

	// NEW: continuous Land_Light -> Land_Heavy blend (0-0.75, NOT 0-1 -
	// real ALS never reaches pure Heavy, verified from the actual
	// TwoWayBlend node's AlphaScaleBiasClamp: InRange 7.5-15.0 m/s maps to
	// OutRange 0.0-0.75). Replaces the old discrete "_land_heavy" boolean
	// threshold. Only meaningful when motion == LAND.
	float land_speed_ratio = 0.0f;
	// Vertical velocity in m/s (+up, -falling) and the capsule-cast LandPrediction
	// (0-1) for the real ALS Fall graph - see AnimationDriver / PlayerController.
	float fall_velocity = 0.0f;
	float land_prediction = 0.0f;
	// World scale of the character mesh (ALS divides play rate by the mesh component
	// scale; this project's controller is scaled 0.923).
	float mesh_scale = 1.0f;

	// Signed degrees the body still needs to turn to face camera_pivot's yaw.
	// Only read when motion == TURN_IN_PLACE - the driver buckets this into
	// L90/L180/R90/R180 and travels to the matching leaf state.
	float turn_delta_deg = 0.0f;

	// Only read when motion == MANTLE_LOW (MantleHigh only has one clip).
	// PlayerController alternates this for visual variety since there's no
	// real hand-placement detection here - see _update_mantle_probe.
	bool mantle_use_right_hand = false;
	// Seconds into the mantle clip to start at (real ALS Montage_Play
	// InTimeToStartMontageAt) - height-dependent, see PlayerController.
	float mantle_start_position_s = 0.0f;

	// Only read when motion == GET_UP. Set via request_get_up().
	bool get_up_from_back = false;
};

#endif // LOCOMOTION_TYPES_H
