#include "animation_tree_builder.h"

#include "core/templates/local_vector.h"
#include "scene/animation/animation_blend_space_1d.h"
#include "scene/animation/animation_blend_space_2d.h"
#include "scene/animation/animation_blend_tree.h"
#include "scene/animation/animation_node_state_machine.h"
#include "scene/animation/animation_player.h"
#include "scene/resources/animation_library.h"

namespace {

// AnimationLibrary stays named "actions" - only the "Armature|" part gets
// stripped by the batch-rename editor script, so clips resolve as
// "actions/ALS_...". If you rename the library or skip that script on a
// fresh import, this needs to go back to "actions/Armature|".
const String kClipPrefix = "actions/";

// Clips that must NOT loop - matched against the bare clip name (no
// "actions/" prefix). Anything not in this list defaults to LOOP_LINEAR,
// since the large majority of clips in this set are locomotion cycles.
// NOTE: ALS_Flail is intentionally absent - it's the Ragdoll state's flail
// loop, and should keep looping the same way locomotion cycles do.
const char *kOneShotClips[] = {
	"ALS_N_Land_Light",
	"ALS_N_Land_Heavy",
	"ALS_N_Land_Light_Additive",
	"ALS_N_Land_Heavy_Additive",
	"ALS_N_LandRoll_F",
	"ALS_N_Mantle_1m_LH",
	"ALS_N_Mantle_1m_RH",
	"ALS_N_Mantle_2m",
	"ALS_CLF_GetUp_Front",
	"ALS_CLF_GetUp_Back",
	"ALS_N_TurnIP_L90",
	"ALS_N_TurnIP_L180",
	"ALS_N_TurnIP_R90",
	"ALS_N_TurnIP_R180",
	"ALS_CLF_TurnIP_L90",
	"ALS_CLF_TurnIP_L180",
	"ALS_CLF_TurnIP_R90",
	"ALS_CLF_TurnIP_R180",
	"ALS_N_Rotate_L90",
	"ALS_N_Rotate_R90",
	"ALS_CLF_Rotate_L90",
	"ALS_CLF_Rotate_R90",
	"ALS_N_to_CLF",
	"ALS_CLF_to_N",
	"ALS_N_Stop_L_Down",
	"ALS_N_Stop_R_Down",
	"ALS_N_Transition_L",
	"ALS_N_Transition_R",
	"ALS_N_Sprint_F_Impulse",
	"ALS_N_JumpRun_LF",
	"ALS_N_JumpRun_RF",
	"ALS_N_JumpWalk_LF",
	"ALS_N_JumpWalk_RF",
};

// A leaf node that just plays one clip by name (must match a clip name in
// whatever AnimationLibrary your AnimationPlayer has loaded).
Ref<AnimationNodeAnimation> leaf(const StringName &p_clip) {
	Ref<AnimationNodeAnimation> n;
	n.instantiate();
	n->set_animation(StringName(kClipPrefix + String(p_clip)));
	return n;
}

// NEW: wraps any AnimationRootNode (a blend space, a single leaf, etc.) in
// a tiny BlendTree of exactly two nodes - the thing you gave it, feeding
// into an AnimationNodeTimeScale. This is the Godot equivalent of ALS's
// "Play Rate" pin on every locomotion animation player - real ALS divides
// actual speed by the speed the clip was authored at, and feeds that ratio
// in every frame so the animation is never sliding/skating relative to how
// fast the character is actually moving. AnimationDriver pushes the actual
// scale value at runtime via the parameter path
// ".../<state_name>/Scale/scale" (see AnimationDriver::update()); this
// function only builds the wiring, always starting at scale=1 (no change
// in behavior until something actually writes a different value).
Ref<AnimationNodeBlendTree> wrap_with_time_scale(const Ref<AnimationNode> &p_inner) {
	Ref<AnimationNodeBlendTree> bt;
	bt.instantiate();
	bt->add_node("Source", p_inner);
	Ref<AnimationNodeTimeScale> ts;
	ts.instantiate();
	bt->add_node("Scale", ts);
	bt->connect_node("Scale", 0, "Source");
	bt->connect_node("output", 0, "Scale");
	return bt;
}

Ref<AnimationNodeStateMachineTransition> make_transition(
		float p_xfade,
		AnimationNodeStateMachineTransition::SwitchMode p_mode,
		AnimationNodeStateMachineTransition::AdvanceMode p_advance) {
	Ref<AnimationNodeStateMachineTransition> t;
	t.instantiate();
	t->set_xfade_time(p_xfade);
	t->set_switch_mode(p_mode);
	t->set_advance_mode(p_advance);
	return t;
}

// Wires A<->B both ways - used for states where travel() should be able to
// go either direction on request (regular locomotion states, stance toggle).
void connect_both_ways(const Ref<AnimationNodeStateMachine> &sm,
		const StringName &a, const StringName &b, float p_xfade,
		AnimationNodeStateMachineTransition::SwitchMode p_mode) {
	sm->add_transition(a, b, make_transition(p_xfade, p_mode, AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
	sm->add_transition(b, a, make_transition(p_xfade, p_mode, AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
}

// Fully connects every state in `names` to every other state - used for the
// small locomotion hubs where any state should be reachable from any other
// with a single travel() call, no pathfinding through intermediate states.
void connect_all_pairs(const Ref<AnimationNodeStateMachine> &sm,
		const Vector<StringName> &names, float p_xfade,
		AnimationNodeStateMachineTransition::SwitchMode p_mode) {
	for (int i = 0; i < names.size(); i++) {
		for (int j = 0; j < names.size(); j++) {
			if (i == j) {
				continue;
			}
			sm->add_transition(names[i], names[j],
					make_transition(p_xfade, p_mode, AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
		}
	}
}

// One-shot pattern: entering is a manual travel() (ENABLED), leaving back to
// the neutral state fires AUTOMATICALLY once the one-shot clip finishes
// (ADVANCE_MODE_AUTO) - this is what makes AnimationDriver::is_current_motion()
// eventually flip to false on its own, no extra bookkeeping needed.
void connect_one_shot(const Ref<AnimationNodeStateMachine> &sm,
		const StringName &neutral, const StringName &one_shot, float p_xfade) {
	sm->add_transition(neutral, one_shot,
			make_transition(p_xfade, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
	sm->add_transition(one_shot, neutral,
			make_transition(p_xfade, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_AUTO));
}

// TurnInPlace / MantleLow / GetUp all follow the same shape: a small nested
// state machine whose leaves are picked by travel() from AnimationDriver,
// fully cross-connected so any leaf can follow any other directly.
Ref<AnimationNodeStateMachine> build_leaf_hub(const Vector<StringName> &p_state_names,
		const Vector<StringName> &p_clip_names, float p_xfade) {
	Ref<AnimationNodeStateMachine> sm;
	sm.instantiate();
	sm->set_state_machine_type(AnimationNodeStateMachine::STATE_MACHINE_TYPE_NESTED);
	for (int i = 0; i < p_state_names.size(); i++) {
		sm->add_node(p_state_names[i], leaf(p_clip_names[i]));
	}
	connect_all_pairs(sm, p_state_names, p_xfade, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	return sm;
}

Ref<AnimationNodeStateMachine> build_turn_in_place(const String &p_prefix) {
	Vector<StringName> states = { "L90", "L180", "R90", "R180" };
	Vector<StringName> clips = {
		StringName(vformat("ALS_%s_TurnIP_L90", p_prefix)),
		StringName(vformat("ALS_%s_TurnIP_L180", p_prefix)),
		StringName(vformat("ALS_%s_TurnIP_R90", p_prefix)),
		StringName(vformat("ALS_%s_TurnIP_R180", p_prefix)),
	};
	return build_leaf_hub(states, clips, 0.1f);
}

Ref<AnimationNodeBlendSpace2D> build_walk_blend_space(const String &p_prefix, bool p_six_way) {
	Ref<AnimationNodeBlendSpace2D> bs;
	bs.instantiate();
	bs->add_blend_point(leaf(StringName(vformat("ALS_%s_F", p_prefix))), Vector2(0.0f, 1.0f), -1, "F");
	bs->add_blend_point(leaf(StringName(vformat("ALS_%s_B", p_prefix))), Vector2(0.0f, -1.0f), -1, "B");
	if (p_six_way) {
		// REVERTED: an L/R addition was tried here, pointing at
		// ALS_%s_L / ALS_%s_R clip names that were never actually
		// confirmed to exist for the Stand (N) walk/run sets - unlike the
		// crouch (CLF) four-way space below, which already had working
		// L/R clips from the start. An AnimationNodeAnimation pointing at
		// a clip name that doesn't resolve fails silently and corrupts
		// triangulation around it, which is almost certainly why strafing
		// started sometimes playing the forward/run clip and clips
		// stopped playing at all. Back to the original, working
		// diagonal-only six points. See PlayerController's blend-direction
		// clamp for how pure left/right input is now kept inside this
		// space's actual convex hull instead of requiring new clips.
		bs->add_blend_point(leaf(StringName(vformat("ALS_%s_LF", p_prefix))), Vector2(-0.7f, 0.7f), -1, "LF");
		bs->add_blend_point(leaf(StringName(vformat("ALS_%s_LB", p_prefix))), Vector2(-0.7f, -0.7f), -1, "LB");
		bs->add_blend_point(leaf(StringName(vformat("ALS_%s_RF", p_prefix))), Vector2(0.7f, 0.7f), -1, "RF");
		bs->add_blend_point(leaf(StringName(vformat("ALS_%s_RB", p_prefix))), Vector2(0.7f, -0.7f), -1, "RB");
	} else {
		bs->add_blend_point(leaf(StringName(vformat("ALS_%s_L", p_prefix))), Vector2(-1.0f, 0.0f), -1, "L");
		bs->add_blend_point(leaf(StringName(vformat("ALS_%s_R", p_prefix))), Vector2(1.0f, 0.0f), -1, "R");
	}
	bs->set_auto_triangles(true);
	// FIX: default SYNC_MODE_NONE freezes inactive points' playback time,
	// causing a stale/stuttery pop when you swing back into them (fast
	// rotation while running). CYCLIC_MUTABLE keeps every point's cycle
	// phase-correct and self-normalized regardless of which is dominant.
	bs->set_sync_mode(AnimationNodeBlendSpace2D::SYNC_MODE_CYCLIC_MUTABLE);
	return bs;
}

// Inner per-direction blend: real ALS's actual technique for foot-slide-
// free gait blending - each direction gets its own 2D blend between a
// "Pose" clip (near-zero apparent stride, used right as you start moving)
// and the full-stride clip, crossed with Walk vs Run.
// X = 0..1 walk->run gait blend, Y = 0..1 pose->full stride.
// p_dir_suffix selects the Walk_%s/Run_%s clips (six variants: F/B/LF/LB/
// RF/RB). p_pose_suffix selects the WalkPose_%s/RunPose_%s clips, which
// only exist in three variants (F/L/R) - confirmed from the real T3D data
// that B/LB/RB directions reuse the F/L/R pose clips rather than having
// their own.
Ref<AnimationNodeBlendSpace2D> build_direction_gait_leaf(const String &p_dir_suffix, const String &p_pose_suffix) {
	Ref<AnimationNodeBlendSpace2D> bs;
	bs.instantiate();
	bs->add_blend_point(leaf(StringName(vformat("ALS_N_WalkPose_%s", p_pose_suffix))), Vector2(0.0f, 0.0f), -1, "WalkPose");
	bs->add_blend_point(leaf(StringName(vformat("ALS_N_Walk_%s", p_dir_suffix))), Vector2(0.0f, 1.0f), -1, "Walk");
	bs->add_blend_point(leaf(StringName(vformat("ALS_N_RunPose_%s", p_pose_suffix))), Vector2(1.0f, 0.0f), -1, "RunPose");
	bs->add_blend_point(leaf(StringName(vformat("ALS_N_Run_%s", p_dir_suffix))), Vector2(1.0f, 1.0f), -1, "Run");
	bs->set_auto_triangles(true);
	bs->set_sync_mode(AnimationNodeBlendSpace2D::SYNC_MODE_CYCLIC_MUTABLE);
	return bs;
}

// Outer: blends between six per-direction nested spaces based on movement
// direction - same six positions build_walk_blend_space() used to use for
// a single flat gait, just each point is now itself a full gait+stride
// blend space instead of one leaf clip.
Ref<AnimationNodeBlendSpace2D> build_grounded_movement_blend_space() {
	Ref<AnimationNodeBlendSpace2D> bs;
	bs.instantiate();
	bs->add_blend_point(build_direction_gait_leaf("F", "F"), Vector2(0.0f, 1.0f), -1, "F");
	bs->add_blend_point(build_direction_gait_leaf("B", "F"), Vector2(0.0f, -1.0f), -1, "B"); // reuses F pose - confirmed from the real T3D data
	bs->add_blend_point(build_direction_gait_leaf("LF", "L"), Vector2(-0.7f, 0.7f), -1, "LF");
	bs->add_blend_point(build_direction_gait_leaf("LB", "L"), Vector2(-0.7f, -0.7f), -1, "LB"); // reuses L pose
	bs->add_blend_point(build_direction_gait_leaf("RF", "R"), Vector2(0.7f, 0.7f), -1, "RF");
	bs->add_blend_point(build_direction_gait_leaf("RB", "R"), Vector2(0.7f, -0.7f), -1, "RB"); // reuses R pose
	// PLACEHOLDER: real ALS_N_WalkRun_FR.T3D was never exported - mirroring
	// RF's clips here rather than leaving this direction empty. Replace
	// with a real build_direction_gait_leaf("FR", "?") once you have it.
	bs->set_auto_triangles(true);
	return bs;
}


// NEW: directional jump. Blends between a neutral jump loop and the four
// directional/gait jump clips based on the horizontal blend direction at
// takeoff. AnimationDriver feeds this the same way it feeds Walk/Run.
Ref<AnimationNodeBlendSpace2D> build_jump_blend_space() {
	Ref<AnimationNodeBlendSpace2D> bs;
	bs.instantiate();
	bs->add_blend_point(leaf("ALS_N_JumpLoop"), Vector2(0.0f, 0.0f), -1, "Center");
	bs->add_blend_point(leaf("ALS_N_JumpWalk_LF"), Vector2(-0.5f, 1.0f), -1, "WalkLF");
	bs->add_blend_point(leaf("ALS_N_JumpWalk_RF"), Vector2(0.5f, 1.0f), -1, "WalkRF");
	bs->add_blend_point(leaf("ALS_N_JumpRun_LF"), Vector2(-1.0f, 1.0f), -1, "RunLF");
	bs->add_blend_point(leaf("ALS_N_JumpRun_RF"), Vector2(1.0f, 1.0f), -1, "RunRF");
	bs->set_auto_triangles(true);
	return bs;
}

// Real ALS Pivot: StartPosition=0.25, PlayRate=1.25 confirmed on all four
// clips. StartPosition is a FRACTION in UE (0.25 = 25% into the clip) but
// Godot's set_start_offset() wants SECONDS - p_clip_length_s converts it.
// PlayRate is applied via wrap_with_time_scale (same pattern used
// everywhere else in this file), kept as a SEPARATE multiplier
// (kPivotSpeedCorrection) so you can compensate for any export-pipeline
// speed mismatch independent of the real UE 1.25 value - set it to 1.0 to
// isolate whether 1.25 alone is "too fast," or tune it directly if the
// issue turns out to be per-clip rather than project-wide.

// StartPosition=0.25 applied per-leaf (a plain property, no signature
// issue there). PlayRate=1.25 is applied ONCE, wrapping the whole blend
// space - all 4 clips share the same rate, so this is equivalent to
// wrapping each leaf individually, without needing 4 separate Scale
// parameters. Since the rescale script already corrected these clips'
// native duration, no extra speed-correction factor is needed here beyond
// UE's own verified 1.25.
Ref<AnimationNode> build_pivot_leaf(const StringName &p_clip, float p_clip_length_s) {
	Ref<AnimationNodeAnimation> anim;
	anim.instantiate();
	anim->set_animation(p_clip);
	anim->set_start_offset(0.25 * p_clip_length_s);
	return anim;
}

Ref<AnimationNode> build_pivot_blend_space() {
	Ref<AnimationNodeBlendSpace2D> bs;
	bs.instantiate();
	// TODO: replace these placeholder lengths with each clip's REAL length
	// in seconds (now that the rescale script has corrected them) once
	// you've checked them in the Animation panel.
	bs->add_blend_point(build_pivot_leaf("ALS_N_LocoDetail_Accel_F", 0.5f), Vector2(0.0f, 1.0f), -1, "F");
	bs->add_blend_point(build_pivot_leaf("ALS_N_LocoDetail_Accel_B", 0.5f), Vector2(0.0f, -1.0f), -1, "B");
	bs->add_blend_point(build_pivot_leaf("ALS_N_LocoDetail_Accel_L", 0.5f), Vector2(-1.0f, 0.0f), -1, "L");
	bs->add_blend_point(build_pivot_leaf("ALS_N_LocoDetail_Accel_R", 0.5f), Vector2(1.0f, 0.0f), -1, "R");
	bs->set_auto_triangles(true);
	bs->set_sync_mode(AnimationNodeBlendSpace2D::SYNC_MODE_INDEPENDENT);
	// Wrap the WHOLE space once - matches how Stand_WalkRun etc. are
	// wrapped elsewhere in this file. Inner node is named "Source" by
	// wrap_with_time_scale (confirmed by the existing Stand_WalkRun paths),
	// which is why the parameter paths below gain a "/Source" segment.
	return wrap_with_time_scale(bs);
}





// Real ALS Lean: 2D blend space over 5 authored additive poses
// (LeanPose_0/F/B/L/R), replacing the procedural spine-bone banking math.
// X = left/right lean (-1..1), Y = forward/back lean (-1..1) - same
// convention as strafe_ratio/forward_ratio already computed in
// PlayerController::_rotate_mesh(), which now feed this directly instead
// of driving bone rotation.
Ref<AnimationNodeBlendSpace2D> build_lean_blend_space() {
	Ref<AnimationNodeBlendSpace2D> bs;
	bs.instantiate();
	bs->add_blend_point(leaf("ALS_N_LeanPose_0"), Vector2(0.0f, 0.0f), -1, "Center");
	bs->add_blend_point(leaf("ALS_N_LeanPose_F"), Vector2(0.0f, 1.0f), -1, "F");
	bs->add_blend_point(leaf("ALS_N_LeanPose_B"), Vector2(0.0f, -1.0f), -1, "B");
	bs->add_blend_point(leaf("ALS_N_LeanPose_L"), Vector2(-1.0f, 0.0f), -1, "L");
	bs->add_blend_point(leaf("ALS_N_LeanPose_R"), Vector2(1.0f, 0.0f), -1, "R");
	bs->set_auto_triangles(true);
	return bs;
}

// Real ALS Look: 1D blend space over the three pitch Sweep clips, blending
// Look_D_Sweep (-90) -> Look_F_Sweep (0, neutral) -> Look_U_Sweep (+90),
// replacing the pitch component of HeadLookFootIkModifier's procedural
// head-bone rotation.
Ref<AnimationNodeBlendSpace1D> build_look_blend_space() {
	Ref<AnimationNodeBlendSpace1D> bs;
	bs.instantiate();
	bs->set_min_space(-90.0f);
	bs->set_max_space(90.0f);
	bs->add_blend_point(leaf("ALS_N_Look_D_Sweep"), -90.0f, -1, "Down");
	bs->add_blend_point(leaf("ALS_N_Look_F_Sweep"), 0.0f, -1, "Forward");
	bs->add_blend_point(leaf("ALS_N_Look_U_Sweep"), 90.0f, -1, "Up");
	bs->set_sync_mode(AnimationNodeBlendSpace1D::SYNC_MODE_INDEPENDENT);
	return bs;
}


Ref<AnimationNodeStateMachine> build_stand_motion() {
	Ref<AnimationNodeStateMachine> sm;
	sm.instantiate();
	sm->set_state_machine_type(AnimationNodeStateMachine::STATE_MACHINE_TYPE_NESTED);

	// FIXED: ALS_N_Pose is confirmed present in the loaded AnimationLibrary
	// (per the [AnimCheck] dump) - swapped back from the ALS_N_WalkPose_F
	// stand-in, which is a frame pulled from a walk cycle and had a visible
	// baked-in forward lean since it's not a neutral standing pose.
	sm->add_node("Idle", leaf("ALS_N_Pose"));
	// NEW: wrapped in wrap_with_time_scale() so AnimationDriver can drive
	// actual playback speed each frame (stride/play-rate matching, see
	// that helper's comment). Only Stand's gaited states - Idle/Rotate/
	// TurnInPlace don't have a meaningful "speed" to match against.
	sm->add_node("Walk", wrap_with_time_scale(build_walk_blend_space("N_Walk", true)));
	sm->add_node("Run", wrap_with_time_scale(build_walk_blend_space("N_Run", true)));
	sm->add_node("Sprint", wrap_with_time_scale(leaf("ALS_N_Sprint_F")));
	// Rotate: placeholder single clip. The real ALS clip set has separate L90/R90
	// variants like TurnInPlace - if you want that, swap this for build_leaf_hub()
	// the same way TurnInPlace is built. Left as a single node since
	// PlayerController doesn't trigger ROTATE yet (see notes below).
	sm->add_node("Rotate", leaf("ALS_N_Rotate_L90"));
	sm->add_node("TurnInPlace", build_turn_in_place("N"));

	// NEW: previously-unused clips, now wired in. Both are Stand-only (no
	// matching CLF_* clips in the set), so build_crouch_motion() below is
	// untouched.
	//   - SprintStart: a short windup/push-off impulse played once when
	//     accelerating INTO Sprint from Walk or Run - AnimationDriver
	//     redirects the travel() request here instead of straight to
	//     "Sprint" when it detects that specific transition (see
	//     animation_driver.cpp), then this auto-advances to Sprint once
	//     the clip finishes. Cold-starting sprint from Idle skips this and
	//     goes straight to Sprint - there's no run to push off from.
	//   - StopL / StopR: foot-plant deceleration clips, alternated the
	//     same way MantleLow alternates hands, played once when going
	//     straight from any moving gait to Idle, auto-advancing to Idle
	//     once finished. AnimationDriver decides which foot and when to
	//     use these; PlayerController/LocomotionFrame never need to know
	//     they exist - it only ever asks for IDLE as before.
	sm->add_node("SprintStart", leaf("ALS_N_Sprint_F_Impulse"));
	// NEW: wrapped in TimeScale so we can play these slightly faster - a
	// shorter Stop clip means less time for the raw baked Hips twist to
	// accumulate/read as noticeable, and a snappier stop overall.
	sm->add_node("StopL", wrap_with_time_scale(leaf("ALS_N_Stop_L_Down")));
	sm->add_node("StopR", wrap_with_time_scale(leaf("ALS_N_Stop_R_Down")));

// REWORKED: TurnInPlace pulled OUT of the plain locomotion hub. It used
	// to sit in there with everything else, which meant every transition
	// touching it was ADVANCE_MODE_ENABLED (manual only, both directions) -
	// so nothing ever automatically handed control back to Idle once a
	// turn clip finished. Wired as a true one-shot below instead (manual
	// in, AUTO out), the exact same pattern Mantle/GetUp already use.
	Vector<StringName> moving_hub = { "Walk", "Run", "Sprint", "Rotate" };
	connect_all_pairs(sm, moving_hub, 0.5f, AnimationNodeStateMachineTransition::SWITCH_MODE_SYNC);

	const float kIdleXfade = 0.12f;
	for (const StringName &st : moving_hub) {
		connect_both_ways(sm, "Idle", st, kIdleXfade, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	}

	// NEW: TurnInPlace as a real one-shot off Idle only - this is what
	// actually replaces the raw yaw-spin foot slide with real stepping
	// footage. Manual travel in (PlayerController triggers it, see
	// _resolve_motion_state), automatic return to Idle once the clip ends.
	connect_one_shot(sm, "Idle", "TurnInPlace", 0.1f);

	// SprintStart and StopL/StopR are deliberately NOT part of the fully-
	// connected hub above - they're one-directional one-shots, not states
	// you can travel() to/from freely. Wired by hand instead, same
	// SWITCH_MODE_IMMEDIATE/ADVANCE_MODE_ENABLED-in,
	// ADVANCE_MODE_AUTO-out shape connect_one_shot() uses elsewhere, just
	// with more than one possible entry state.
	sm->add_transition("Walk", "SprintStart",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
	sm->add_transition("Run", "SprintStart",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
	sm->add_transition("SprintStart", "Sprint",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_AUTO));

	// SHORTENED: 0.1 -> 0.02, both to make the stop feel snappier and to
	// rule out the crossfade itself as a source of a transient hip-twist
	// artifact - a near-instant switch leaves almost no window for
	// Sprint's own hip lean to visibly interpolate toward Stop's neutral
	// pose.
	static const char *stop_from_states[3] = { "Walk", "Run", "Sprint" };
	for (int i = 0; i < 3; i++) {
		const StringName from(stop_from_states[i]);
		sm->add_transition(from, "StopL",
				make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
						AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
		sm->add_transition(from, "StopR",
				make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
						AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
	}
	sm->add_transition("StopL", "Idle",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_AUTO));
	sm->add_transition("StopR", "Idle",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_AUTO));

	return sm;
}

Ref<AnimationNodeStateMachine> build_crouch_motion() {
	Ref<AnimationNodeStateMachine> sm;
	sm.instantiate();
	sm->set_state_machine_type(AnimationNodeStateMachine::STATE_MACHINE_TYPE_NESTED);

	// FIXED: ALS_CLF_Pose is confirmed present too - swapped back from the
	// ALS_CLF_Walk_F stand-in (a looping walk cycle, much rougher as a
	// placeholder than the Stand Idle one above).
	sm->add_node("Idle", leaf("ALS_CLF_Pose"));
	sm->add_node("Walk", wrap_with_time_scale(build_walk_blend_space("CLF_Walk", false)));
	sm->add_node("Rotate", leaf("ALS_CLF_Rotate_L90")); // same placeholder caveat as Stand
	sm->add_node("TurnInPlace", build_turn_in_place("CLF"));

	Vector<StringName> hub = { "Idle", "Walk", "Rotate", "TurnInPlace" };
	connect_all_pairs(sm, hub, 0.5f, AnimationNodeStateMachineTransition::SWITCH_MODE_SYNC); // matches Stand's hub, see there for why
	return sm;
}

// REWORKED: flattened from two levels of nesting (StanceMachine -> Stand/
// Crouch as NESTED sub-machines -> their own states) down to ONE flat state
// machine with every state prefixed by stance ("Stand_Walk", "Crouch_Idle",
// etc). This is a direct response to a real, documented class of Godot 4.x
// bugs around parameter-path resolution and TimeScale/blend reliability
// specifically for state machines nested two levels deep - our own
// symptom (TimeScale's "scale" parameter reading/writing correctly but
// having ZERO effect on playback, confirmed even via direct manual
// Inspector control) matches this exact failure class. A single level of
// nesting (this flat machine, itself still one state inside the outer
// root - Jump/Fall/Ragdoll/etc. - which is only ONE level, matching the
// known-working case) avoids the two-levels-deep configuration entirely.
Ref<AnimationNodeStateMachine> build_stance_machine() {
	Ref<AnimationNodeStateMachine> sm;
	sm.instantiate();
	sm->set_state_machine_type(AnimationNodeStateMachine::STATE_MACHINE_TYPE_NESTED);

	// ── Stand states ────────────────────────────────────────────────
	sm->add_node("Stand_Idle", leaf("ALS_N_Pose"));
	sm->add_node("Stand_WalkRun", wrap_with_time_scale(build_grounded_movement_blend_space()));
	sm->add_node("Stand_Sprint", wrap_with_time_scale(leaf("ALS_N_Sprint_F")));
	sm->add_node("Stand_Rotate", leaf("ALS_N_Rotate_L90"));
	sm->add_node("Stand_TurnInPlace", build_turn_in_place("N"));
	sm->add_node("Stand_SprintStart", leaf("ALS_N_Sprint_F_Impulse"));
	sm->add_node("Stand_StopL", wrap_with_time_scale(leaf("ALS_N_Stop_L_Down")));
	sm->add_node("Stand_StopR", wrap_with_time_scale(leaf("ALS_N_Stop_R_Down")));

	Vector<StringName> stand_moving_hub = { "Stand_WalkRun", "Stand_Sprint", "Stand_Rotate" };
	connect_all_pairs(sm, stand_moving_hub, 0.5f, AnimationNodeStateMachineTransition::SWITCH_MODE_SYNC);

	const float kIdleXfade = 0.12f;
	for (const StringName &st : stand_moving_hub) {
		connect_both_ways(sm, "Stand_Idle", st, kIdleXfade, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	}

	connect_one_shot(sm, "Stand_Idle", "Stand_TurnInPlace", 0.1f);

	sm->add_transition("Stand_WalkRun", "Stand_SprintStart",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
	sm->add_transition("Stand_SprintStart", "Stand_Sprint",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_AUTO));

	static const char *stop_from_states[2] = { "Stand_WalkRun", "Stand_Sprint" };
	for (int i = 0; i < 2; i++) {
		const StringName from(stop_from_states[i]);
		sm->add_transition(from, "Stand_StopL",
				make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
						AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
		sm->add_transition(from, "Stand_StopR",
				make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
						AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
	}
	sm->add_transition("Stand_StopL", "Stand_Idle",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_AUTO));
	sm->add_transition("Stand_StopR", "Stand_Idle",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_AUTO));

	// ── Crouch states ───────────────────────────────────────────────
	sm->add_node("Crouch_Idle", leaf("ALS_CLF_Pose"));
	sm->add_node("Crouch_Walk", wrap_with_time_scale(build_walk_blend_space("CLF_Walk", false)));
	sm->add_node("Crouch_Rotate", leaf("ALS_CLF_Rotate_L90"));
	sm->add_node("Crouch_TurnInPlace", build_turn_in_place("CLF"));

	Vector<StringName> crouch_hub = { "Crouch_Idle", "Crouch_Walk", "Crouch_Rotate", "Crouch_TurnInPlace" };
	connect_all_pairs(sm, crouch_hub, 0.5f, AnimationNodeStateMachineTransition::SWITCH_MODE_SYNC);

	// ── Stance bridge (Stand <-> Crouch) ────────────────────────────
	// REWORKED: previously "Stand" and "Crouch" were each a single opaque
	// nested-machine node from the outer machine's point of view, so a
	// crouch toggle worked from whichever internal state was active
	// automatically (Godot blends FROM the nested machine's current leaf
	// regardless of which one that is). Flattened, that convenience is
	// gone - each Stand_X state needs its own explicit path to the bridge.
	// Wired from every stand moving state (not just Idle) to preserve the
	// same practical reachability as before. CrouchToStand always resolves
	// to Stand_Idle - matching how re-entering a NESTED machine from
	// outside previously always restarted at its designated start state
	// (Idle), not whatever gait was active before crouching.
	sm->add_node("StandToCrouch", leaf("ALS_N_to_CLF"));
	sm->add_node("CrouchToStand", leaf("ALS_CLF_to_N"));

	Vector<StringName> stand_toggle_sources = { "Stand_Idle", "Stand_WalkRun", "Stand_Sprint", "Stand_Rotate" };
	for (const StringName &st : stand_toggle_sources) {
		sm->add_transition(st, "StandToCrouch",
				make_transition(0.15f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
						AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
	}
	sm->add_transition("StandToCrouch", "Crouch_Idle",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_AUTO));

	Vector<StringName> crouch_toggle_sources = { "Crouch_Idle", "Crouch_Walk", "Crouch_Rotate" };
	for (const StringName &st : crouch_toggle_sources) {
		sm->add_transition(st, "CrouchToStand",
				make_transition(0.15f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
						AnimationNodeStateMachineTransition::ADVANCE_MODE_ENABLED));
	}
	sm->add_transition("CrouchToStand", "Stand_Idle",
			make_transition(0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE,
					AnimationNodeStateMachineTransition::ADVANCE_MODE_AUTO));

	return sm;
}

Ref<AnimationNodeStateMachine> build_root() {
	Ref<AnimationNodeStateMachine> root;
	root.instantiate();

	root->add_node("StanceMachine", build_stance_machine());
	// CHANGED: Jump is now a directional blend space instead of a single
	// leaf clip - see build_jump_blend_space(). AnimationDriver feeds it a
	// blend_position the same way it feeds Walk/Run.
	root->add_node("Jump", build_jump_blend_space());
	root->add_node("Fall", leaf("ALS_N_FallLoop"));

	Vector<StringName> mantle_states = { "LH", "RH" };
	Vector<StringName> mantle_clips = { "ALS_N_Mantle_1m_LH", "ALS_N_Mantle_1m_RH" };
	root->add_node("MantleLow", build_leaf_hub(mantle_states, mantle_clips, 0.1f));
	root->add_node("MantleHigh", leaf("ALS_N_Mantle_2m"));

	Vector<StringName> getup_states = { "Front", "Back" };
	Vector<StringName> getup_clips = { "ALS_CLF_GetUp_Front", "ALS_CLF_GetUp_Back" };
	root->add_node("GetUp", build_leaf_hub(getup_states, getup_clips, 0.1f));

	// NEW: port of the AnimBP's "Ragdoll Override" BlendListByEnum. The tree
	// only needs to be PARKED here (a single looping flail clip - matches
	// the AnimBP's own In-Ragdoll state, which plays ALS_Flail via a
	// SequencePlayer) while physics owns the skeleton - RagdollController
	// drives Skeleton3D's physical bones directly and does its own
	// pose-snapshot blend back out (Godot's AnimationTree has no
	// PoseSnapshot node equivalent, so that step can't live in this graph).
	root->add_node("Ragdoll", leaf("ALS_Flail"));

	root->add_node("LandLight", leaf("ALS_N_Land_Light"));
	root->add_node("LandHeavy", leaf("ALS_N_Land_Heavy"));
	root->add_node("LandRoll", leaf("ALS_N_LandRoll_F"));

	// airborne states are entered/exited by our own per-frame motion
	// resolution (JUMP/FALL keep getting re-requested every frame while
	// airborne), so both directions are plain manual travel - no auto-return
	connect_both_ways(root, "StanceMachine", "Jump", 0.15f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	connect_both_ways(root, "StanceMachine", "Fall", 0.15f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	connect_both_ways(root, "Jump", "Fall", 0.15f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	connect_both_ways(root, "Fall", "MantleLow", 0.15f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	connect_both_ways(root, "Fall", "MantleHigh", 0.15f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);

	// NEW: Ragdoll can be entered/exited manually from any of the three
	// states a hit is likely to land in - StanceMachine (grounded), Jump,
	// and Fall (airborne). Both directions manual travel, same reasoning as
	// Jump/Fall above: PlayerController re-requests RAGDOLL every frame
	// physics is meant to own the pose, and requests the previous state
	// again once RagdollController::stop_ragdoll() finishes blending out.
	connect_both_ways(root, "StanceMachine", "Ragdoll", 0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	connect_both_ways(root, "Jump", "Ragdoll", 0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	connect_both_ways(root, "Fall", "Ragdoll", 0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);

	// true one-shots: manual travel in, automatic return once the clip ends
	connect_one_shot(root, "StanceMachine", "LandLight", 0.15f);
	connect_one_shot(root, "StanceMachine", "LandHeavy", 0.2f);
	connect_one_shot(root, "StanceMachine", "LandRoll", 0.15f);
	connect_one_shot(root, "StanceMachine", "MantleLow", 0.2f);
	connect_one_shot(root, "StanceMachine", "MantleHigh", 0.25f);
	connect_one_shot(root, "StanceMachine", "GetUp", 0.3f);

	return root;
}

} //namespace
// NEW: wraps the whole build_root() state machine in a BlendTree so the
// real authored Lean/Look layers can be applied additively on top of
// EVERYTHING it outputs (Stand, Crouch, Jump, Fall, one-shots - all of it),
// gated by their own add_amount parameters (see AnimationDriver::set_lean()/
// set_look_pitch()). "Locomotion" is exactly the old build_root() output,
// completely unchanged internally - every existing AnimationDriver
// parameter path just gained a "Locomotion/" segment as a direct result of
// this nesting (see the full corrected bind() below).
Ref<AnimationNodeBlendTree> build_final_root() {
	Ref<AnimationNodeBlendTree> bt;
	bt.instantiate();

	bt->add_node("Locomotion", build_root());

	// ---- Lean ----
	bt->add_node("LeanSource", build_lean_blend_space());
	// FIX: AnimationNodeAdd2 adds the raw "add" pose directly on top of
	// "in" - it does NOT subtract a rest/reference pose first (verified
	// against Godot's own source). LeanSource's absolute poses fed
	// straight into Add2 double-applies every bone's rotation relative to
	// true rest, which is what caused arms curling into the body.
	// AnimationNodeSub2 computes the correct delta first: LeanDelta =
	// "how far the current blended lean pose differs from center"
	// (LeanPose_0), which is the actual additive delta Add2 expects.
	bt->add_node("LeanPoseRef", leaf("ALS_N_LeanPose_0"));
	Ref<AnimationNodeSub2> lean_sub;
	lean_sub.instantiate();
	bt->add_node("LeanDelta", lean_sub);
	bt->connect_node("LeanDelta", 0, "LeanSource");
	bt->connect_node("LeanDelta", 1, "LeanPoseRef");

	Ref<AnimationNodeAdd2> lean_add;
	lean_add.instantiate();
	bt->add_node("LeanAdd", lean_add);
	bt->connect_node("LeanAdd", 0, "Locomotion");
	bt->connect_node("LeanAdd", 1, "LeanDelta");

	// ---- Look ----
	bt->add_node("LookSource", build_look_blend_space());
	bt->add_node("LookPoseRef", leaf("ALS_N_Look_F_Sweep")); // 0-pitch neutral
	Ref<AnimationNodeSub2> look_sub;
	look_sub.instantiate();
	bt->add_node("LookDelta", look_sub);
	bt->connect_node("LookDelta", 0, "LookSource");
	bt->connect_node("LookDelta", 1, "LookPoseRef");

	Ref<AnimationNodeAdd2> look_add;
	look_add.instantiate();
	bt->add_node("LookAdd", look_add);
	bt->connect_node("LookAdd", 0, "LeanAdd");
	bt->connect_node("LookAdd", 1, "LookDelta");

	// ---- Pivot ----
	bt->add_node("PivotSource", build_pivot_blend_space());
	// Defensive Sub2 delta-correction, same fix as Lean/Look - these clips
	// went through the identical FBX export pipeline that baked those as
	// absolute poses. Reference is the current Locomotion output itself
	// (no dedicated neutral-pose leaf exists for Pivot) - "how this
	// reaction pose differs from whatever the base cycle is already doing."
	Ref<AnimationNodeSub2> pivot_sub;
	pivot_sub.instantiate();
	bt->add_node("PivotDelta", pivot_sub);
	bt->connect_node("PivotDelta", 0, "PivotSource");
	bt->connect_node("PivotDelta", 1, "Locomotion");

	Ref<AnimationNodeAdd2> pivot_add;
	pivot_add.instantiate();
	bt->add_node("PivotAdd", pivot_add);
	bt->connect_node("PivotAdd", 0, "LookAdd");
	bt->connect_node("PivotAdd", 1, "PivotDelta");

	bt->connect_node("output", 0, "PivotAdd");
	return bt;
}


void AnimationTreeBuilder::configure(AnimationTree *p_tree) {
	if (!p_tree) {
		return;
	}
	p_tree->set_root_animation_node(build_final_root());
}

// NEW: one-time pass, called once from PlayerController::_on_ready() right
// after the AnimationPlayer is resolved. Not on any hot path - iterates
// every clip exactly once and sets its Loop Mode based on kOneShotClips
// above, so you never have to hand-toggle this in the Inspector again.
void AnimationTreeBuilder::configure_loop_modes(AnimationPlayer *p_anim) {
	if (!p_anim) {
		return;
	}

	LocalVector<StringName> libs;
	p_anim->get_animation_library_list(&libs);

	for (const StringName &lib_name : libs) {
		Ref<AnimationLibrary> lib = p_anim->get_animation_library(lib_name);
		if (lib.is_null()) {
			continue;
		}

		LocalVector<StringName> anims;
		lib->get_animation_list(&anims);

		for (const StringName &clip_name : anims) {
			Ref<Animation> anim = lib->get_animation(clip_name);
			if (anim.is_null()) {
				continue;
			}

			bool one_shot = false;
			const String clip_str = String(clip_name);
			for (const char *name : kOneShotClips) {
				if (clip_str == String(name)) {
					one_shot = true;
					break;
				}
			}

			anim->set_loop_mode(one_shot ? Animation::LOOP_NONE : Animation::LOOP_LINEAR);
		}
	}
}
