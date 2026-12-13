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
// Reports a suspicious blend-tree connection BY LINE NUMBER before making it. A startup log showed
// `Condition "output == p_output_node" is true` from connect_node with no indication of which call;
// that error silently leaves a node unconnected. Behaviour is otherwise identical to connect_node.
static void connect_checked(const Ref<AnimationNodeBlendTree> &p_bt, int p_line, const StringName &p_dest, int p_idx, const StringName &p_src) {
	if (p_src == StringName("output") || p_dest == p_src || !p_bt->has_node(p_src) || !p_bt->has_node(p_dest)) {
		print_line(vformat("[builder] suspicious connect_node at animation_tree_builder.cpp:%d  dest=%s idx=%d src=%s (has_dest=%s has_src=%s)",
				p_line, String(p_dest), p_idx, String(p_src), p_bt->has_node(p_dest) ? "yes" : "NO", p_bt->has_node(p_src) ? "yes" : "NO"));
	}
	p_bt->connect_node(p_dest, p_idx, p_src);
}

Ref<AnimationNodeBlendTree> wrap_with_time_scale(const Ref<AnimationNode> &p_inner) {
	Ref<AnimationNodeBlendTree> bt;
	bt.instantiate();
	bt->add_node("Source", p_inner);
	Ref<AnimationNodeTimeScale> ts;
	ts.instantiate();
	bt->add_node("Scale", ts);
	connect_checked(bt, __LINE__, "Scale", 0, "Source");
	connect_checked(bt, __LINE__, "output", 0, "Scale");
	return bt;
}

// NEW: real ALS doesn't let the Look_D/F/U_Sweep clips free-play - it
// explicitly SCRUBS them via a NormalizedTime parameter (confirmed from the
// actual AnimBP: a BlendSpaceEvaluator node takes an explicit NormalizedTime
// input, fed by LeftYawTime/RightYawTime/ForwardYawTime depending on which
// state is active). The previous pass at this just played these as normal
// looping clips, completely disconnected from actual look direction - this
// wrapper is what makes the seek-to-a-specific-pose behavior possible at
// all. Same "/Source" naming convention as wrap_with_time_scale above, so
// the resulting parameter path is "<node>/Source/Seek/seek_request" -
// unverified against the actual running scene, same caveat as other
// parameter-path assumptions in this file (e.g. MantleHigh's Scale path).
Ref<AnimationNodeBlendTree> wrap_with_time_seek(const Ref<AnimationNode> &p_inner) {
	Ref<AnimationNodeBlendTree> bt;
	bt.instantiate();
	bt->add_node("Source", p_inner);
	Ref<AnimationNodeTimeSeek> seek;
	seek.instantiate();
	bt->add_node("Seek", seek);
	connect_checked(bt, __LINE__, "Seek", 0, "Source");
	connect_checked(bt, __LINE__, "output", 0, "Seek");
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

// NEW: real ALS crouch equivalent, confirmed via a Ctrl+C text trace of
// "(CLF) Locomotion Cycles" - a TwoWayBlend between a static ALS_CLF_WalkPose
// (a SequenceEvaluator frozen at time 0, NOT a per-direction pose like
// standing's WalkPose_F/L/R - crouch uses ONE universal pose for every
// direction) and the moving directional cycle, with Alpha fed by the same
// shared StrideBlend variable standing uses. No Run axis: crouch has only
// one gait (see _crouch_speed), so this is 1D, not 2D like standing's.
// (This also resolved the CLF/CRF mystery: CRF never appears in this graph
// at all - the earlier "foot-lead" theory was wrong.)
Ref<AnimationNodeBlendSpace1D> build_crouch_gait_leaf(const String &p_dir_suffix) {
	Ref<AnimationNodeBlendSpace1D> bs;
	bs.instantiate();
	bs->set_min_space(0.0f);
	bs->set_max_space(1.0f);
	bs->add_blend_point(leaf("ALS_CLF_WalkPose"), 0.0f, -1, "WalkPose");
	bs->add_blend_point(leaf(StringName(vformat("ALS_CLF_Walk_%s", p_dir_suffix))), 1.0f, -1, "Walk");
	bs->set_sync_mode(AnimationNodeBlendSpace1D::SYNC_MODE_CYCLIC_MUTABLE);
	return bs;
}

// Outer: the 4 crouch directions (F/B/L/R - no diagonals, matching the real
// CLF_Directional States confirmed earlier), each now a stride-blended leaf
// instead of a flat clip.
Ref<AnimationNodeBlendSpace2D> build_crouch_movement_blend_space() {
	Ref<AnimationNodeBlendSpace2D> bs;
	bs.instantiate();
	bs->add_blend_point(build_crouch_gait_leaf("F"), Vector2(0.0f, 1.0f), -1, "F");
	bs->add_blend_point(build_crouch_gait_leaf("B"), Vector2(0.0f, -1.0f), -1, "B");
	bs->add_blend_point(build_crouch_gait_leaf("L"), Vector2(-1.0f, 0.0f), -1, "L");
	bs->add_blend_point(build_crouch_gait_leaf("R"), Vector2(1.0f, 0.0f), -1, "R");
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

// Mantle clip leaf. CORRECTED: real ALS's StartingPosition is SECONDS and
// HEIGHT-DEPENDENT (MapRangeClamped over the ledge height: Low 0.5 -> 0.0 s,
// High 0.6 -> 0.0 s, feeding Montage_Play's InTimeToStartMontageAt), so it
// cannot be a build-time constant. The previous pass baked in a static
// fraction-of-length offset (0.75 s / 1.6 s), which was wrong on both counts.
// The leaf is now wrapped in a TimeSeek and AnimationDriver seeks it to the
// correct start time when a mantle begins. Uses leaf()'s kClipPrefix
// convention. Parameter path caveat as with the other seek paths: unverified
// against the running scene.
Ref<AnimationNode> build_mantle_leaf(const StringName &p_clip) {
	Ref<AnimationNodeAnimation> anim;
	anim.instantiate();
	anim->set_animation(StringName(kClipPrefix + String(p_clip)));
	return wrap_with_time_seek(anim);
}

Ref<AnimationNode> build_pivot_blend_space() {
	Ref<AnimationNodeBlendSpace2D> bs;
	bs.instantiate();
	// Real ALS_N_LocoDetail_Accel_{F,B,L,R} SequenceLength, confirmed
	// byte-exact from each clip's AnimSequence uasset (NumFrames=31,
	// SequenceLength=1.0s for all four) - the old 0.5f here was a
	// placeholder guess and was wrong (offset was landing at 0.125s
	// instead of the real 0.25s = 25% into a 1.0s clip).
	bs->add_blend_point(build_pivot_leaf("ALS_N_LocoDetail_Accel_F", 1.0f), Vector2(0.0f, 1.0f), -1, "F");
	bs->add_blend_point(build_pivot_leaf("ALS_N_LocoDetail_Accel_B", 1.0f), Vector2(0.0f, -1.0f), -1, "B");
	bs->add_blend_point(build_pivot_leaf("ALS_N_LocoDetail_Accel_L", 1.0f), Vector2(-1.0f, 0.0f), -1, "L");
	bs->add_blend_point(build_pivot_leaf("ALS_N_LocoDetail_Accel_R", 1.0f), Vector2(1.0f, 0.0f), -1, "R");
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

// NEW: real ALS's In-Air lean pose - same shape/technique as
// build_lean_blend_space() above, just the Falling_LeanPose set instead of
// the grounded LeanPose set, and driven by horizontal AIR velocity
// direction rather than ground movement direction. This set existed in the
// asset list but wasn't wired into the tree at all before - "Fall" was
// just the flat FallLoop clip with no directional lean.
Ref<AnimationNodeBlendSpace2D> build_falling_lean_blend_space() {
	Ref<AnimationNodeBlendSpace2D> bs;
	bs.instantiate();
	bs->add_blend_point(leaf("ALS_N_Falling_LeanPose_0"), Vector2(0.0f, 0.0f), -1, "Center");
	bs->add_blend_point(leaf("ALS_N_Falling_LeanPose_F"), Vector2(0.0f, 1.0f), -1, "F");
	bs->add_blend_point(leaf("ALS_N_Falling_LeanPose_B"), Vector2(0.0f, -1.0f), -1, "B");
	bs->add_blend_point(leaf("ALS_N_Falling_LeanPose_L"), Vector2(-1.0f, 0.0f), -1, "L");
	bs->add_blend_point(leaf("ALS_N_Falling_LeanPose_R"), Vector2(1.0f, 0.0f), -1, "R");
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
	// NEW: each sweep clip now wrapped with wrap_with_time_seek so the
	// horizontal look position can be explicitly driven (see comment
	// there) - real ALS scrubs these via NormalizedTime, it doesn't let
	// them free-play.
	bs->add_blend_point(wrap_with_time_seek(leaf("ALS_N_Look_D_Sweep")), -90.0f, -1, "Down");
	bs->add_blend_point(wrap_with_time_seek(leaf("ALS_N_Look_F_Sweep")), 0.0f, -1, "Forward");
	bs->add_blend_point(wrap_with_time_seek(leaf("ALS_N_Look_U_Sweep")), 90.0f, -1, "Up");
	bs->set_sync_mode(AnimationNodeBlendSpace1D::SYNC_MODE_INDEPENDENT);
	return bs;
}

// REWORKED to the real ALS Fall state graph (traced from the AnimBP):
//   FallLoop <-> FallLoop_Fast  (TwoWayBlend, alpha from FallSpeed)
//   <-> ALS_Flail               (second TwoWayBlend, alpha from FallSpeed)
//   Land_Heavy <-> Land_Light   (frozen at their first frame, alpha from FallSpeed)
//   result = Lerp(fall pose, land pose, LandPrediction)
// The old version was a 1D blend space of FallLoop/FallLoop_Fast driven by a
// guessed ratio, and had no Flail and no landing anticipation. The alpha maps,
// smoothing speeds and the prediction are driven from AnimationDriver::update.
// Land clips are frozen with a TimeScale of 0 (the real graph uses
// SequenceEvaluators at their default explicit time, i.e. frame 0).
Ref<AnimationNodeBlendTree> build_fall_blend_tree() {
	Ref<AnimationNodeBlendTree> bt;
	bt.instantiate();
	bt->add_node("FallLoop", leaf("ALS_N_FallLoop"));
	bt->add_node("FallFast", leaf("ALS_N_FallLoop_Fast"));
	bt->add_node("Flail", leaf("ALS_Flail"));
	bt->add_node("LandHeavy", wrap_with_time_scale(leaf("ALS_N_Land_Heavy")));
	bt->add_node("LandLight", wrap_with_time_scale(leaf("ALS_N_Land_Light")));
	const char *blend_names[4] = { "BlendFast", "BlendFlail", "BlendLand", "BlendPred" };
	for (int i = 0; i < 4; i++) {
		Ref<AnimationNodeBlend2> b;
		b.instantiate();
		bt->add_node(blend_names[i], b);
	}
	connect_checked(bt, __LINE__, "BlendFast", 0, "FallLoop");
	connect_checked(bt, __LINE__, "BlendFast", 1, "FallFast");
	connect_checked(bt, __LINE__, "BlendFlail", 0, "BlendFast");
	connect_checked(bt, __LINE__, "BlendFlail", 1, "Flail");
	connect_checked(bt, __LINE__, "BlendLand", 0, "LandHeavy");
	connect_checked(bt, __LINE__, "BlendLand", 1, "LandLight");
	connect_checked(bt, __LINE__, "BlendPred", 0, "BlendFlail");
	connect_checked(bt, __LINE__, "BlendPred", 1, "BlendLand");
	connect_checked(bt, __LINE__, "output", 0, "BlendPred");
	return bt;
}

// NEW: real ALS Land_Light -> Land_Heavy blend, replacing the old discrete
// LandLight/LandHeavy two-state choice. Driven by frame.land_speed_ratio
// (0-0.75, verified byte-exact from the real AnimGraph's TwoWayBlend
// AlphaScaleBiasClamp - see PlayerController::LAND_SPEED_IN_MIN/MAX/OUT_MAX).
// Max space is 0.75, not 1.0, matching that real cap: this pose never goes
// fully Heavy at any fall speed.
Ref<AnimationNodeBlendSpace1D> build_land_blend_space() {
	Ref<AnimationNodeBlendSpace1D> bs;
	bs.instantiate();
	bs->set_min_space(0.0f);
	bs->set_max_space(0.75f);
	bs->add_blend_point(leaf("ALS_N_Land_Light"), 0.0f, -1, "Light");
	bs->add_blend_point(leaf("ALS_N_Land_Heavy"), 0.75f, -1, "Heavy");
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
	sm->add_node("Walk", wrap_with_time_scale(build_crouch_movement_blend_space())); // NEW: real stride-blended crouch walk (see build_crouch_movement_blend_space)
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
	sm->add_node("Crouch_Walk", wrap_with_time_scale(build_crouch_movement_blend_space())); // NEW: real stride-blended crouch walk (see build_crouch_movement_blend_space)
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
	root->add_node("Fall", build_fall_blend_tree());

	// NEW: real ALS StartPosition/PlayRate (see build_mantle_leaf comment) -
	// built manually here (not via build_leaf_hub) so each LH/RH leaf can
	// get its own start offset; Mantle_1m_LH/RH SequenceLength=1.5s,
	// Mantle_2m=2.666667s, both byte-exact.
	Ref<AnimationNodeStateMachine> mantle_low_hub;
	mantle_low_hub.instantiate();
	mantle_low_hub->set_state_machine_type(AnimationNodeStateMachine::STATE_MACHINE_TYPE_NESTED);
	mantle_low_hub->add_node("LH", build_mantle_leaf("ALS_N_Mantle_1m_LH"));
	mantle_low_hub->add_node("RH", build_mantle_leaf("ALS_N_Mantle_1m_RH"));
	{
		Vector<StringName> lh_rh = { "LH", "RH" };
		connect_all_pairs(mantle_low_hub, lh_rh, 0.1f, AnimationNodeStateMachineTransition::SWITCH_MODE_IMMEDIATE);
	}
	root->add_node("MantleLow", mantle_low_hub);
	root->add_node("MantleHigh", wrap_with_time_scale(build_mantle_leaf("ALS_N_Mantle_2m")));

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

	// NEW: real ALS continuous Land_Light -> Land_Heavy blend (byte-exact
	// AlphaScaleBiasClamp on the actual TwoWayBlend node), replacing the
	// old discrete two-state LandLight/LandHeavy choice.
	root->add_node("Land", build_land_blend_space());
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
	connect_one_shot(root, "StanceMachine", "Land", 0.15f);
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
	connect_checked(bt, __LINE__, "LeanDelta", 0, "LeanSource");
	connect_checked(bt, __LINE__, "LeanDelta", 1, "LeanPoseRef");

	Ref<AnimationNodeAdd2> lean_add;
	lean_add.instantiate();
	bt->add_node("LeanAdd", lean_add);
	connect_checked(bt, __LINE__, "LeanAdd", 0, "Locomotion");
	connect_checked(bt, __LINE__, "LeanAdd", 1, "LeanDelta");

	// ---- Look ----
	bt->add_node("LookSource", build_look_blend_space());
	bt->add_node("LookPoseRef", leaf("ALS_N_Look_F_Sweep")); // 0-pitch neutral
	Ref<AnimationNodeSub2> look_sub;
	look_sub.instantiate();
	bt->add_node("LookDelta", look_sub);
	connect_checked(bt, __LINE__, "LookDelta", 0, "LookSource");
	connect_checked(bt, __LINE__, "LookDelta", 1, "LookPoseRef");

	Ref<AnimationNodeAdd2> look_add;
	look_add.instantiate();
	bt->add_node("LookAdd", look_add);
	connect_checked(bt, __LINE__, "LookAdd", 0, "LeanAdd");
	connect_checked(bt, __LINE__, "LookAdd", 1, "LookDelta");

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
	connect_checked(bt, __LINE__, "PivotDelta", 0, "PivotSource");
	connect_checked(bt, __LINE__, "PivotDelta", 1, "Locomotion");

	Ref<AnimationNodeAdd2> pivot_add;
	pivot_add.instantiate();
	bt->add_node("PivotAdd", pivot_add);
	connect_checked(bt, __LINE__, "PivotAdd", 0, "LookAdd");
	connect_checked(bt, __LINE__, "PivotAdd", 1, "PivotDelta");

	// ---- Falling lean ----
	// NEW: real ALS directional lean while airborne - same Sub2/Add2
	// pattern as Lean above, using the dedicated Falling_LeanPose_0 as the
	// neutral reference (a real neutral clip exists for this one, unlike
	// Pivot). Driven by AnimationDriver::set_fall_lean(), fed from
	// PlayerController's horizontal air velocity direction - gated to 0 by
	// alpha whenever grounded, so this has no effect outside Fall/Jump.
	bt->add_node("FallLeanSource", build_falling_lean_blend_space());
	bt->add_node("FallLeanPoseRef", leaf("ALS_N_Falling_LeanPose_0"));
	Ref<AnimationNodeSub2> fall_lean_sub;
	fall_lean_sub.instantiate();
	bt->add_node("FallLeanDelta", fall_lean_sub);
	connect_checked(bt, __LINE__, "FallLeanDelta", 0, "FallLeanSource");
	connect_checked(bt, __LINE__, "FallLeanDelta", 1, "FallLeanPoseRef");

	Ref<AnimationNodeAdd2> fall_lean_add;
	fall_lean_add.instantiate();
	bt->add_node("FallLeanAdd", fall_lean_add);
	connect_checked(bt, __LINE__, "FallLeanAdd", 0, "PivotAdd");
	connect_checked(bt, __LINE__, "FallLeanAdd", 1, "FallLeanDelta");

	connect_checked(bt, __LINE__, "output", 0, "FallLeanAdd");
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
