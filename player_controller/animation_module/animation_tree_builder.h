#ifndef ANIMATION_TREE_BUILDER_H
#define ANIMATION_TREE_BUILDER_H

#include "scene/animation/animation_player.h"
#include "scene/animation/animation_tree.h"

// Builds the entire locomotion AnimationNodeStateMachine graph in code and
// assigns it as the AnimationTree's tree_root - no hand-clicking required in
// the AnimationTree graph editor. Call configure() once at runtime startup
// (see the integration snippet); it rebuilds the whole graph fresh every
// time the game runs, which costs a few dozen object constructions total -
// negligible, and it means the graph is never "out of sync" with this code.
//
// Structure built (matches everything animation_driver.cpp already expects):
//
//   root (AnimationNodeStateMachine)
//   |- StanceMachine
//   |   |- Stand  -> MotionMachine (Idle/Walk[blend2D]/Run[blend2D]/Sprint/
//   |   |            Rotate/TurnInPlace{L90,L180,R90,R180})
//   |   `- Crouch -> MotionMachine (Idle/Walk[blend2D]/Rotate/
//   |                TurnInPlace{L90,L180,R90,R180})
//   |- Jump / Fall
//   |- Land / LandRoll   (one-shots, auto-return to StanceMachine; Land is
//      itself a continuous Light<->Heavy blend, not two separate states)
//   |- MantleLow{LH,RH} / MantleHigh      (one-shots, auto-return to StanceMachine)
//   |- GetUp{Front,Back}                  (one-shot, auto-return to StanceMachine)
//   `- Ragdoll                            (manual travel in/out from StanceMachine,
//                                          Jump, and Fall - see build_root())
class AnimationTreeBuilder {
public:
	static void configure(AnimationTree *p_tree);

	// One-time pass (call once from PlayerController::_on_ready(), right
	// after the AnimationPlayer is resolved) that sets Loop Mode correctly
	// on every clip in p_anim's libraries - loop for locomotion cycles,
	// no-loop for one-shots. See kOneShotClips in animation_tree_builder.cpp.
	static void configure_loop_modes(AnimationPlayer *p_anim);
};

#endif // ANIMATION_TREE_BUILDER_H
