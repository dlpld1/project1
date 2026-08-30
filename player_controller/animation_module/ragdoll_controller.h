#ifndef RAGDOLL_CONTROLLER_H
#define RAGDOLL_CONTROLLER_H

#include "core/templates/vector.h"
#include "scene/3d/physics/physical_bone_simulator_3d.h"
#include "scene/3d/skeleton_3d.h"
#include "scene/3d/skeleton_modifier_3d.h"

// Port of the AnimBP's "Ragdoll Override" comment block: a BlendListByEnum
// keyed off MovementState that swaps the whole animation graph out for a
// physical-bones "Ragdoll States" state machine (In Ragdoll -> flail loop,
// then Blend Out Pose -> a PoseSnapshot captured in the character BP's
// RagdollEnd function, with a 0-second transition back into the normal
// graph so the character "immediately assumes the ragdoll's pose when
// blending back").
//
// Godot has no PoseSnapshot animation node, so that last step is done here
// instead, as a third SkeletonModifier3D job, same "runs after AnimationTree"
// guarantee HeadLookFootIkModifier relies on:
//
//   NONE       - fully animated, this modifier does nothing.
//   ACTIVE     - physical bones own the skeleton pose this frame, driven by
//                a PhysicalBoneSimulator3D node - see below. This class
//                does nothing here either, it just tracks state.
//   BLEND_OUT  - the pose captured at the moment simulation stopped
//                (the ragdoll's resting pose == the AnimBP's PoseSnapshot)
//                is slerped, bone by bone, toward whatever AnimationTree is
//                now animating (presumably a GetUp state), over
//                p_blend_time seconds. Reaching t=1 drops back to NONE.
//
// PhysicalBoneSimulator3D: current Godot no longer exposes
// physical_bones_start_simulation()/stop_simulation() on Skeleton3D itself -
// that's a separate PhysicalBoneSimulator3D node (itself a
// SkeletonModifier3D) that you get automatically as a child of Skeleton3D
// when you use Skeleton3D -> "Create Physical Skeleton" in the editor. This
// class finds that sibling node the first time it needs it (cached after
// that, same one-time-lookup discipline as everything else in this module)
// and drives IT instead of the skeleton directly.
//
// Add as a direct child of your Skeleton3D, same as HeadLookFootIkModifier.
// Pair with PlayerController::request_ragdoll() (see player_controller.h) -
// PlayerController is still the one deciding WHEN, same "PlayerController
// owns policy, the modifier just executes it" split used everywhere else in
// this module.
class RagdollController : public SkeletonModifier3D {
	GDCLASS(RagdollController, SkeletonModifier3D);

public:
	enum class State : uint8_t {
		NONE,
		ACTIVE,
		BLEND_OUT,
	};

	// Starts physical-bone simulation via the sibling PhysicalBoneSimulator3D.
	// From here on physics owns the pose every frame until stop_ragdoll().
	// No-ops (with a one-time ERR_PRINT) if no PhysicalBoneSimulator3D can
	// be found under the skeleton - see _find_simulator().
	void start_ragdoll();

	// Snapshots the current (physics-driven) bone rotations - this IS the
	// AnimBP's PoseSnapshot equivalent - stops simulation, and begins
	// blending that snapshot toward the animated pose over p_blend_time
	// seconds. p_blend_time <= 0 snaps immediately (matches the AnimBP
	// comment: "Transition to the Blend Out is 0, making the character
	// immediately assume the ragdoll's pose when blending back").
	void stop_ragdoll(float p_blend_time = 0.35f);

	State get_state() const { return _state; }
	bool is_active() const { return _state == State::ACTIVE; }
	bool is_blending_out() const { return _state == State::BLEND_OUT; }

protected:
	static void _bind_methods();
	void _process_modification(double p_delta) override;

public:
	bool has_process() const override { return true; }

private:
	bool _cache_ready = false;
	int _bone_count = 0;
	// Preallocated once (bone_count known after first modifier tick) and
	// reused for every ragdoll cycle - zero heap traffic on the hot path.
	Vector<Quaternion> _snapshot_rot;

	// Resolved once alongside _bone_count. May stay null (see
	// _find_simulator) if the scene has no PhysicalBoneSimulator3D under
	// the skeleton - ragdoll is then a documented no-op, same "enhancement,
	// not a hard requirement" treatment PlayerController gives this whole
	// node in its own _on_ready().
	PhysicalBoneSimulator3D *_simulator = nullptr;
	bool _warned_missing_simulator = false;

	State _state = State::NONE;
	float _blend_elapsed = 0.0f;
	float _blend_duration = 0.35f;

	void _cache_bone_count(Skeleton3D *p_sk);
	PhysicalBoneSimulator3D *_find_simulator(Skeleton3D *p_sk) const;
};

#endif // RAGDOLL_CONTROLLER_H
