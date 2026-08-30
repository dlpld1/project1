#include "ragdoll_controller.h"
#include "core/config/engine.h"
#include "core/variant/typed_array.h"

void RagdollController::_bind_methods() {
	// Nothing exposed to scripting on purpose - driven entirely from
	// PlayerController::request_ragdoll(), a plain C++ call. See
	// HeadLookFootIkModifier for the same convention.
}

// PhysicalBoneSimulator3D is created automatically as a child of Skeleton3D
// by the editor's "Create Physical Skeleton" action, alongside the
// PhysicalBone3D nodes themselves - not a node you place by hand, so this
// searches for it by type rather than taking a NodePath export. One-time
// linear scan over the skeleton's direct children, cached forever after.
PhysicalBoneSimulator3D *RagdollController::_find_simulator(Skeleton3D *p_sk) const {
	for (int i = 0; i < p_sk->get_child_count(); i++) {
		PhysicalBoneSimulator3D *sim = Object::cast_to<PhysicalBoneSimulator3D>(p_sk->get_child(i));
		if (sim) {
			return sim;
		}
	}
	return nullptr;
}

void RagdollController::_cache_bone_count(Skeleton3D *p_sk) {
	_bone_count = p_sk->get_bone_count();
	_snapshot_rot.resize(_bone_count);
	_simulator = _find_simulator(p_sk);
	if (!_simulator && !_warned_missing_simulator) {
		ERR_PRINT("RagdollController: no PhysicalBoneSimulator3D found under the skeleton - "
				  "use Skeleton3D -> 'Create Physical Skeleton' in the editor first. "
				  "Ragdoll is disabled until then.");
		_warned_missing_simulator = true;
	}
	_cache_ready = true;
}

void RagdollController::start_ragdoll() {
	Skeleton3D *sk = get_skeleton();
	if (!sk) {
		return;
	}
	if (!_cache_ready) {
		_cache_bone_count(sk);
	}
	if (!_simulator) {
		return; // documented no-op, see _cache_bone_count's ERR_PRINT
	}
	// This build's PhysicalBoneSimulator3D only exposes
	// physical_bones_start_simulation_on(const TypedArray<StringName>&) - no
	// zero-arg "simulate everything" overload. An empty array is that
	// overload's documented "all bones" case.
	_simulator->physical_bones_start_simulation_on(TypedArray<StringName>());
	_state = State::ACTIVE;
}

void RagdollController::stop_ragdoll(float p_blend_time) {
	Skeleton3D *sk = get_skeleton();
	if (!sk || _state != State::ACTIVE) {
		return; // not currently ragdolling - nothing to snapshot or stop
	}
	if (!_cache_ready) {
		_cache_bone_count(sk);
	}
	if (!_simulator) {
		_state = State::NONE; // shouldn't be reachable (start_ragdoll would have bailed first), belt and suspenders
		return;
	}

	// This IS the AnimBP's PoseSnapshot: capture the pose physics left the
	// skeleton in, one quaternion read per bone, into the preallocated array.
	// Bone poses are still read/written through Skeleton3D itself even
	// though simulation start/stop goes through the PhysicalBoneSimulator3D -
	// the simulator writes its results back into the same Skeleton3D bone
	// pose array everything else in this module already reads/writes.
	for (int i = 0; i < _bone_count; i++) {
		_snapshot_rot.write[i] = sk->get_bone_pose_rotation(i);
	}

	_simulator->physical_bones_stop_simulation();

	_blend_duration = MAX(p_blend_time, 0.0f);
	_blend_elapsed = 0.0f;
	// 0-second blend -> snap straight to NONE, matching the AnimBP comment
	// on AnimStateTransitionNode_0 ("Transition to the Blend Out is 0").
	_state = _blend_duration > 0.0001f ? State::BLEND_OUT : State::NONE;
	if (_state == State::BLEND_OUT) {
		print_line("[RagdollDbg] entering BLEND_OUT - stop_ragdoll() was called"); // TEMP diagnostic
	}
}

void RagdollController::_process_modification(double p_delta) {
	// FIX: same gap HeadLookFootIkModifier had - SkeletonModifier3D nodes
	// run inside the EDITOR's own scene view too, not just at runtime.
	// With the scene open in an editor tab while Play is running (same
	// process), this could tick a second, editor-side copy alongside the
	// real gameplay one. Low practical impact here since this early-outs
	// unless actively BLEND_OUT'ing, but guarding for consistency with
	// the same fix applied to HeadLookFootIkModifier.
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	if (_state != State::BLEND_OUT) {
		return; // NONE: fully animated, nothing to do. ACTIVE: physics owns the pose.
	}

	Skeleton3D *sk = get_skeleton();
	if (!sk) {
		return;
	}

	_blend_elapsed += (float)p_delta;
	const float t = CLAMP(_blend_elapsed / _blend_duration, 0.0f, 1.0f);

	// AnimationTree has already written this frame's animated pose (this
	// modifier runs after it) - slerp from the ragdoll snapshot toward that
	// animated pose, bone by bone. No allocation: _snapshot_rot was sized
	// once in stop_ragdoll().
	for (int i = 0; i < _bone_count; i++) {
		const Quaternion animated = sk->get_bone_pose_rotation(i);
		sk->set_bone_pose_rotation(i, _snapshot_rot[i].slerp(animated, t));
	}

	if (t >= 1.0f) {
		_state = State::NONE;
	}
}
