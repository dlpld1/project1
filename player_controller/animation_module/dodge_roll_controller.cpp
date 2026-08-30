#include "dodge_roll_controller.h"

void DodgeRollController::bind(AnimationTree *p_tree) {
	_tree = p_tree;
	if (!_tree) {
		return;
	}
	// Built once - zero string work on the hot path (trigger() below is
	// pure StringName/enum lookups after this).
	_p_playback = StringName("parameters/Dodge/playback");
	_sn_dir[(uint8_t)Direction::FORWARD] = StringName("F");
	_sn_dir[(uint8_t)Direction::BACK] = StringName("B");
	_sn_dir[(uint8_t)Direction::LEFT] = StringName("L");
	_sn_dir[(uint8_t)Direction::RIGHT] = StringName("R");
	_playback = Ref<AnimationNodeStateMachinePlayback>();
	_active = false;
}

void DodgeRollController::trigger(const Vector3 &p_wish_local) {
	if (!_tree || _active) {
		return; // ignore re-entry while a dodge is already in flight
	}

	// Classify by the dominant local axis - cheap, branchy, no atan2/trig
	// needed since we only care about 4 buckets.
	const float ax = Math::abs(p_wish_local.x);
	const float az = Math::abs(p_wish_local.z);
	if (ax < 0.15f && az < 0.15f) {
		_dir = Direction::BACK; // no input -> backstep, standard convention
	} else if (az >= ax) {
		_dir = p_wish_local.z < 0.0f ? Direction::FORWARD : Direction::BACK;
	} else {
		_dir = p_wish_local.x > 0.0f ? Direction::RIGHT : Direction::LEFT;
	}

	if (_playback.is_null()) {
		_playback = _tree->get(_p_playback);
	}
	if (_playback.is_valid()) {
		_playback->travel(_sn_dir[(uint8_t)_dir]);
		_active = true;
	}
}

bool DodgeRollController::poll_finished() {
	if (!_active || _playback.is_null()) {
		return false;
	}
	// Auto-advance transition (wired in animation_tree_builder) already
	// carries it back to a neutral leaf when the clip ends - just check if
	// we've left the Dodge sub-machine's active leaf set.
	const bool still_in_dodge = _playback->get_current_node() != StringName("Neutral");
	if (!still_in_dodge) {
		_active = false;
		return true;
	}
	return false;
}
