#include "climb_controller.h"

ClimbController::Result ClimbController::probe(RayCast3D *p_forward, RayCast3D *p_ledge,
		RayCast3D *p_clearance, const Vector3 &p_feet_pos, const Tunables &p_t) const {
	if (!p_forward || !p_ledge || !p_forward->is_colliding()) {
		return Result::NONE;
	}

	const Vector3 wall_point = p_forward->get_collision_point();

	// Free-climb candidates need the ledge probe cast from HIGHER up than a
	// mantle needs, since the wall may extend well past mantle_high_max -
	// use the widest possible search height up front rather than re-probing.
	const Vector3 probe_origin = wall_point + Vector3(0.0f, p_t.free_climb_max_height + 0.3f, 0.0f);
	p_ledge->set_global_position(probe_origin);
	p_ledge->force_raycast_update();
	if (!p_ledge->is_colliding()) {
		return Result::NONE;
	}

	const float height = p_ledge->get_collision_point().y - p_feet_pos.y;

	if (height < 0.1f) {
		return Result::NONE; // beneath the floor / bad geometry read
	}
	if (height <= p_t.vault_max_height) {
		return Result::VAULT; // short, no clearance check needed - it's a hop
	}

	// Clearance check (the TODO from the original mantle probe): reject a
	// ledge that's tall enough to mantle but has no headroom to actually
	// stand on once up there - a false-positive the height-only test alone
	// can't catch.
	if (p_clearance) {
		const Vector3 ledge_point = p_ledge->get_collision_point();
		p_clearance->set_global_position(ledge_point + Vector3(0.0f, 0.05f, 0.0f));
		p_clearance->set_target_position(Vector3(0.0f, p_t.clearance_probe_height, 0.0f));
		p_clearance->force_raycast_update();
		if (p_clearance->is_colliding()) {
			return Result::NONE; // something's directly overhead - don't climb into it
		}
	}

	if (height <= p_t.mantle_low_max_height) {
		return Result::MANTLE_LOW;
	}
	if (height <= p_t.mantle_high_max_height) {
		return Result::MANTLE_HIGH;
	}
	if (height <= p_t.free_climb_max_height) {
		return Result::FREE_CLIMB_START;
	}
	return Result::NONE; // too tall even for free-climb
}
