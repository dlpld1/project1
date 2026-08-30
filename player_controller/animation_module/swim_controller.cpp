#include "swim_controller.h"

bool SwimController::sample(RayCast3D *p_surface_probe, const Vector3 &p_feet_pos, float &r_water_surface_y) const {
	if (!p_surface_probe) {
		return false;
	}
	p_surface_probe->force_raycast_update();
	if (!p_surface_probe->is_colliding()) {
		return false;
	}
	const float surface_y = p_surface_probe->get_collision_point().y;
	r_water_surface_y = surface_y;
	// Submerged only if feet are actually below the surface, not just "the
	// probe happens to see water somewhere above" (it always will, on land
	// near a lake, since the probe is a long upward ray).
	return p_feet_pos.y < surface_y;
}

void SwimController::apply_swim_motion(float p_dt, const Vector3 &p_wish, bool p_dive,
		float p_water_surface_y, const Vector3 &p_feet_pos,
		const Tunables &p_t, Vector3 &r_vel) const {
	// Depth below surface, clamped non-negative - used to fade buoyancy near
	// the surface so floating settles instead of bobbing forever.
	const float depth = MAX(p_water_surface_y - p_feet_pos.y, 0.0f);
	const float target_depth = p_t.surface_offset;

	float vertical_wish = 0.0f;
	if (p_dive) {
		vertical_wish = -p_t.surface_dive_speed;
	} else if (depth < target_depth) {
		// Below target float depth -> buoyancy pushes up, scaled by how far
		// under target we are so it settles instead of overshooting the
		// surface repeatedly.
		vertical_wish = p_t.buoyancy * MIN((target_depth - depth) / MAX(target_depth, 0.01f), 1.0f);
	}

	const Vector3 wish_3d(p_wish.x, vertical_wish / MAX(p_t.swim_speed, 0.01f), p_wish.z);
	const Vector3 target_vel = wish_3d.length_squared() > 0.0001f
			? wish_3d.normalized() * p_t.swim_speed
			: Vector3();

	// Exponential drag toward target, same "1 - e^-kt via t clamp" shape
	// used everywhere else in this codebase (_move_horizontal, camera zoom,
	// position glide) rather than a bespoke damping formula here.
	const float t = MIN(p_t.water_drag * p_dt, 1.0f);
	r_vel = r_vel.lerp(target_vel, t);
}
