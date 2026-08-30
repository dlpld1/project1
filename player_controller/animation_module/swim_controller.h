#pragma once

#include "core/math/vector3.h"
#include "scene/3d/physics/ray_cast_3d.h"

// Plain C++ helper. Owns no nodes - PlayerController still owns the water-
// surface probe (a RayCast3D pointing up, same "caller owns nodes, this
// owns logic" split as ClimbController). Deliberately NOT an Area3D-based
// design: a single upward raycast against a water plane's collision is
// cheaper than area enter/exit signal bookkeeping and doesn't require the
// water volume to carry a physics body at all if you're using a shader-only
// ocean/plane - just needs *some* collider at the surface.
class SwimController {
public:
	struct Tunables {
		float swim_speed = 3.5f;
		float surface_dive_speed = 4.0f;
		float buoyancy = 6.0f; // upward accel while submerged, pre-input
		float water_drag = 3.0f; // exponential velocity damping while wet
		float surface_offset = 0.3f; // how far above the surface the head sits when floating idle
	};

	// p_surface_probe casts UP from feet; is_colliding() + collision_point.y
	// tells us the water surface height directly above the character.
	// Returns true and fills r_water_surface_y if currently submerged.
	bool sample(RayCast3D *p_surface_probe, const Vector3 &p_feet_pos, float &r_water_surface_y) const;

	// Call every physics tick while submerged, in place of
	// PlayerController's normal gravity+_move_horizontal combo.
	void apply_swim_motion(float p_dt, const Vector3 &p_wish, bool p_dive,
			float p_water_surface_y, const Vector3 &p_feet_pos,
			const Tunables &p_t, Vector3 &r_vel) const;
};
