#pragma once

#include "core/math/vector3.h"
#include "scene/3d/physics/ray_cast_3d.h"

// Plain C++ helper - stateless probe logic split out of PlayerController so
// vault/mantle/free-climb classification isn't tangled into
// _resolve_motion_state(). Owns no nodes; PlayerController still owns and
// assigns the RayCast3Ds, same as the existing mantle probes.
class ClimbController {
public:
	enum class Result : uint8_t { NONE,
		VAULT, // low obstacle, quick hop-over, no full mantle animation
		MANTLE_LOW,
		MANTLE_HIGH,
		FREE_CLIMB_START // tall wall, enters a sustained climb state
	};

	struct Tunables {
		float vault_max_height = 0.6f;
		float mantle_low_max_height = 1.3f;
		float mantle_high_max_height = 2.2f;
		float free_climb_min_height = 2.2f;
		float free_climb_max_height = 6.0f; // beyond this, don't auto-grab
		float clearance_probe_height = 0.5f; // headroom needed above the ledge to accept it
	};

	// p_forward must already be colliding (checked by caller, same contract
	// PlayerController::_update_mantle_probe used). p_ledge/p_clearance are
	// repositioned in-place here, exactly like the existing mantle probe.
	// Returns NONE if nothing usable was found (wrong height, or blocked
	// clearance above the ledge - this is what the original TODO asked for).
	Result probe(RayCast3D *p_forward, RayCast3D *p_ledge, RayCast3D *p_clearance,
			const Vector3 &p_feet_pos, const Tunables &p_t) const;
};
