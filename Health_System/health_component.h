#pragma once

#include "core/string/string_name.h"
#include "scene/main/node.h"

class HealthComponent : public Node {
	GDCLASS(HealthComponent, Node)

public:
	HealthComponent() = default;
	~HealthComponent() = default;

	// ── public API ────────────────────────────────────────────────────────────
	void take_damage(float p_amount);
	void heal(float p_amount);
	bool is_dead() const;

	// ── getters / setters ─────────────────────────────────────────────────────
	float get_max_health() const { return _max_health; }
	void set_max_health(float p_v);

	float get_current_health() const { return _current_health; }
	void set_current_health(float p_v);

protected:
	static void _bind_methods();
	void _notification(int p_what); // must be protected for engine dispatch

private:
	// ── tunables ──────────────────────────────────────────────────────────────
	float _max_health = 100.0f;
	float _current_health = 100.0f;

	// ── state ─────────────────────────────────────────────────────────────────
	// Tracks whether the inspector explicitly set current_health before _ready.
	// Prevents _ready from silently overwriting a designer-set value (e.g. 50hp
	// for a pre-damaged enemy).
	bool _health_initialized = false;

	// ── cached signal StringNames ─────────────────────────────────────────────
	// Hashed once in _bind_methods (engine startup), then every emit_signal call
	// is just an integer compare — no runtime hashing cost per call.
	static StringName _sn_died;
	static StringName _sn_health_changed;
	static StringName _sn_damage_taken;

	// ── private helpers ───────────────────────────────────────────────────────
	void _ready();
};
