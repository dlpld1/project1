#include "health_component.h"

#include "core/error/error_macros.h"
#include "core/math/math_funcs.h"
#include "core/object/class_db.h"

// ── static storage ────────────────────────────────────────────────────────────
// Defined once here; the linker gives them exactly one storage location shared
// across all HealthComponent instances. No per-instance cost.
StringName HealthComponent::_sn_died;
StringName HealthComponent::_sn_health_changed;
StringName HealthComponent::_sn_damage_taken;

// ── bind ──────────────────────────────────────────────────────────────────────
// Runs ONCE at engine startup — ideal place to hash StringNames.
void HealthComponent::_bind_methods() {
	// Cache signal names here — _bind_methods is called exactly once per class,
	// so this is the zero-cost moment to pay the hashing price.
	_sn_died = StringName("died");
	_sn_health_changed = StringName("health_changed");
	_sn_damage_taken = StringName("damage_taken");

	// Signals
	ADD_SIGNAL(MethodInfo("died"));
	ADD_SIGNAL(MethodInfo("health_changed",
			PropertyInfo(Variant::FLOAT, "new_health")));
	ADD_SIGNAL(MethodInfo("damage_taken",
			PropertyInfo(Variant::FLOAT, "amount"),
			PropertyInfo(Variant::FLOAT, "new_health")));

	// Methods
	ClassDB::bind_method(D_METHOD("take_damage", "amount"), &HealthComponent::take_damage);
	ClassDB::bind_method(D_METHOD("heal", "amount"), &HealthComponent::heal);
	ClassDB::bind_method(D_METHOD("is_dead"), &HealthComponent::is_dead);

	ClassDB::bind_method(D_METHOD("get_max_health"), &HealthComponent::get_max_health);
	ClassDB::bind_method(D_METHOD("set_max_health", "v"), &HealthComponent::set_max_health);
	ClassDB::bind_method(D_METHOD("get_current_health"), &HealthComponent::get_current_health);
	ClassDB::bind_method(D_METHOD("set_current_health", "v"), &HealthComponent::set_current_health);

	// Properties (inspector)
	ADD_GROUP("Health", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_health",
						 PROPERTY_HINT_RANGE, "1,9999,0.1"),
			"set_max_health", "get_max_health");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "current_health",
						 PROPERTY_HINT_RANGE, "0,9999,0.1"),
			"set_current_health", "get_current_health");
}

// ── notification ──────────────────────────────────────────────────────────────
void HealthComponent::_notification(int p_what) {
	if (p_what == NOTIFICATION_READY) {
		_ready();
	}
	// No PROCESS hook — health has zero per-frame logic.
	// Not calling set_process(true) means the engine never touches this node
	// in the process loop at all; it only wakes on signal/method calls.
}

// ── ready ─────────────────────────────────────────────────────────────────────
void HealthComponent::_ready() {
	// Only sync current → max if the inspector never explicitly set current_health.
	// If a designer set current_health = 50 for a pre-damaged enemy, respect it.
	if (!_health_initialized) {
		_current_health = _max_health;
	}
}

// ── take_damage ───────────────────────────────────────────────────────────────
void HealthComponent::take_damage(float p_amount) {
	// Negative damage would silently heal — treat as a caller bug.
	ERR_FAIL_COND(p_amount < 0.0f);

	// Early-out if already dead — no state change, no signals.
	if (is_dead()) {
		return;
	}

	_current_health = MAX(_current_health - p_amount, 0.0f);

	// Cached StringNames — integer compare internally, no hashing.
	emit_signal(_sn_damage_taken, p_amount, _current_health);
	emit_signal(_sn_health_changed, _current_health);

	if (is_dead()) {
		emit_signal(_sn_died);
	}
}

// ── heal ──────────────────────────────────────────────────────────────────────
void HealthComponent::heal(float p_amount) {
	// Negative healing would silently damage — treat as a caller bug.
	ERR_FAIL_COND(p_amount < 0.0f);

	if (is_dead()) {
		return;
	}

	_current_health = MIN(_current_health + p_amount, _max_health);
	emit_signal(_sn_health_changed, _current_health);
}

// ── is_dead ───────────────────────────────────────────────────────────────────
bool HealthComponent::is_dead() const {
	return _current_health <= 0.0f;
}

// ── set_max_health ────────────────────────────────────────────────────────────
void HealthComponent::set_max_health(float p_v) {
	ERR_FAIL_COND(p_v <= 0.0f);
	_max_health = p_v;
	// Clamp current so it never exceeds the new max.
	_current_health = MIN(_current_health, _max_health);
}

// ── set_current_health ────────────────────────────────────────────────────────
void HealthComponent::set_current_health(float p_v) {
	// Flag that the inspector explicitly set this value so _ready doesn't
	// overwrite it with _max_health.
	_health_initialized = true;

	_current_health = CLAMP(p_v, 0.0f, _max_health);

	// Guard emit — during scene deserialization the node isn't in the tree yet
	// so there are no listeners; emitting is pure waste.
	if (is_inside_tree()) {
		emit_signal(_sn_health_changed, _current_health);
	}
}
