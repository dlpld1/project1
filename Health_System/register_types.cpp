#include "register_types.h"
#include "health_component.h"
#include "core/object/class_db.h"

void initialize_Health_System_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	ClassDB::register_class<HealthComponent>();
}

void uninitialize_Health_System_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
}
