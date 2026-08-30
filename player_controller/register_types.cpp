#include "register_types.h"

#include "player_controller.h"

#include "head_look_foot_ik_modifier.h"

#include "animation_module/weapon_aim_ik.h"

#include "animation_module/ragdoll_controller.h"

#include "core/object/class_db.h"

void initialize_player_controller_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
	GDREGISTER_CLASS(PlayerController);
	GDREGISTER_CLASS(HeadLookFootIkModifier);
	GDREGISTER_CLASS(WeaponAimIk);
	GDREGISTER_CLASS(RagdollController);
}

void uninitialize_player_controller_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
}
