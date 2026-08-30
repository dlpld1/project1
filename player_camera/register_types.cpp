#include "register_types.h"
#include "player_camera.h"
#include "core/object/class_db.h"

void initialize_player_camera_module(ModuleInitializationLevel p_level) {
    if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) { return; }
    GDREGISTER_CLASS(PlayerCamera);
}

void uninitialize_player_camera_module(ModuleInitializationLevel p_level) {
    if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) { return; }
}
