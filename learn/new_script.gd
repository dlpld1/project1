@tool
extends EditorScript
## ---------------------------------------------------------------------
## measure_clip_speed.gd
##
## Measures a clip's TRUE natural travel speed by reading the hip bone's
## own position track directly - the exact value _walk_anim_speed/
## _run_anim_speed/etc. should be set to, since that's what those constants
## are actually meant to represent (the clip's own authored mocap speed),
## not a copy of any abstract gameplay-tuning number.
##
## Loads the character scene directly by path - no need to have anything
## open in the editor first. Run from the Script Editor: open this file,
## then File > Run (or Ctrl+Shift+X).
## ---------------------------------------------------------------------

# EDIT THIS: which clip to measure, and where to find it.
const CLIP_NAME := "ALS_N_Run_F"
const LIBRARY_NAME := "actions" # matches the "actions/ALS_N_Run_F" naming from your AnimCheck dump
const SCENE_PATH := "res://main.tscn"

# Root motion consumption is disabled in this project (commented out in
# source), but the intended bone path is known from that same line:
# "Skeleton3D:mixamorig1_Hips" - searched by substring below rather than
# exact NodePath match, in case the skeleton node's actual name differs.
const HIP_BONE_SEARCH := "mixamorig1_Hips"


func _run() -> void:
	var packed: PackedScene = load(SCENE_PATH)
	if packed == null:
		print("Could not load %s - check the path." % SCENE_PATH)
		return
	var scene: Node = packed.instantiate()
	if scene == null:
		print("Failed to instantiate %s." % SCENE_PATH)
		return

	_measure(scene)
	scene.free() # temporary instance, not added to any tree - clean it up


func _measure(scene: Node) -> void:
	var anim_player: AnimationPlayer = null
	_find_player(scene, func(p): anim_player = p)

	if anim_player == null:
		print("No AnimationPlayer found in %s." % SCENE_PATH)
		return

	var lib := anim_player.get_animation_library(LIBRARY_NAME)
	if lib == null:
		print("Library '%s' not found. Available libraries:" % LIBRARY_NAME)
		for l in anim_player.get_animation_library_list():
			print("  '%s'" % l)
		return

	var anim: Animation = lib.get_animation(CLIP_NAME)
	if anim == null:
		print("Clip '%s' not found in library '%s'." % [CLIP_NAME, LIBRARY_NAME])
		return

	var track_idx := -1
	print("Tracks matching '%s' in %s:" % [HIP_BONE_SEARCH, CLIP_NAME])
	for i in range(anim.get_track_count()):
		var path_str := str(anim.track_get_path(i))
		if path_str.contains(HIP_BONE_SEARCH):
			print("  [%d] %s (type %d)" % [i, path_str, anim.track_get_type(i)])
			if anim.track_get_type(i) == Animation.TYPE_POSITION_3D:
				track_idx = i

	if track_idx == -1:
		print("\nNo Position3D track found matching '%s'." % HIP_BONE_SEARCH)
		print("If a track WAS listed above with a different type, that's the")
		print("hip bone but without baked position data - root motion may live")
		print("on a different/separate track, or this clip may be in-place only.")
		return

	var length := anim.length
	var pos_start := anim.position_track_interpolate(track_idx, 0.0)
	var pos_end := anim.position_track_interpolate(track_idx, length)

	var displacement := Vector2(pos_end.x - pos_start.x, pos_end.z - pos_start.z)
	var distance := displacement.length()
	var speed := distance / length if length > 0.0 else 0.0

	print("\n--- %s ---" % CLIP_NAME)
	print("length: %.4f s" % length)
	print("start pos (XZ): (%.4f, %.4f)" % [pos_start.x, pos_start.z])
	print("end pos (XZ):   (%.4f, %.4f)" % [pos_end.x, pos_end.z])
	print("net XZ displacement: %.4f m" % distance)
	print("=> TRUE natural speed: %.4f m/s" % speed)
	print("\nSet _run_anim_speed to this value directly.")


func _find_player(node: Node, on_player: Callable) -> void:
	if node is AnimationPlayer:
		on_player.call(node)
	for child in node.get_children():
		_find_player(child, on_player)
