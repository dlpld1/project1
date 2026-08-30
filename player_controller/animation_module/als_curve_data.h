#pragma once

#include "core/io/json.h"
#include "core/io/file_access.h"
#include "core/string/string_name.h"
#include "core/templates/hash_map.h"
#include "core/variant/variant.h"

// Plain C++ helper - loads the JSON produced by the offline FBX curve
// extractor (a Python script parsing raw ALS .FBX files directly, since
// neither Godot's nor Blender's FBX importer preserves these curves -
// they're free-floating AnimationCurveNode objects not attached to any
// bone/Model, which neither importer's node-path-based Animation track
// system has anywhere to attach them to).
//
// JSON shape: { "ClipName": { "CurveName": [[time_sec, value], ...], ... }, ... }
//
// Usage:
//   AlsCurveData curves;
//   curves.load("res://animation_data/als_all_curves.json");
//   float lock_l = curves.sample("ALS_N_Stop_L_Down", "FootLock_L", playback_time);
class AlsCurveData {
public:
	// Loads once - call from PlayerController::_on_ready(). Safe to call
	// with a path that doesn't exist (logs an error, sample() then always
	// returns the fallback value, matching a "no curve data" degrade-
	// gracefully posture rather than crashing).
	bool load(const String &p_path);

	// Linear interpolation between the two keyframes surrounding p_time.
	// Returns p_fallback if the clip or curve isn't found, or if p_time is
	// before the first / after the last keyframe (clamps to the nearest
	// endpoint's value instead of extrapolating).
	float sample(const StringName &p_clip, const StringName &p_curve, float p_time, float p_fallback = 0.0f) const;

	// True if this exact (clip, curve) pair has real data loaded - lets a
	// caller distinguish "value is legitimately 0" from "no data, using
	// fallback" if that distinction matters somewhere.
	bool has_curve(const StringName &p_clip, const StringName &p_curve) const;

private:
	struct Keyframe {
		float time = 0.0f;
		float value = 0.0f;
	};

	// clip name -> curve name -> sorted keyframe list
	HashMap<StringName, HashMap<StringName, Vector<Keyframe>>> _data;
	bool _loaded = false;
};