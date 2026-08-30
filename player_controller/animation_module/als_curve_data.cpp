#include "als_curve_data.h"
#include <algorithm>
bool AlsCurveData::load(const String &p_path) {
	_data.clear();
	_loaded = false;

	Ref<FileAccess> f = FileAccess::open(p_path, FileAccess::READ);
	if (f.is_null()) {
		ERR_PRINT("AlsCurveData: could not open '" + p_path + "' - foot-lock curves will fall back to defaults everywhere.");
		return false;
	}
	const String text = f->get_as_text();

	JSON json;
	const Error err = json.parse(text);
	if (err != OK) {
		ERR_PRINT("AlsCurveData: JSON parse error in '" + p_path + "': " + json.get_error_message() +
				" (line " + itos(json.get_error_line()) + ")");
		return false;
	}

	const Variant data_variant = json.get_data();
	if (data_variant.get_type() != Variant::DICTIONARY) {
		ERR_PRINT("AlsCurveData: '" + p_path + "' root is not a JSON object.");
		return false;
	}
	const Dictionary clips = data_variant;

	for (int ci = 0; ci < clips.size(); ci++) {
		const String clip_name = clips.get_key_at_index(ci);
		const Variant clip_variant = clips.get_value_at_index(ci);
		if (clip_variant.get_type() != Variant::DICTIONARY) {
			continue;
		}
		const Dictionary curves = clip_variant;

		HashMap<StringName, Vector<Keyframe>> curve_map;
		for (int vi = 0; vi < curves.size(); vi++) {
			const String curve_name = curves.get_key_at_index(vi);
			const Variant points_variant = curves.get_value_at_index(vi);
			if (points_variant.get_type() != Variant::ARRAY) {
				continue;
			}
			const Array points = points_variant;

			Vector<Keyframe> keys;
			keys.resize(points.size());
			for (int pi = 0; pi < points.size(); pi++) {
				const Variant point_variant = points[pi];
				if (point_variant.get_type() != Variant::ARRAY) {
					continue;
				}
				const Array point = point_variant;
				if (point.size() < 2) {
					continue;
				}
				Keyframe k;
				k.time = point[0];
				k.value = point[1];
				keys.write[pi] = k;
			}
			// Keyframes are already time-ordered from the extractor, but
			// sort defensively - sample() relies on ordering for its
			// linear scan.
			std::sort(keys.ptrw(), keys.ptrw() + keys.size(),
					[](const Keyframe &a, const Keyframe &b) { return a.time < b.time; });
			curve_map[StringName(curve_name)] = keys;
		}
		_data[StringName(clip_name)] = curve_map;
	}

	_loaded = true;
	print_line(vformat("AlsCurveData: loaded %d clips from '%s'.", clips.size(), p_path));
	return true;
}

bool AlsCurveData::has_curve(const StringName &p_clip, const StringName &p_curve) const {
	const HashMap<StringName, Vector<Keyframe>> *clip = _data.getptr(p_clip);
	if (!clip) {
		return false;
	}
	return clip->has(p_curve);
}

float AlsCurveData::sample(const StringName &p_clip, const StringName &p_curve, float p_time, float p_fallback) const {
	if (!_loaded) {
		return p_fallback;
	}
	const HashMap<StringName, Vector<Keyframe>> *clip = _data.getptr(p_clip);
	if (!clip) {
		return p_fallback;
	}
	const Vector<Keyframe> *keys_ptr = clip->getptr(p_curve);
	if (!keys_ptr || keys_ptr->is_empty()) {
		return p_fallback;
	}
	const Vector<Keyframe> &keys = *keys_ptr;

	if (p_time <= keys[0].time) {
		return keys[0].value;
	}
	const int last = keys.size() - 1;
	if (p_time >= keys[last].time) {
		return keys[last].value;
	}

	// Linear scan - these clips have ~70 keyframes each (per the extractor
	// output), and this is only ever called a handful of times per frame
	// (a few curves, during Stop/Turn states only) - not worth a binary
	// search for a list this short.
	for (int i = 0; i < last; i++) {
		if (p_time >= keys[i].time && p_time <= keys[i + 1].time) {
			const float span = keys[i + 1].time - keys[i].time;
			const float t = span > 0.0001f ? (p_time - keys[i].time) / span : 0.0f;
			return Math::lerp(keys[i].value, keys[i + 1].value, t);
		}
	}
	return p_fallback; // unreachable given the clamps above, kept as a safe fallback
}
