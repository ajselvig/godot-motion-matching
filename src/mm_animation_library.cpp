#include "mm_animation_library.h"

#include "common.h"
#include "features/mm_feature.h"
#include "math/hash.h"
#include "math/stats.hpp"
#include "mm_character.h"

void MMAnimationLibrary::bake_data(const MMCharacter* p_character, const AnimationMixer* p_player, const Skeleton3D* p_skeleton) {
    ERR_FAIL_COND(features.is_empty());

    motion_data.clear();
    db_anim_index.clear();
    db_time_index.clear();
    db_pose_offset.clear();

    // Set up every feature before counting dimensions: setup_skeleton() can change them (the
    // trajectory feature copies its point counts from the character).
    int32_t dim_count = 0;
    for (auto i = 0; i < features.size(); ++i) {
        MMFeature* f = Object::cast_to<MMFeature>(features[i]);
        f->setup_skeleton(p_character, p_player, p_skeleton);
        dim_count += f->get_dimension_count();
    }

    TypedArray<StringName> animation_list = get_animation_list();

    // Normalization data
    std::vector<std::vector<StatsAccumulator>> stats(features.size());

    PackedFloat32Array data;
    int32_t current_pose_offset = 0;
    // For every animation
    for (int64_t animation_index = 0; animation_index < animation_list.size(); animation_index++) {
        const StringName& anim_name = animation_list[animation_index];
        Ref<Animation> animation = get_animation(anim_name);
        db_pose_offset.push_back(current_pose_offset);

        // Initialize features
        for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
            MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
            stats[feature_index].resize(feature->get_dimension_count());
            feature->setup_for_animation(animation);
        }

        const double animation_length = get_baked_length(animation);
        const double time_step = 1.0f / get_sampling_rate();
        int pose_count = 0;
        // Every time step
        for (double time = 0; time < animation_length; time += time_step) {
            PackedFloat32Array pose_data;
            // For every feature
            for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
                const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
                const PackedFloat32Array feature_data = feature->bake_animation_pose(animation, time);

                ERR_FAIL_COND(feature_data.size() != feature->get_dimension_count());

                // Update stats
                for (int64_t feature_element_index = 0; feature_element_index < feature_data.size(); feature_element_index++) {
                    stats[feature_index][feature_element_index].add_sample(feature_data[feature_element_index]);
                }

                pose_data.append_array(feature_data);
                current_pose_offset += feature->get_dimension_count();
            }

            ERR_FAIL_COND(pose_data.size() != dim_count);

            // Update dataset
            data.append_array(pose_data);
            db_anim_index.push_back(animation_index);
            db_time_index.push_back(time);
            pose_count++;
        }
    }

    // Compute mean and standard deviation
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);

        PackedFloat32Array feature_means;
        feature_means.resize(feature->get_dimension_count());
        PackedFloat32Array feature_std_devs;
        feature_std_devs.resize(feature->get_dimension_count());
        PackedFloat32Array feature_mins;
        feature_mins.resize(feature->get_dimension_count());
        PackedFloat32Array feature_maxes;
        feature_maxes.resize(feature->get_dimension_count());

        for (int64_t feature_element_index = 0; feature_element_index < feature->get_dimension_count(); feature_element_index++) {
            feature_means.set(feature_element_index, stats[feature_index][feature_element_index].get_mean());
            feature_std_devs.set(feature_element_index, stats[feature_index][feature_element_index].get_standard_deviation());
            feature_mins.set(feature_element_index, stats[feature_index][feature_element_index].get_min());
            feature_maxes.set(feature_element_index, stats[feature_index][feature_element_index].get_max());
        }

        feature->set_means(feature_means);
        feature->set_std_devs(feature_std_devs);
        feature->set_mins(feature_mins);
        feature->set_maxes(feature_maxes);
    }

    _normalize_data(data, dim_count);

    motion_data = data.duplicate();

    schema_hash = compute_features_hash();

    _kd_tree = std::make_unique<KDTree>(motion_data.ptr(), dim_count, ((int32_t)motion_data.size()) / dim_count);
    _mask.clear();
    node_indices = PackedInt32Array(_kd_tree->get_node_indices());
}

void MMAnimationLibrary::bake(MMCharacter* p_character) {
    ERR_FAIL_NULL_MSG(p_character, "bake() needs an MMCharacter.");
    ERR_FAIL_NULL_MSG(p_character->get_skeleton(), "The MMCharacter has no skeleton set.");
    ERR_FAIL_NULL_MSG(p_character->get_animation_mixer(), "The MMCharacter has no animation_tree set.");
    bake_data(p_character, p_character->get_animation_mixer(), p_character->get_skeleton());
}

MMQueryOutput MMAnimationLibrary::query(const MMQueryInput& p_query_input, const MMQueryOptions& p_options) {
    PackedFloat32Array query_vector = PackedFloat32Array();
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        if (!feature) {
            continue;
        }
        PackedFloat32Array feature_data = feature->evaluate_runtime_data(p_query_input);
        feature->normalize(feature_data.ptrw());
        query_vector.append_array(feature_data);
    }

    const int32_t pose_count = query_vector.is_empty() ? 0 : motion_data.size() / query_vector.size();
    const std::vector<uint8_t>* excluded = nullptr;
    if (!p_query_input.excluded_animations.is_empty()) {
        excluded = &_get_exclusion_mask(p_query_input.excluded_animations);
    }

    // The playing pose, unless its animation is excluded: then the search must leave it.
    int32_t current_pose = -1;
    if (!p_options.current_animation.is_empty()) {
        current_pose = find_pose_index(p_options.current_animation, p_options.current_time);
        if (current_pose >= pose_count || (current_pose >= 0 && excluded && (*excluded)[current_pose])) {
            current_pose = -1;
        }
    }

    std::vector<uint8_t> window_mask;
    if (p_options.same_clip_window > 0.0 && !p_options.current_animation.is_empty()) {
        const int32_t anim_index = get_animation_list().find(StringName(p_options.current_animation));
        if (anim_index >= 0) {
            window_mask = excluded ? *excluded : std::vector<uint8_t>(pose_count, 0);
            Ref<Animation> animation = get_animation(StringName(p_options.current_animation));
            const bool loops = animation.is_valid() && animation->get_loop_mode() != Animation::LOOP_NONE;
            const double length = animation.is_valid() ? animation->get_length() : 0.0;
            const int64_t dim_count = query_vector.size();
            const int32_t first = db_pose_offset[anim_index] / dim_count;
            const int32_t end = anim_index + 1 < db_pose_offset.size() ? db_pose_offset[anim_index + 1] / dim_count : pose_count;
            for (int32_t pose = first; pose < end && pose < pose_count; pose++) {
                double distance = Math::abs(db_time_index[pose] - p_options.current_time);
                if (loops && length > 0.0) {
                    distance = MIN(distance, length - distance);
                }
                if (distance < p_options.same_clip_window) {
                    window_mask[pose] = 1;
                }
            }
            excluded = &window_mask;
        }
    }

    MMQueryOutput result = _search_kd_tree(query_vector, excluded);
    if (current_pose < 0) {
        return result;
    }
    if (result.matched_pose_index < 0) {
        result.is_current_pose = true;
        return result;
    }
    if (current_pose != result.matched_pose_index) {
        // Prefer continuing what is playing: switching costs a cross-fade, and near-ties make the
        // search flicker between clips several times per second.
        const float best_cost = _compute_feature_costs(result.matched_pose_index, query_vector, nullptr);
        const float current_cost = _compute_feature_costs(current_pose, query_vector, nullptr);
        if (current_cost - best_cost < p_options.switch_threshold) {
            result.is_current_pose = true;
            if (include_cost_results) {
                result.feature_costs.clear();
                result.cost = _compute_feature_costs(current_pose, query_vector, &result.feature_costs);
            }
        }
    }
    return result;
}

const std::vector<uint8_t>& MMAnimationLibrary::_get_exclusion_mask(const PackedStringArray& p_patterns) {
    const size_t pose_count = db_anim_index.size();
    if (_mask.size() == pose_count && _mask_patterns == p_patterns) {
        return _mask;
    }
    _mask_patterns = p_patterns;
    const TypedArray<StringName> animation_list = get_animation_list();
    // "!pattern" excludes the animations it doesn't match: with any of them, an animation must
    // match one of them to stay.
    bool has_kept = false;
    for (const String& pattern : p_patterns) {
        has_kept = has_kept || pattern.begins_with("!");
    }
    std::vector<uint8_t> excluded_animation(animation_list.size(), 0);
    for (int64_t anim_index = 0; anim_index < animation_list.size(); anim_index++) {
        const String name = animation_list[anim_index];
        bool excluded = false;
        bool kept = !has_kept;
        for (const String& pattern : p_patterns) {
            if (pattern.begins_with("!")) {
                kept = kept || name.match(pattern.substr(1));
            } else {
                excluded = excluded || name.match(pattern);
            }
        }
        excluded_animation[anim_index] = excluded || !kept ? 1 : 0;
    }
    _mask.assign(pose_count, 0);
    for (size_t pose = 0; pose < pose_count; pose++) {
        const int32_t anim_index = db_anim_index[pose];
        _mask[pose] = anim_index >= 0 && anim_index < static_cast<int32_t>(excluded_animation.size()) ? excluded_animation[anim_index] : 0;
    }
    return _mask;
}

int32_t MMAnimationLibrary::find_pose_index(const String& p_animation, double p_time) const {
    const int64_t dim_count = get_dim_count();
    const int32_t anim_index = get_animation_list().find(StringName(p_animation));
    if (dim_count <= 0 || anim_index < 0 || anim_index >= db_pose_offset.size()) {
        return -1;
    }
    const int32_t first_pose = db_pose_offset[anim_index] / dim_count;
    const int32_t end_pose = anim_index + 1 < db_pose_offset.size()
        ? db_pose_offset[anim_index + 1] / dim_count
        : motion_data.size() / dim_count;
    const int32_t anim_pose_count = end_pose - first_pose;
    if (anim_pose_count <= 0) {
        return -1;
    }
    int32_t pose = static_cast<int32_t>(Math::round(p_time * get_sampling_rate()));
    Ref<Animation> animation = get_animation(StringName(p_animation));
    if (animation.is_valid() && animation->get_loop_mode() != Animation::LOOP_NONE) {
        pose = Math::posmod(pose, anim_pose_count);
    } else if (pose >= anim_pose_count) {
        return -1;
    }
    return first_pose + MAX(pose, 0);
}

int64_t MMAnimationLibrary::get_dim_count() const {
    int64_t dim_count = 0;
    for (auto i = 0; i < features.size(); ++i) {
        MMFeature* f = Object::cast_to<MMFeature>(features[i]);
        dim_count += f->get_dimension_count();
    }

    return dim_count;
}

int64_t MMAnimationLibrary::get_animation_pose_count(String p_animation_name) const {
    TypedArray<StringName> animation_list = get_animation_list();
    Ref<Animation> animation = get_animation(p_animation_name);
    if (animation.is_null()) {
        return 0;
    };
    const double animation_length = get_baked_length(animation);
    const double time_step = 1.0f / get_sampling_rate();
    return static_cast<int32_t>(UtilityFunctions::ceil(animation_length / time_step - 1e-6));
}

double MMAnimationLibrary::get_baked_length(const Ref<Animation>& p_animation) const {
    const double length = p_animation->get_length();
    if (p_animation->get_loop_mode() != Animation::LOOP_NONE || end_margin <= 0.f) {
        return length;
    }
    return MAX(length - end_margin, 1.0 / get_sampling_rate());
}

void MMAnimationLibrary::display_data(const Ref<EditorNode3DGizmo>& p_gizmo, const Transform3D& p_transform, String p_animation_name, int32_t p_pose_index) const {
    const int32_t anim_index = get_animation_list().find(p_animation_name);
    const int32_t dim_count = get_dim_count();
    int32_t start_frame_index = db_pose_offset[anim_index];
    int32_t frame_index = start_frame_index + p_pose_index * dim_count;

    for (size_t feature_index = 0; feature_index < features.size(); feature_index++) {
        const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        const float* frame_motion_data = motion_data.ptr() + frame_index;
        feature->display_data(p_gizmo, p_transform, frame_motion_data);
        frame_index += feature->get_dimension_count();
    }
}

int64_t MMAnimationLibrary::compute_features_hash() const {
    int64_t hash = 0;
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        TypedArray<Dictionary> feature_properties = feature->get_property_list();
        for (int64_t property_index = 0; property_index < feature_properties.size(); property_index++) {
            // TODO: This needs work, but works for now
            const Dictionary feature_property = Dictionary(feature_properties[property_index]);
            const String property_name = feature_property["name"];
            const uint32_t property_type = feature_property["type"];
            const bool property_is_stats =
                property_name == "means" ||
                property_name == "std_devs" ||
                property_name == "mins" ||
                property_name == "maxes";
            const bool is_resource_property = property_name.contains("resource");
            if (property_type != Variant::OBJECT &&
                property_type != Variant::NIL &&
                !property_is_stats &&
                !is_resource_property) {
                hash = hash_combine(hash, property_name.hash());
                hash = hash_combine(hash, feature->get(property_name).hash());
            }
        }
    }
    return hash;
}

bool MMAnimationLibrary::needs_baking() const {
    return schema_hash != compute_features_hash();
}

void MMAnimationLibrary::_normalize_data(PackedFloat32Array& p_data, size_t p_dim_count) const {
    ERR_FAIL_COND(p_data.is_empty() || (p_data.size() % p_dim_count != 0));

    for (int64_t frame_index = 0; frame_index < p_data.size(); frame_index += p_dim_count) {

        int dim_index = 0;
        for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
            const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
            feature->normalize(p_data.ptrw() + frame_index + dim_index);
            dim_index += feature->get_dimension_count();
        }
    }
}

float MMAnimationLibrary::_compute_feature_costs(int p_pose_index, const PackedFloat32Array& p_query, Dictionary* p_feature_costs) const {
    float pose_cost = 0.f;
    int start_frame_index = p_pose_index * p_query.size();
    int start_feature_index = 0;
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        if (!feature) {
            continue;
        }

        float feature_cost = 0.f;
        for (int64_t feature_dim_index = 0; feature_dim_index < feature->get_dimension_count(); feature_dim_index++) {
            feature_cost += distance_squared((motion_data.ptr() + start_frame_index + start_feature_index + feature_dim_index),
                                             (p_query.ptr() + start_feature_index + feature_dim_index),
                                             1) *
                feature->calculate_normalized_weight(feature_dim_index);
        }

        if (p_feature_costs) {
            p_feature_costs->get_or_add(feature->get_class(), feature_cost);
        }

        pose_cost += feature_cost;
        start_feature_index += feature->get_dimension_count();
    }
    return pose_cost;
}

MMQueryOutput MMAnimationLibrary::_search_naive(const PackedFloat32Array& p_query) const {
    float cost = FLT_MAX;
    MMQueryOutput result;
    TypedArray<StringName> animation_list = get_animation_list();
    int32_t dim_count = p_query.size();
    int64_t best_pose_index = -1;
    for (int64_t start_frame_index = 0; start_frame_index < motion_data.size(); start_frame_index += dim_count) {
        int start_feature_index = start_frame_index;
        float pose_cost = 0.f;
        Dictionary feature_costs;
        for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
            const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
            if (!feature) {
                continue;
            }

            float feature_cost = 0.f;
            for (int64_t feature_dim_index = 0; feature_dim_index < feature->get_dimension_count(); feature_dim_index++) {
                feature_cost += distance_squared((motion_data.ptr() + start_frame_index + start_feature_index + feature_dim_index),
                                                 (p_query.ptr() + start_feature_index + feature_dim_index),
                                                 1) *
                    feature->calculate_normalized_weight(feature_dim_index);
            }

            feature_costs.get_or_add(feature->get_class(), feature_cost);
            pose_cost += feature_cost;
            start_feature_index += feature->get_dimension_count();
        }

        if (pose_cost < cost) {
            cost = pose_cost;
            best_pose_index = start_frame_index / dim_count;
        }
    }

    String library_name = get_path().get_file().get_basename() + "/";
    if (library_name.is_empty()) {
        library_name = get_name() + "/";
    }

    result.matched_pose_index = best_pose_index;
    result.animation_match = library_name + UtilityFunctions::str(animation_list[db_anim_index[best_pose_index]]);
    result.time_match = db_time_index[best_pose_index];

    if (include_cost_results) {
        result.matched_frame_data = motion_data.slice(
            best_pose_index * dim_count,
            (best_pose_index + 1) * dim_count);

        result.cost = _compute_feature_costs(
            best_pose_index,
            p_query,
            &result.feature_costs);
    }

    return result;
}

MMQueryOutput MMAnimationLibrary::_search_kd_tree(const PackedFloat32Array& p_query, const std::vector<uint8_t>* p_excluded) {
    if (!_kd_tree) {
        int32_t dim_count = p_query.size();
        _kd_tree = std::make_unique<KDTree>(dim_count);
        _kd_tree->rebuild_tree(((int32_t)motion_data.size()) / dim_count, node_indices);
    }

    std::vector<float> dimension_weights;
    for (int64_t feature_index = 0; feature_index < features.size(); feature_index++) {
        const MMFeature* feature = Object::cast_to<MMFeature>(features[feature_index]);
        if (!feature) {
            continue;
        }
        for (int64_t feature_dim_index = 0; feature_dim_index < feature->get_dimension_count(); feature_dim_index++) {
            dimension_weights.push_back(feature->calculate_normalized_weight(feature_dim_index));
        }
    }

    int nodes_visited = 0;
    int best_pose_index = _kd_tree->search_nn(
        motion_data.ptr(),
        p_query.ptr(),
        dimension_weights,
        p_excluded);

    MMQueryOutput result;
    if (best_pose_index < 0) {
        return result;
    }
    String library_name = get_path().get_file().get_basename() + "/";
    if (library_name.is_empty()) {
        library_name = get_name() + "/";
    }
    TypedArray<StringName> animation_list = get_animation_list();

    result.matched_pose_index = best_pose_index;
    result.animation_match = library_name + UtilityFunctions::str(animation_list[db_anim_index[best_pose_index]]);
    result.time_match = db_time_index[best_pose_index];

    if (include_cost_results) {
        result.matched_frame_data = motion_data.slice(
            best_pose_index * p_query.size(),
            (best_pose_index + 1) * p_query.size());

        result.cost =
            _compute_feature_costs(
                best_pose_index,
                p_query,
                &result.feature_costs);
    }

    return result;
}

void MMAnimationLibrary::_bind_methods() {
    ClassDB::bind_method(D_METHOD("bake", "character"), &MMAnimationLibrary::bake);
    ClassDB::bind_method(D_METHOD("needs_baking"), &MMAnimationLibrary::needs_baking);
    ClassDB::bind_method(D_METHOD("find_pose_index", "animation", "time"), &MMAnimationLibrary::find_pose_index);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::ARRAY, features, PROPERTY_HINT_TYPE_STRING, UtilityFunctions::str(Variant::OBJECT) + '/' + UtilityFunctions::str(Variant::BASIS) + ":MMFeature");
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::FLOAT, sampling_rate);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::BOOL, include_cost_results);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::FLOAT, end_margin);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_FLOAT32_ARRAY, motion_data, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_INT32_ARRAY, db_anim_index, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_FLOAT32_ARRAY, db_time_index, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_FLOAT32_ARRAY, db_pose_offset, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::INT, schema_hash, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
    BINDER_PROPERTY_PARAMS(MMAnimationLibrary, Variant::PACKED_INT32_ARRAY, node_indices, PROPERTY_HINT_NONE, "", DEBUG_PROPERTY_STORAGE_FLAG);
}
