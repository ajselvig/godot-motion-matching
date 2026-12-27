#pragma once

#include "algo/kd_tree.h"
#include "common.h"
#include "features/mm_feature.h"
#include "mm_query.h"

#include <godot_cpp/classes/animation_library.hpp>
#include <godot_cpp/classes/editor_node3d_gizmo.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/object.hpp>
#include <godot_cpp/classes/ref.hpp>
#include <godot_cpp/classes/skeleton3d.hpp>
#include <godot_cpp/variant/typed_array.hpp>

#include <memory>

class MMFeature;
class MMCharacter;

class MMAnimationLibrary : public AnimationLibrary {
    GDCLASS(MMAnimationLibrary, AnimationLibrary)

public:
    void bake_data(const MMCharacter* p_character, const AnimationMixer* p_player, const Skeleton3D* p_skeleton);
    // Script-facing bake: same as the editor's Bake button, using the character's skeleton and
    // AnimationTree. Does not save the library.
    void bake(MMCharacter* p_character);
    // Finds the best pose for the query, skipping p_query_input.excluded_animations. With a current
    // animation in p_options, its pose is kept (is_current_pose) unless another pose is cheaper by
    // the switch threshold. animation_match is empty if every pose is excluded and there is no
    // current pose to keep.
    MMQueryOutput query(const MMQueryInput& p_query_input, const MMQueryOptions& p_options = MMQueryOptions());
    // Index of the baked pose nearest p_time in p_animation (a name in this library, without the
    // "library/" prefix), or -1 if the animation isn't baked or p_time is past its baked poses.
    int32_t find_pose_index(const String& p_animation, double p_time) const;
    int64_t get_dim_count() const;
    // Length of the part of p_animation that goes into the database (see end_margin).
    double get_baked_length(const Ref<Animation>& p_animation) const;
    int64_t get_animation_pose_count(String p_animation_name) const;

    void display_data(const Ref<EditorNode3DGizmo>& p_gizmo, const Transform3D& p_transform, String p_animation_name, int32_t p_pose_index) const;

    int64_t compute_features_hash() const;

    bool needs_baking() const;

    GETSET(TypedArray<MMFeature>, features)
    GETSET(float, sampling_rate, 1.f)
    GETSET(bool, include_cost_results, false);
    // Seconds at the end of non-looping clips that are not added to the database. Those poses
    // have (almost) no future, and matching them leaves the character holding a clip's last
    // frame while it keeps moving.
    GETSET(float, end_margin, 0.f);

    // Database data
    GETSET(PackedFloat32Array, motion_data)
    GETSET(PackedInt32Array, db_anim_index)
    GETSET(PackedFloat32Array, db_time_index)
    GETSET(PackedInt32Array, db_pose_offset)
    GETSET(int64_t, schema_hash)

    // KD Tree data
    GETSET(PackedInt32Array, node_indices);

protected:
    static void _bind_methods();

private:
    void _normalize_data(PackedFloat32Array& p_data, size_t p_dim_count) const;
    float _compute_feature_costs(int p_pose_index, const PackedFloat32Array& p_query, Dictionary* p_feature_costs) const;

    MMQueryOutput _search_naive(const PackedFloat32Array& p_query) const;
    MMQueryOutput _search_kd_tree(const PackedFloat32Array& p_query, const std::vector<uint8_t>* p_excluded = nullptr);
    // Per-pose mask (1 = excluded) for animation name patterns, cached for the last pattern list.
    const std::vector<uint8_t>& _get_exclusion_mask(const PackedStringArray& p_patterns);

    std::unique_ptr<KDTree> _kd_tree;
    PackedStringArray _mask_patterns;
    std::vector<uint8_t> _mask;
};
