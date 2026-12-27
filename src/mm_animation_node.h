#ifndef MM_ANIMATION_NODE_H
#define MM_ANIMATION_NODE_H

#include "common.h"
#include "mm_animation_library.h"

#include <godot_cpp/classes/animation_node_extension.hpp>

#include <queue>

class MMAnimationNode : public AnimationNodeExtension {
    GDCLASS(MMAnimationNode, AnimationNodeExtension);

public:
    GETSET(StringName, library);
    GETSET(real_t, query_frequency, 2.0f)
    GETSET(real_t, transition_halflife, 0.1f)
    GETSET(float, velocity_change_threshold, 50.0f)
    GETSET(float, facing_change_threshold, 0.5f)
    // How much cheaper (in query cost) another pose must be before the node leaves the clip it is
    // playing. 0 always jumps to the best pose.
    GETSET(float, switch_cost_threshold, 0.0f)
    // Seconds around the playing clip's time whose poses are not candidates (see MMQueryOptions).
    GETSET(float, same_clip_window, 0.0f)

    bool blending_enabled{true};
    bool get_blending_enabled() const;

    void set_blending_enabled(bool value);

    virtual PackedFloat32Array _process_animation_node(const PackedFloat64Array& p_playback_info, bool p_test_only);
    virtual Array _get_parameter_list() const override;
    virtual Variant _get_parameter_default_value(const StringName& p_parameter) const override;
    virtual bool _is_parameter_read_only(const StringName& p_parameter) const override;
    virtual String _get_caption() const override;
    virtual bool _has_filter() const override;

protected:
    void _validate_property(PropertyInfo& p_property) const;
    static void _bind_methods();

private:
    static Dictionary _output_to_dict(const MMQueryOutput& output);
    bool _should_force_query(const MMQueryInput* p_input, double p_delta_time) const;
    struct AnimationInfo {
        StringName name;
        double length = -1;
        bool loop = false; // LOOP_LINEAR clip: time wraps instead of ending
        double time = 0.0;
        double delta = 0.0;
        bool seeked = false;
        bool is_external_seeking = false;
        real_t weight = 0.0;
        real_t blend_spring_speed = 0.0;
        // Time past the loop end that a looping clip deferred to the next frame (see
        // _process_animation_node()).
        double loop_carry = 0.0;
    };

    std::deque<AnimationInfo> _prev_animation_queue;
    AnimationInfo _current_animation_info;

    void _start_transition(const StringName p_animation, float p_time);
    // Wraps looping clips; clamps the others to their length.
    static void _wrap_time(AnimationInfo& p_info);
    // Distance between two times of a clip, the short way round for looping clips.
    static double _time_distance(const AnimationInfo& p_info, double p_a, double p_b);
    PackedFloat32Array _update_current_animation(bool p_test_only);
    // blend_animation() for p_info, keeping a looping clip's previous time at or after its start.
    // Extension nodes can't give the mixer a clip's start/end (they stay 0), and the mixer's own
    // root motion loop wrap then computes fposmod(x, 0) = NaN.
    void _blend_info(const AnimationInfo& p_info, real_t p_weight);

    MMQueryOutput _last_query_output;
    float _time_since_last_query{0.f};

    Vector3 _prev_requested_velocity;
    float _prev_facing;
};

#endif // MM_ANIMATION_NODE_H
