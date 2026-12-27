#ifndef MM_QUERY_H
#define MM_QUERY_H

#include "mm_bone_state.h"
#include "mm_query.h"
#include "mm_trajectory_point.h"

#include <functional>
#include <godot_cpp/classes/skeleton3d.hpp>
#include <godot_cpp/variant/string.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

using namespace godot;

struct MMQueryOutput {
    int matched_pose_index = -1;
    // The pose being played was kept: no other pose was better by the switch threshold.
    bool is_current_pose = false;
    String animation_match;
    float time_match;
    float cost;
    PackedFloat32Array matched_frame_data;
    Dictionary feature_costs;
};

// How a query treats the animation being played.
struct MMQueryOptions {
    // Name of the playing animation in the library (without the "library/" prefix); empty if none.
    String current_animation;
    double current_time = 0.0;
    // The playing pose is kept unless the best other pose costs at least this much less.
    float switch_threshold = 0.f;
    // Poses of the playing animation within this many seconds of current_time are not candidates:
    // jumping a little within the same clip is never better than continuing it, and searching them
    // lets the search keep restarting one clip, never finishing a step.
    double same_clip_window = 0.0;
};

class MMQueryInput : public RefCounted {
    GDCLASS(MMQueryInput, RefCounted);

public:
    // Add data required for the query here
    Vector3 target_velocity;
    float current_rotation;
    Vector3 controller_velocity;
    Transform3D controller_transform;
    Transform3D character_transform;
    std::vector<MMTrajectoryPoint> trajectory;
    std::vector<MMTrajectoryPoint> trajectory_history;
    SkeletonState skeleton_state;
    // Animations the search must not pick: name patterns with * and ? (see MMCharacter).
    PackedStringArray excluded_animations;
    std::function<void(const MMQueryOutput&)> on_query_result;

    bool is_valid() const {
        // Add validation logic here
        return !trajectory.empty();
    }

protected:
    static void _bind_methods() {
    }
};

#endif // MM_QUERY_H
