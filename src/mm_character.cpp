#include "mm_character.h"

#include "math/spring.hpp"
#include "math/transforms.h"
#include "mm_animation_library.h"
#include "mm_animation_node.h"

#include <godot_cpp/classes/animation_root_node.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/input.hpp>
#include <godot_cpp/classes/input_event_mouse_motion.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_test_motion_parameters3d.hpp>
#include <godot_cpp/classes/physics_test_motion_result3d.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/shape3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/property_info.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <cstdint>

MMCharacter::MMCharacter()
    : CharacterBody3D() {
}

MMCharacter::~MMCharacter() {
}

void MMCharacter::_update_character(float delta_t) {
    Vector3 new_velocity = _update_trajectory(delta_t);
    set_velocity(new_velocity);

    // Face the direction of travel (or strafe_facing). Standing still keeps the current facing:
    // the direction of a zero velocity is meaningless.
    // A fresh basis rather than set_rotation(), which keeps the scale read back from the previous
    // basis and lets rounding error build up.
    set_basis(Basis(Vector3(0.0f, 1.0f, 0.0f), _get_desired_facing(new_velocity, get_rotation().y)));
    move_and_slide();
    _update_steering();
}

bool MMCharacter::_get_target_facing(float& r_facing) const {
    if (is_strafing) {
        r_facing = strafe_facing;
        return true;
    }
    const Vector3 up = get_up_direction();
    const Vector3 ground_target = target_velocity - target_velocity.dot(up) * up;
    if (ground_target.length() < MOVING_SPEED_THRESHOLD) {
        return false;
    }
    r_facing = Math::atan2(ground_target.x, ground_target.z);
    return true;
}

void MMCharacter::_update_steering() {
    _is_steering = false;
    if (steering_angle <= 0.f) {
        return;
    }
    // Only while moving and asked to keep moving: starts, stops and turns on the spot are left
    // to the animations.
    const Vector3 up = get_up_direction();
    const Vector3 velocity = get_velocity();
    const Vector3 ground_target = target_velocity - target_velocity.dot(up) * up;
    if ((velocity - velocity.dot(up) * up).length() < MOVING_SPEED_THRESHOLD ||
        ground_target.length() < MOVING_SPEED_THRESHOLD) {
        return;
    }
    float target_facing;
    if (!_get_target_facing(target_facing)) {
        return;
    }
    const float turn = UtilityFunctions::wrapf(target_facing - _get_character_facing(), -Math_PI, Math_PI);
    if (Math::abs(turn) > Math::deg_to_rad(steering_angle)) {
        return;
    }
    _is_steering = true;
    _steering_turn = turn;
}

float MMCharacter::get_correction_facing() const {
    float facing;
    if (_is_steering && _get_target_facing(facing)) {
        return facing;
    }
    return get_global_rotation().y;
}

Vector3 MMCharacter::_update_trajectory(float delta_t) {
    Vector3 current_velocity = get_velocity();
    Vector3 current_up_direction = get("up_direction");

    // Update the velocity.
    const Vector3 up_velocity = current_velocity.dot(current_up_direction) * current_up_direction;
    Vector3 ground_velocity = current_velocity - up_velocity;
    Array result = Spring::simple_spring_damper_exact(
        ground_velocity,
        _spring_acceleration,
        target_velocity,
        halflife,
        delta_t);
    Vector3 new_velocity = (Vector3)result[0] + up_velocity;
    _spring_acceleration = result[1];

    if (!is_on_floor()) {
        new_velocity += get_gravity() * delta_t;
    }

    _generate_trajectory(delta_t);

    _update_history(delta_t);

    return new_velocity;
}

MMTrajectoryPoint MMCharacter::_get_current_trajectory_point() const {
    MMTrajectoryPoint point;
    point.position = get_global_position();
    point.velocity = get_velocity();
    point.collision_state.on_floor = is_on_floor();
    point.collision_state.against_wall = is_on_wall();
    point.collision_state.floor_normal = get_floor_normal();
    point.collision_state.wall_normal = get_wall_normal();

    // The actual facing: animations are baked with their root bone's real facing, so both the
    // history and the start of the predicted trajectory must describe where the character faces,
    // not where the controller wants it to face.
    point.facing_angle = _get_character_facing();
    return point;
}

float MMCharacter::_get_character_facing() const {
    if (skeleton) {
        return skeleton->get_global_rotation().y;
    }
    return get_global_rotation().y;
}

float MMCharacter::_get_desired_facing(const Vector3& p_velocity, float p_current) const {
    if (is_strafing) {
        return strafe_facing;
    }
    const Vector3 up = get_up_direction();
    const Vector3 ground_velocity = p_velocity - p_velocity.dot(up) * up;
    if (ground_velocity.length() < MOVING_SPEED_THRESHOLD) {
        return p_current;
    }
    return Math::atan2(ground_velocity.x, ground_velocity.z);
}

void MMCharacter::_generate_trajectory(float delta_time) {
    _predict_trajectory(_trajectory, 0.f, 0.f);
}

void MMCharacter::_predict_trajectory(std::vector<MMTrajectoryPoint>& r_trajectory, float p_velocity_turn, float p_target_turn) {
    const float delta_t = trajectory_delta_time;
    r_trajectory.resize(trajectory_point_count + 1);

    MMTrajectoryPoint point = _get_current_trajectory_point();
    const Vector3 up = get_up_direction();
    point.velocity = point.velocity.rotated(up, p_velocity_turn);
    const Vector3 target = p_target_turn == 0.f ? target_velocity : target_velocity.rotated(up, p_target_turn);

    Vector3 spring_acceleration = _spring_acceleration;
    if (p_velocity_turn != 0.f) {
        // Keep speeding up or slowing down, but not the turning the acceleration also carries.
        const Vector3 ground_velocity = point.velocity - point.velocity.dot(up) * up;
        const Vector3 direction = ground_velocity.length() > CMP_EPSILON ? ground_velocity.normalized() : Vector3();
        spring_acceleration = direction * spring_acceleration.rotated(up, p_velocity_turn).dot(direction);
    }
    // Predicted facing turns from the current facing towards the travel direction over
    // facing_halflife, like a character turning, instead of jumping there at the first point.
    float facing = point.facing_angle;

    // The first point represents the player's current position, and is not considered part
    // of the trajectory for motion matching
    for (size_t i = 0; i < trajectory_point_count + 1; i++) {
        r_trajectory[i] = point;

        Vector3 current_up_direction = get("up_direction");

        // Update velocity
        const Vector3 up_velocity = point.velocity.dot(current_up_direction) * current_up_direction;
        Vector3 ground_velocity = point.velocity - up_velocity;
        Array result = Spring::simple_spring_damper_exact(ground_velocity, spring_acceleration, target, halflife, delta_t);
        point.velocity = (Vector3)result[0] + up_velocity;
        spring_acceleration = result[1];

        // Update facing
        const float desired_facing = is_strafing ? strafe_facing + p_target_turn : _get_desired_facing(point.velocity, facing);
        facing = damp_angle(facing, desired_facing, facing_halflife, delta_t);
        point.facing_angle = facing;

        if (check_environment) {
            // Update point with environment
            _move_with_collisions(point, delta_t);
            _fall_to_floor(point, delta_t);
        } else {
            point.position += point.velocity * delta_t;
        }
    }
}

void MMCharacter::_update_history(double delta_t) {
    if (!_history_buffer.is_empty()) {
        float time_in_past = 0.f;
        uint32_t current_index = 0;
        const Vector3 up = get_up_direction();
        for (int i = _history_buffer.size() - 1; i >= 0; --i) {
            if (time_in_past >= history_delta_time) {
                // Back from the buffer's frame without rotation correction (see
                // _push_history_point()), around the newest point in the buffer.
                MMTrajectoryPoint point = _history_buffer[i];
                point.position = _last_history_position + (point.position - _uncorrected_position).rotated(up, _correction_yaw);
                point.velocity = point.velocity.rotated(up, _correction_yaw);
                point.facing_angle += _correction_yaw;
                _trajectory_history[current_index] = point;
                time_in_past = 0.f;
                current_index++;
            }

            if (current_index >= history_point_count) {
                break;
            }

            time_in_past += delta_t;
        }
    }

    _push_history_point();
}

void MMCharacter::_push_history_point() {
    // The history is kept without the synchronizer's rotation correction (or steering): it
    // describes the motion the animations played, as the history baked from them does. Each
    // frame's movement is turned back by the correction applied so far, so a character steered
    // along a curve while it plays a straight clip remembers a straight path.
    MMTrajectoryPoint point = _get_current_trajectory_point();
    const Vector3 up = get_up_direction();
    _uncorrected_position += (point.position - _last_history_position).rotated(up, -_correction_yaw);
    _last_history_position = point.position;
    point.position = _uncorrected_position;
    point.velocity = point.velocity.rotated(up, -_correction_yaw);
    point.facing_angle -= _correction_yaw;
    _history_buffer.push(point);
}

void MMCharacter::_move_with_collisions(MMTrajectoryPoint& point, float delta_t) {
    const Vector3 motion = point.velocity * delta_t;

    Ref<PhysicsTestMotionParameters3D> params;
    params.instantiate();
    Vector3 current_up_direction = get("up_direction");
    params->set_from(point.get_transform(current_up_direction));
    params->set_motion(motion);
    params->set_max_collisions(6);
    params->set_recovery_as_collision_enabled(false);

    Ref<PhysicsTestMotionResult3D> collision_result;
    collision_result.instantiate();

    bool is_colliding = PhysicsServer3D::get_singleton()->body_test_motion(
        get_rid(),
        params,
        collision_result);

    if (!is_colliding) {
        // We move in the direction of motion as usual
        point.position += motion;

        // We reset the collision state
        point.collision_state.reset();
        return;
    }

    _fill_collision_state(collision_result, point.collision_state);

    // Update final position
    Vector3 result_velocity = point.velocity;
    point.position += collision_result->get_travel();

    if (point.collision_state.against_wall) {

        result_velocity = result_velocity.slide(point.collision_state.wall_normal);
        // Slide must be horizontal, no climbing walls!
        // Note: This would be a good place to add a climbing feature
        result_velocity.y = 0.0;
    }

    if (point.collision_state.on_floor) {
        result_velocity = result_velocity.slide(point.collision_state.floor_normal);
    }

    point.velocity = result_velocity;
    // Move the remaining part of motion
    point.position += point.velocity * delta_t * (1.0 - collision_result->get_collision_safe_fraction());
}

void MMCharacter::_fill_collision_state(const Ref<PhysicsTestMotionResult3D> collision_result, MMCollisionState& state) {
    real_t wall_depth = -1.0;
    real_t floor_depth = -1.0;

    state.on_floor = false;
    for (int i = collision_result->get_collision_count() - 1; i >= 0; i--) {
        Vector3 current_up_direction = get("up_direction");
        real_t floor_angle = Math::acos(collision_result->get_collision_normal(i).dot(current_up_direction));
        if (floor_angle <= get_floor_max_angle() && collision_result->get_collision_depth(i) > floor_depth) {
            state.on_floor = true;
            state.floor_normal = collision_result->get_collision_normal(i);
            state.floor_position = collision_result->get_collision_point(i);
            floor_depth = collision_result->get_collision_depth(i);
            continue;
        }

        state.against_wall = true;
        if (collision_result->get_collision_depth(i) > wall_depth) {
            state.against_wall = true;
            state.wall_normal = collision_result->get_collision_normal(i);
            wall_depth = collision_result->get_collision_depth(i);
        }
    }
}

void MMCharacter::_fall_to_floor(MMTrajectoryPoint& point, float delta_t) {
    const Vector3 motion = get_gravity() * delta_t * delta_t;
    Ref<PhysicsTestMotionParameters3D> params;
    params.instantiate();
    Vector3 current_up_direction = get("up_direction");
    params->set_from(point.get_transform(current_up_direction));
    params->set_motion(motion);

    Ref<PhysicsTestMotionResult3D> collision_result;
    collision_result.instantiate();

    if (PhysicsServer3D::get_singleton()->body_test_motion(
            get_rid(),
            params,
            collision_result)) {
        point.position += collision_result->get_travel();
        point.velocity.y = 0.0;
        point.collision_state.on_floor = true;
        point.collision_state.floor_normal = collision_result->get_collision_normal();
    } else {
        point.position += motion;
        point.velocity += get_gravity() * delta_t;
        point.collision_state.on_floor = false;
    }
}

void MMCharacter::_fill_query_input(MMQueryInput& input) {
    input.controller_velocity = get_velocity();
    if (_is_steering) {
        // The motion carried on straight ahead: the velocity and the target turned so that the
        // target points where the character faces (see steering_angle).
        const float velocity_turn = UtilityFunctions::wrapf(
            _get_character_facing() - _get_desired_facing(get_velocity(), get_global_rotation().y), -Math_PI, Math_PI);
        _predict_trajectory(_steered_trajectory, is_strafing ? -_steering_turn : velocity_turn, -_steering_turn);
        input.trajectory = _steered_trajectory;
    } else {
        input.trajectory = get_trajectory();
    }
    input.trajectory_history = get_trajectory_history();
    input.controller_transform = get_global_transform();
    input.character_transform = skeleton->get_global_transform();
    input.skeleton_state = _skeleton_state;
    input.excluded_animations = excluded_animations;
    input.on_query_result = std::bind(&MMCharacter::_on_query_result, this, std::placeholders::_1);
}

void MMCharacter::_update_query() {
    // Fill query_input with data from the controller
    if (animation_tree) {
        Ref<MMQueryInput> query_input;
        query_input.instantiate();
        _fill_query_input(**query_input);
        for (const StringName& param : _mm_input_params) {
            animation_tree->set(param, query_input);
        }
    }
}

void MMCharacter::_apply_root_motion() {
    // Rebuild the basis from a normalized rotation and the scale the skeleton started with.
    // set_quaternion() keeps whatever scale the basis has drifted to, and the blended root motion
    // rotation isn't exactly unit length: over a few minutes the basis stops being a rotation and
    // every conversion of it to a quaternion fails.
    const Quaternion rotation = (skeleton->get_quaternion() * animation_tree->get_root_motion_rotation()).normalized();
    skeleton->set_basis(Basis(rotation, _skeleton_scale));

    Vector3 movement_delta;
    if (animation_tree->is_root_motion_local()) {
        // Already relative to the root bone's facing, clip by clip, before blending.
        movement_delta = rotation.xform(animation_tree->get_root_motion_position());
    } else {
        // World-space deltas of every blended clip, made relative to their blended root rotation.
        // Clips whose roots face different ways cancel each other out during a cross-fade (a turn
        // or pivot clip blending with a straight one), so root_motion_local is recommended.
        movement_delta = (animation_tree->get_root_motion_rotation_accumulator().inverse() *
                          rotation)
                             .xform(animation_tree->get_root_motion_position());
    }

    skeleton->set_global_position(skeleton->get_global_position() + movement_delta);
}

void MMCharacter::_update_synchronizer(double delta_t) {
    if (synchronizer.is_null()) {
        return;
    }

    const float facing_before = _get_character_facing();
    synchronizer->sync(this, skeleton, delta_t);
    // Rotation that didn't come from the animations; the history leaves it out.
    _correction_yaw = UtilityFunctions::wrapf(
        _correction_yaw + UtilityFunctions::wrapf(_get_character_facing() - facing_before, -Math_PI, Math_PI), -Math_PI, Math_PI);
}

void MMCharacter::_fill_current_skeleton_state(SkeletonState& p_state) const {
    for (int b = 0; b < skeleton->get_bone_count(); ++b) {
        Transform3D bone_pose = skeleton->get_bone_global_pose(b);
        p_state[b].pos = bone_pose.origin;
        p_state[b].vel = Vector3();
        p_state[b].rot = bone_pose.basis.get_rotation_quaternion();
        p_state[b].ang_vel = Vector3();
        p_state[b].scl = bone_pose.basis.get_scale();
        p_state[b].scl_vel = Vector3();
    }
}

void MMCharacter::_reset_skeleton_state() {
    _fill_current_skeleton_state(_skeleton_state);
    _skeleton_state.reset_velocities();
}

void MMCharacter::_update_skeleton_state(double delta_t) {
    SkeletonState current_state(skeleton);
    _fill_current_skeleton_state(current_state);

    for (int b = 0; b < skeleton->get_bone_count(); ++b) {
        BoneState& state = _skeleton_state[b];
        const BoneState& current = current_state[b];

        state.vel = (current.pos - state.pos) / delta_t;
        state.ang_vel = Spring::quat_differentiate_angular_velocity(current.rot, state.rot, delta_t);
        state.scl_vel = (current.scl - state.scl) / delta_t;

        state.pos = current.pos;
        state.rot = current.rot;
        state.scl = current.scl;
    }
}

void MMCharacter::_on_query_result(const MMQueryOutput& output) {
    if (emit_result_signal) {
        emit_signal("on_query_result", _output_to_dict(output));
    }
}

Dictionary MMCharacter::_output_to_dict(const MMQueryOutput& output) {
    Dictionary result;

    result.get_or_add("animation", output.animation_match);
    result.get_or_add("time", output.time_match);
    result.get_or_add("frame_data", output.matched_frame_data);
    result.merge(output.feature_costs);
    result.get_or_add("total_cost", output.cost);

    return result;
}

AnimationMixer* MMCharacter::get_animation_mixer() const {
    return animation_tree;
}

void MMCharacter::_bind_methods() {
    ClassDB::bind_method(D_METHOD("get_trajectory"), &MMCharacter::get_trajectory_typed_array);
    ClassDB::bind_method(D_METHOD("get_trajectory_history"), &MMCharacter::get_trajectory_history_typed_array);
    ClassDB::bind_method(D_METHOD("get_skeleton_state"), &MMCharacter::get_skeleton_state);

    ADD_SIGNAL(MethodInfo("on_query_result", PropertyInfo(Variant::DICTIONARY, "data")));

    ADD_GROUP("Motion Matching", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, skeleton, PROPERTY_HINT_NODE_TYPE, "Skeleton3D");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, animation_tree, PROPERTY_HINT_NODE_TYPE, "AnimationTree");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::OBJECT, synchronizer, PROPERTY_HINT_RESOURCE_TYPE, "MMSynchronizer");

    ADD_GROUP("Movement", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, halflife, PROPERTY_HINT_RANGE, "0.0,1.0,0.01,or_greater");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, facing_halflife, PROPERTY_HINT_RANGE, "0.0,1.0,0.01,or_greater");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, is_strafing);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, strafe_facing, PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::VECTOR3, target_velocity, PROPERTY_HINT_NONE, "", PROPERTY_USAGE_STORAGE);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::PACKED_STRING_ARRAY, excluded_animations);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, steering_angle, PROPERTY_HINT_RANGE, "0.0,90.0,1.0,suffix:°");
    ClassDB::bind_method(D_METHOD("is_steering"), &MMCharacter::is_steering);

    ADD_GROUP("Trajectory", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, check_environment);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::INT, trajectory_point_count);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, trajectory_delta_time);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::INT, history_point_count);
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::FLOAT, history_delta_time);

    ADD_GROUP("Debug", "");
    BINDER_PROPERTY_PARAMS(MMCharacter, Variant::BOOL, emit_result_signal);
}

void MMCharacter::_notification(int p_what) {
    switch (p_what) {
    case NOTIFICATION_PHYSICS_PROCESS: {
        if (Engine::get_singleton()->is_editor_hint()) {
            return;
        }
        double delta = get_physics_process_delta_time();

        _update_character(delta);

        if (!skeleton) {
            return;
        }

        _update_skeleton_state(delta);

        _update_query();

        _apply_root_motion();

        _update_synchronizer(delta);
    } break;
    case NOTIFICATION_READY: {
        set_physics_process(true);

        if (Engine::get_singleton()->is_editor_hint()) {
            return;
        }

        _last_history_position = get_global_position();
        _uncorrected_position = _last_history_position;
        _correction_yaw = 0.f;
        while (!_history_buffer.is_full()) {
            _push_history_point();
        }

        _trajectory.resize(trajectory_point_count + 1);
        _trajectory_history.resize(history_point_count);

        if (animation_tree) {
            animation_tree->set_callback_mode_process(AnimationMixer::ANIMATION_CALLBACK_MODE_PROCESS_PHYSICS);

            TypedArray<Dictionary> properties = animation_tree->get_property_list();
            for (int property_idx = 0; property_idx < properties.size(); ++property_idx) {
                const Dictionary& prop = properties[property_idx];
                const bool is_mm_input = prop["hint_string"] == "MMQueryInput";
                if (is_mm_input) {
                    _mm_input_params.push_back(prop["name"]);
                }
            }
        }

        if (skeleton && animation_tree) {
            StringName root_node_path = animation_tree->get_root_motion_track().get_concatenated_subnames();
            _root_bone_idx = skeleton->find_bone(root_node_path);

            skeleton->set_as_top_level(true);
            skeleton->reset_bone_poses();
            _skeleton_scale = skeleton->get_scale();

            _skeleton_state = SkeletonState(skeleton);
            _reset_skeleton_state();
        }

    } break;
    }
}
