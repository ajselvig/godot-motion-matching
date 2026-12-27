#pragma once

#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

using namespace godot;

inline float global_to_local_facing_angle(float local_facing_angle, const Transform3D& transform) {

    const Vector3 global_dir(UtilityFunctions::cos(local_facing_angle), 0.f, UtilityFunctions::sin(local_facing_angle));

    const Vector3 local_dir = transform.get_basis().get_rotation_quaternion().xform(global_dir);

    return UtilityFunctions::atan2(local_dir.z, local_dir.x);
}

// Moves the yaw angle p_from towards p_to the short way round, closing half of the gap every
// p_halflife seconds. A halflife of 0 or less snaps straight to p_to. Result is in [-PI, PI].
inline float damp_angle(float p_from, float p_to, float p_halflife, float p_delta_time) {
    if (p_halflife <= 0.f) {
        return UtilityFunctions::wrapf(p_to, -Math_PI, Math_PI);
    }
    const float diff = UtilityFunctions::wrapf(p_to - p_from, -Math_PI, Math_PI);
    const float alpha = 1.f - UtilityFunctions::exp(-0.69314718056f * p_delta_time / p_halflife);
    return UtilityFunctions::wrapf(p_from + diff * alpha, -Math_PI, Math_PI);
}
