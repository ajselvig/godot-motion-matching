#include "mm_mix_synchronizer.h"

#include "math/transforms.h"
#include "mm_character.h"

void MMMixSynchronizer::sync(MMCharacter* p_controller, Node3D* p_character, float p_delta_time) {

    Vector3 position_delta = p_character->get_global_position() - p_controller->get_global_position();
    Vector3 rotation_delta = p_character->get_global_rotation() - p_controller->get_global_rotation();

    Vector3 controller_position = p_controller->get_global_position() + position_delta * root_motion_amount;

    Vector3 character_position = p_character->get_global_position() - position_delta * (1.0 - root_motion_amount);
    Vector3 character_rotation = p_character->get_global_rotation() - rotation_delta * (1.0 - root_motion_amount);

    controller_position.y = p_controller->get_global_position().y;
    character_position.y = p_controller->get_global_position().y;

    p_controller->set_global_position(controller_position);
    p_character->set_global_position(character_position);

    // p_character->set_global_rotation(character_rotation);

    _correct_rotation(p_controller, p_character, p_delta_time);
}

void MMMixSynchronizer::_correct_rotation(MMCharacter* p_controller, Node3D* p_character, float p_delta_time) const {
    if (rotation_correction_halflife <= 0.f || p_delta_time <= 0.f) {
        return;
    }
    // The controller faces its direction of travel (or strafe_facing) and keeps its facing when
    // standing still, so only correct while moving or strafing.
    const Vector3 up = p_controller->get_up_direction();
    const Vector3 velocity = p_controller->get_velocity();
    const bool is_moving = (velocity - velocity.dot(up) * up).length() > 0.5f;
    if (!is_moving && !p_controller->get_is_strafing()) {
        return;
    }

    const float current = p_character->get_global_rotation().y;
    const float target = p_controller->get_global_rotation().y;
    const float error = UtilityFunctions::wrapf(target - current, -Math_PI, Math_PI);
    if (Math::abs(error) > Math::deg_to_rad(rotation_correction_max_angle)) {
        return;
    }
    const float max_step = Math::deg_to_rad(rotation_correction_max_speed) * p_delta_time;
    const float step = CLAMP(
        UtilityFunctions::wrapf(damp_angle(current, target, rotation_correction_halflife, p_delta_time) - current, -Math_PI, Math_PI),
        -max_step,
        max_step);
    // Through the local quaternion, like root motion: global_rotate() every frame lets the basis
    // drift away from orthonormal, after which converting it to a quaternion fails.
    const Node3D* parent = Object::cast_to<Node3D>(p_character->get_parent());
    const Basis parent_basis = parent ? parent->get_global_basis().orthonormalized() : Basis();
    const Vector3 local_up = parent_basis.xform_inv(Vector3(0.f, 1.f, 0.f)).normalized();
    p_character->set_quaternion((Quaternion(local_up, step) * p_character->get_quaternion()).normalized());
}

void MMMixSynchronizer::_bind_methods() {
    BINDER_PROPERTY_PARAMS(MMMixSynchronizer, Variant::FLOAT, root_motion_amount, PROPERTY_HINT_RANGE, "0.0,1.0,0.01");
    BINDER_PROPERTY_PARAMS(MMMixSynchronizer, Variant::FLOAT, rotation_correction_halflife, PROPERTY_HINT_RANGE, "0.0,1.0,0.01,or_greater");
    BINDER_PROPERTY_PARAMS(MMMixSynchronizer, Variant::FLOAT, rotation_correction_max_speed, PROPERTY_HINT_RANGE, "0.0,360.0,1.0,or_greater,suffix:°/s");
    BINDER_PROPERTY_PARAMS(MMMixSynchronizer, Variant::FLOAT, rotation_correction_max_angle, PROPERTY_HINT_RANGE, "0.0,180.0,1.0,suffix:°");
}
