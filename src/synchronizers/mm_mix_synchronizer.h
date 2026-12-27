#pragma once

#include "common.h"
#include "synchronizers/mm_synchronizer.h"

class MMMixSynchronizer : public MMSynchronizer {
    GDCLASS(MMMixSynchronizer, MMSynchronizer)

public:
    virtual void sync(MMCharacter* p_controller, Node3D* p_character, float p_delta_time) override;

    GETSET(float, root_motion_amount, 1.0f)
    // Turns the character towards the controller's facing (direction of travel, or
    // strafe_facing; while steering, MMCharacter::get_correction_facing()), closing half the gap every rotation_correction_halflife seconds. Root
    // motion alone can leave a small heading error that no animation in the database corrects.
    // Only while moving: standing turns are left to the animations. 0 disables it.
    GETSET(float, rotation_correction_halflife, 0.0f)
    // Fastest correction, in degrees per second. Above roughly half the animations' own turn
    // rate the correction shows as sliding.
    GETSET(float, rotation_correction_max_speed, 90.0f)
    // Errors larger than this (degrees) are left to the animations: correcting them would fight
    // turn and pivot clips, which can turn the other way round.
    GETSET(float, rotation_correction_max_angle, 60.0f)

protected:
    static void _bind_methods();

private:
    void _correct_rotation(MMCharacter* p_controller, Node3D* p_character, float p_delta_time) const;
};