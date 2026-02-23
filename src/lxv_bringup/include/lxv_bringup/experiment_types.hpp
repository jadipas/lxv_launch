#pragma once

namespace pick_and_place
{
    enum class Phase
    {
        MOVE_TO_START,
        CLOSE_GRIPPER,
        LIFT,
        MOVE_INTERMEDIATE,
        MOVE_TO_END,
        OPEN_GRIPPER,
        DONE,
        ERROR
    };

    enum class GripForceLevel
    {
        LOW,
        NOMINAL,
        HIGH
    };

    enum class MotionProfile
    {
        GENTLE,
        MODERATE_ACCELERATION,
        LATERAL_JERK
    };

    enum class PerturbationMode
    {
        NONE,
        LATERAL_NUDGE
    };

    struct ExperimentSettings
    {
        GripForceLevel grip_force = GripForceLevel::NOMINAL;
        MotionProfile motion_profile = MotionProfile::MODERATE_ACCELERATION;
        PerturbationMode perturbation = PerturbationMode::NONE;
        double perturbation_force_newtons = 3.5;
        bool randomize_timing = false;
    };
}
