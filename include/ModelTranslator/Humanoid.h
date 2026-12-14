#pragma once

#include "ModelTranslator/ModelTranslator.h"

/**
 * Humanoid locomotion task for MPC: walk forwards at a target speed.
 *
 * Model: DeepMind Control / MJPC humanoid (21 torque actuators, with ankles).
 * Residuals are a port of the MJPC humanoid "walk" task (mjpc/tasks/humanoid/walk/walk.cc). MJPC reads its
 * quantities from MuJoCo sensors computed by mj_forward; here ComputeSensors() recomputes the same quantities
 * directly from mjData, so they are correct after the state is perturbed for finite differencing.
 *
 * Residual order (MJPC order first, then two optional extras):
 *   height(1), pelvis_feet(1), balance(2), upright(10), posture(21), walk(1), move_feet(2), control(21),
 *   heading(1), gait(2)
 */
class Humanoid: public ModelTranslator {
public:
    Humanoid();

    bool TaskComplete(mjData *d, double &dist) override;
    void Residuals(mjData *d, MatrixXd &residuals) override;
    void ReturnRandomStartState() override;
    void ReturnRandomGoalState() override;

    // Equivalent of the MJPC humanoid walk sensors (see task.xml there). Body "positions" / "velocities" use the
    // body inertial frame (MuJoCo objtype="body"), axes use the body frame (objtype="xbody"), as in MJPC.
    struct Sensors {
        double torso_position[3];
        double pelvis_position[3];
        double foot_right[3];
        double foot_left[3];
        double torso_subcom[3];
        double torso_subcomvel[3];
        double waist_lower_subcomvel[3];
        double torso_up[3], pelvis_up[3], foot_right_up[3], foot_left_up[3];
        double torso_forward[3], pelvis_forward[3], foot_right_forward[3], foot_left_forward[3];
        double torso_velocity[3];
        double foot_right_velocity[3];
        double foot_left_velocity[3];
    };

    // Runs the kinematics / com / velocity stages needed (skipping any whose inputs are unchanged since the
    // last call on this mjData, which is most finite-difference perturbations) and fills the sensors.
    void ComputeSensors(mjData *d, Sensors &s);

private:
    int torso_id = -1;
    int pelvis_id = -1;
    int waist_lower_id = -1;
    int foot_right_id = -1;
    int foot_left_id = -1;

    // Nominal forward speed and torso height from the yaml, randomised around for each task
    double nominal_speed = 0.5;
    double nominal_height = 1.24;

    // Optional gait schedule (extra, not in MJPC): alternating foot lift targets, as a function of time
    static constexpr double kGaitCadence = 1.5;     // strides per second
    static constexpr double kGaitAmplitude = 0.08;  // foot lift height (m)
    static constexpr double kFootGroundHeight = 0.027;  // foot body height when standing flat

    // Residual indices of the targets that change per task
    static constexpr int kHeightResidual = 0;
    static constexpr int kWalkResidual = 35;
};
