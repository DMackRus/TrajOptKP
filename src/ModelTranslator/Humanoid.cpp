#include "ModelTranslator/Humanoid.h"
#include <cstring>

namespace {
// Per-thread cache of what was last computed in Residuals. Finite differencing the residuals perturbs one
// control or one velocity at a time, so most calls see unchanged qpos (and often unchanged qvel): recomputing
// kinematics / com quantities for those is wasted work. The cache is only trusted if the derived quantities
// still held in mjData are the ones written last time (guards against mjData being overwritten by a copy).
struct ResidualKinematicsCache {
    const mjData *d = nullptr;
    std::vector<double> qpos, qvel;
    double torso_xpos[3] = {0, 0, 0};
    double torso_subtree_linvel[3] = {0, 0, 0};
};
thread_local ResidualKinematicsCache residual_cache;
}


Humanoid::Humanoid(){
    std::string yamlFilePath = "/TaskConfigs/locomotion/humanoid.yaml";
    InitModelTranslator(yamlFilePath);

    const mjModel *m = MuJoCo_helper->model;
    torso_id       = mj_name2id(m, mjOBJ_BODY, "torso");
    pelvis_id      = mj_name2id(m, mjOBJ_BODY, "pelvis");
    waist_lower_id = mj_name2id(m, mjOBJ_BODY, "waist_lower");
    foot_right_id  = mj_name2id(m, mjOBJ_BODY, "foot_right");
    foot_left_id   = mj_name2id(m, mjOBJ_BODY, "foot_left");

    nominal_height = residual_list[kHeightResidual].target[0];
    nominal_speed = residual_list[kWalkResidual].target[0];

    if(torso_id == -1 || pelvis_id == -1 || waist_lower_id == -1 || foot_right_id == -1 || foot_left_id == -1){
        std::cerr << "Humanoid: model is missing one of the bodies torso, pelvis, waist_lower, foot_right, foot_left\n";
        exit(1);
    }
}

bool Humanoid::TaskComplete(mjData *d, double &dist){
    dist = 0;
    return false;
}

void Humanoid::ReturnRandomStartState(){
    // Standing upright with all joints at zero; feet just touch the floor at this torso height
    for(int i = 0; i < full_state_vector.robots[0].start_pos.size(); i++){
        full_state_vector.robots[0].start_pos[i] = 0.0;
    }

    full_state_vector.robots[0].root_start_linear_pos[0] = 0.0;
    full_state_vector.robots[0].root_start_linear_pos[1] = 0.0;
    full_state_vector.robots[0].root_start_linear_pos[2] = 1.282;
    full_state_vector.robots[0].root_start_angular_pos[0] = 0.0;
    full_state_vector.robots[0].root_start_angular_pos[1] = 0.0;
    full_state_vector.robots[0].root_start_angular_pos[2] = 0.0;
}

void Humanoid::ReturnRandomGoalState(){
    // All targets zero except torso height and the forward speed
    for(auto & residual : residual_list){
        for(double & target : residual.target){
            target = 0.0;
        }
    }
    residual_list[kHeightResidual].target[0] = nominal_height;
    // Forward speed: yaml target +- 20 %
    residual_list[kWalkResidual].target[0] = nominal_speed * randFloat(0.8, 1.2);
}

void Humanoid::ComputeSensors(mjData *d, Sensors &s){
    const mjModel *m = MuJoCo_helper->model;

    // Kinematics -> com positions -> com velocities -> subtree velocities. mj_forward would also do collision
    // and the constraint solve, which none of these quantities need.
    ResidualKinematicsCache &c = residual_cache;
    bool derived_valid = c.d == d && (int)c.qpos.size() == m->nq && (int)c.qvel.size() == m->nv &&
            std::memcmp(c.torso_xpos, d->xpos + 3*torso_id, 3*sizeof(double)) == 0 &&
            std::memcmp(c.torso_subtree_linvel, d->subtree_linvel + 3*torso_id, 3*sizeof(double)) == 0;
    bool qpos_same = derived_valid && std::memcmp(c.qpos.data(), d->qpos, m->nq*sizeof(double)) == 0;
    bool qvel_same = qpos_same && std::memcmp(c.qvel.data(), d->qvel, m->nv*sizeof(double)) == 0;

    if(!qpos_same){
        mj_kinematics(m, d);
        mj_comPos(m, d);
    }
    if(!qvel_same){
        mj_comVel(m, d);
        mj_subtreeVel(m, d);
    }

    c.d = d;
    c.qpos.assign(d->qpos, d->qpos + m->nq);
    c.qvel.assign(d->qvel, d->qvel + m->nv);
    std::memcpy(c.torso_xpos, d->xpos + 3*torso_id, 3*sizeof(double));
    std::memcpy(c.torso_subtree_linvel, d->subtree_linvel + 3*torso_id, 3*sizeof(double));

    // framepos, objtype="body" -> inertial frame position (xipos)
    mju_copy3(s.torso_position,  d->xipos + 3*torso_id);
    mju_copy3(s.pelvis_position, d->xipos + 3*pelvis_id);
    mju_copy3(s.foot_right,      d->xipos + 3*foot_right_id);
    mju_copy3(s.foot_left,       d->xipos + 3*foot_left_id);

    // subtreecom / subtreelinvel
    mju_copy3(s.torso_subcom,          d->subtree_com + 3*torso_id);
    mju_copy3(s.torso_subcomvel,       d->subtree_linvel + 3*torso_id);
    mju_copy3(s.waist_lower_subcomvel, d->subtree_linvel + 3*waist_lower_id);

    // framezaxis / framexaxis, objtype="xbody" -> columns of the body frame rotation (xmat, row major)
    auto zaxis = [&](int id, double *out){ const double *R = d->xmat + 9*id; out[0] = R[2]; out[1] = R[5]; out[2] = R[8]; };
    auto xaxis = [&](int id, double *out){ const double *R = d->xmat + 9*id; out[0] = R[0]; out[1] = R[3]; out[2] = R[6]; };
    zaxis(torso_id, s.torso_up);           xaxis(torso_id, s.torso_forward);
    zaxis(pelvis_id, s.pelvis_up);         xaxis(pelvis_id, s.pelvis_forward);
    zaxis(foot_right_id, s.foot_right_up); xaxis(foot_right_id, s.foot_right_forward);
    zaxis(foot_left_id, s.foot_left_up);   xaxis(foot_left_id, s.foot_left_forward);

    // framelinvel, objtype="body": world-frame linear velocity of the inertial frame (elements 3 - 5)
    double vel[6];
    mj_objectVelocity(m, d, mjOBJ_BODY, torso_id, vel, 0);      mju_copy3(s.torso_velocity, vel + 3);
    mj_objectVelocity(m, d, mjOBJ_BODY, foot_right_id, vel, 0); mju_copy3(s.foot_right_velocity, vel + 3);
    mj_objectVelocity(m, d, mjOBJ_BODY, foot_left_id, vel, 0);  mju_copy3(s.foot_left_velocity, vel + 3);
}

void Humanoid::Residuals(mjData *d, MatrixXd &residuals){
    const mjModel *m = MuJoCo_helper->model;
    Sensors s;
    ComputeSensors(d, s);

    double r[128];
    int counter = 0;

    // ----- torso height ----- //
    double torso_height = s.torso_position[2];
    r[counter] = torso_height - residual_list[kHeightResidual].target[0];
    counter++;

    // ----- pelvis / feet ----- //
    // Positive when the pelvis is less than 0.2 m above the feet. One-sided: needs the rectify norm in the yaml
    r[counter++] = 0.5 * (s.foot_left[2] + s.foot_right[2]) - s.pelvis_position[2] + 0.2;

    // ----- balance: capture point projected onto the segment between the feet ----- //
    double capture_point[3];
    mju_addScl(capture_point, s.torso_subcom, s.torso_subcomvel, 0.3, 3);
    capture_point[2] = 1.0e-3;

    double axis[3], center[3], vec[3], pcp[3];
    mju_sub3(axis, s.foot_right, s.foot_left);
    axis[2] = 1.0e-3;
    double length = 0.5 * mju_normalize3(axis) - 0.05;
    mju_add3(center, s.foot_right, s.foot_left);
    mju_scl3(center, center, 0.5);
    mju_sub3(vec, capture_point, center);
    double t = mju_dot3(vec, axis);
    t = mju_max(-length, mju_min(length, t));
    mju_scl3(vec, axis, t);
    mju_add3(pcp, vec, center);
    pcp[2] = 1.0e-3;

    // is standing (~0.6 upright, ~0 lying down)
    double standing = torso_height / mju_sqrt(torso_height * torso_height + 0.45 * 0.45) - 0.4;

    mju_sub(&r[counter], capture_point, pcp, 2);
    mju_scl(&r[counter], &r[counter], standing, 2);
    // Needs the smooth-abs norm (yaml): with a plain r^2 cost a 5 cm error is almost free and the humanoid topples within 2 s
    counter += 2;

    // ----- upright ----- //
    // MJPC uses up_z - 1 with an L2 norm (sqrt(r^2 + p^2) - p), which is quadratic in the tilt angle. With our
    // quadratic cost, (up_z - 1)^2 would be quartic in the tilt (no restoring curvature near upright), so the
    // equivalent residual is the horizontal (x, y) part of the up axis, which is linear in the tilt.
    double z_ref[3] = {0.0, 0.0, 1.0};
    r[counter++] = s.torso_up[0];
    r[counter++] = s.torso_up[1];
    r[counter++] = 0.3 * s.pelvis_up[0];
    r[counter++] = 0.3 * s.pelvis_up[1];
    mju_sub3(&r[counter], s.foot_right_up, z_ref);
    mju_scl3(&r[counter], &r[counter], 0.1 * standing);
    counter += 3;
    mju_sub3(&r[counter], s.foot_left_up, z_ref);
    mju_scl3(&r[counter], &r[counter], 0.1 * standing);
    counter += 3;

    // ----- posture ----- //
    mju_copy(&r[counter], d->qpos + 7, m->nq - 7);
    counter += m->nq - 7;

    // ----- walk: com velocity along the body's forward direction ----- //
    double forward[2];
    mju_copy(forward, s.torso_forward, 2);
    mju_addTo(forward, s.pelvis_forward, 2);
    mju_addTo(forward, s.foot_right_forward, 2);
    mju_addTo(forward, s.foot_left_forward, 2);
    mju_normalize(forward, 2);

    double com_vel[2];
    mju_add(com_vel, s.waist_lower_subcomvel, s.torso_velocity, 2);
    mju_scl(com_vel, com_vel, 0.5, 2);

    r[counter] = standing * (mju_dot(com_vel, forward, 2) - residual_list[kWalkResidual].target[0]);
    counter++;

    // ----- move feet ----- //
    double move_feet[2];
    mju_copy(move_feet, com_vel, 2);
    mju_addToScl(move_feet, s.foot_right_velocity, -0.5, 2);
    mju_addToScl(move_feet, s.foot_left_velocity, -0.5, 2);
    mju_copy(&r[counter], move_feet, 2);
    mju_scl(&r[counter], &r[counter], standing, 2);
    counter += 2;

    // ----- control ----- //
    mju_copy(&r[counter], d->ctrl, m->nu);
    counter += m->nu;

    // ===== extras, not in MJPC (weight 0 in the yaml turns them off) =====

    // ----- heading: y component of torso forward axis, 0 when facing world +x ----- //
    r[counter++] = s.torso_forward[1];

    // ----- gait schedule: foot height - scheduled lift, right foot then left, half a stride out of phase ----- //
    for(int foot = 0; foot < 2; foot++){
        const double *foot_pos = (foot == 0) ? s.foot_right : s.foot_left;
        double phase = kGaitCadence * d->time + 0.5 * foot;
        double lift = kGaitAmplitude * mju_max(0.0, sin(2.0 * mjPI * phase));
        r[counter++] = foot_pos[2] - (kFootGroundHeight + lift);
    }

    if(counter != residual_list.size()){
        std::cerr << "Humanoid: residual size mismatch, computed " << counter << " but residual list has "
                  << residual_list.size() << "\n";
        exit(1);
    }

    // Targets for everything except height and walk speed (already used above) are subtracted here
    for(int i = 0; i < counter; i++){
        if(i == kHeightResidual || i == kWalkResidual){
            residuals(i, 0) = r[i];
        }
        else{
            residuals(i, 0) = r[i] - residual_list[i].target[0];
        }
    }
}
