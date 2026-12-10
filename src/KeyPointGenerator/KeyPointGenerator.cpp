#include "KeyPointGenerator.h"
#include <map>
#include <set>

KeypointGenerator::KeypointGenerator(std::shared_ptr<Differentiator> _differentiator,
                                     std::shared_ptr<MuJoCoHelper> MuJoCo_helper,
                                     int _dof, int _horizon) {
    differentiator = _differentiator;
    this->MuJoCo_helper = MuJoCo_helper;

    dof = _dof;
    horizon = _horizon;

    // Allocate static arrays
    last_percentages.resize(dof);
    last_num_keypoints.resize(dof);

    max_last_jerk.resize(dof);
    min_last_jerk.resize(dof);

    max_last_velocity.resize(dof);
    min_last_velocity.resize(dof);

    for(int t = 0; t < horizon; t++){
        jerk_profile.push_back(MatrixXd(dof, 1));
        velocity_profile.push_back(MatrixXd(dof, 1));
    }
}

void KeypointGenerator::Resize(int new_num_dofs, int new_num_ctrl, int new_horizon){
    horizon = new_horizon;
    dof = new_num_dofs;

    last_percentages.resize(dof);
    last_num_keypoints.resize(dof);

    max_last_jerk.resize(dof);
    min_last_jerk.resize(dof);

    max_last_velocity.resize(dof);
    min_last_velocity.resize(dof);

    // Setup the size of the jerk and velocity profiles
    jerk_profile.clear();
    velocity_profile.clear();

    for(int t = 0; t < horizon; t++){
        jerk_profile.push_back(MatrixXd(dof, 1));
        velocity_profile.push_back(MatrixXd(dof, 1));
    }
}

keypoint_method KeypointGenerator::ReturnCurrentKeypointMethod() {
    return current_keypoint_method;
}

void KeypointGenerator::SetKeypointMethod(keypoint_method method){
    current_keypoint_method = method;
}

void KeypointGenerator::PrintKeypointMethod(){
    std::cout << "------------------------------------------------------------------------------------ \n";
    std::cout << "Keypoint Method: " << current_keypoint_method.name << std::endl;
    std::cout << "min_N: " << current_keypoint_method.min_N << " max_N: " << current_keypoint_method.max_N << std::endl;
    std::cout << "\n ";
    std::cout << "------------------------------------------------------------------------------------ \n";
}

// Static inline helper function for considering kinematic chains
static inline std::vector<int> AddKeypointsFromContact(const std::pair<int, int>& contact,
                                           const std::vector<std::pair<int, int>>& all_contacts,
                                           const stateVectorList &state_vector_list,
                                           std::vector<int> &robot_indices,
                                           bool sep_kin_chains){
    // Add all links in the kinematic chains for both contacts
    std::vector<int> relevant_kinematic_chains;
    std::vector<int> contact_state_indices;


    // Treating kin chains as a whole
    if(!sep_kin_chains){
        // Contact body 1
        bool found = false;
        for (size_t i = 0; i < state_vector_list.kinematic_chains_bodies.size(); ++i) {
            const auto& body_chain = state_vector_list.kinematic_chains_bodies[i];
            for (int body : body_chain) {
                if (body == contact.first) {
                    // Store the index of the chain instead of the body
                    relevant_kinematic_chains.push_back(static_cast<int>(i));

                    // Keep track of the indices of any robots involved in the contact event
                    if((state_vector_list.kin_chains_robot_indices[i] > -1)){
                        robot_indices.push_back(state_vector_list.kin_chains_robot_indices[i]);
                    }

                    found = true;
                    break; // break the inner loop
                }
            }
            if (found) {
                break; // break the outer loop
            }
        }

        // Contact 2
        found = false;
        for (size_t i = 0; i < state_vector_list.kinematic_chains_bodies.size(); ++i) {
            const auto& body_chain = state_vector_list.kinematic_chains_bodies[i];
            for (int body : body_chain) {
                if (body == contact.second) {
                    // Store the index of the chain instead of the body
                    relevant_kinematic_chains.push_back(static_cast<int>(i));

                    // Keep track of the indices of any robots involved in the contact event
                    if((state_vector_list.kin_chains_robot_indices[i] > -1)){
                        robot_indices.push_back(state_vector_list.kin_chains_robot_indices[i]);
                    }

                    found = true;
                    break; // break the inner loop
                }
            }
            if (found) {
                break; // break the outer loop
            }
        }
    }
    // Treating kinematic chains separately
    else{
        // Contact body 1
        bool found = false;
        for (size_t i = 0; i < state_vector_list.kinematic_chain_bodies_independant.size(); ++i) {
            const auto& body_chain = state_vector_list.kinematic_chain_bodies_independant[i];
            for (int body : body_chain) {
                if (body == contact.first) {
                    // Store the index of the chain instead of the body
                    relevant_kinematic_chains.push_back(static_cast<int>(i));

                    // Keep track of the indices of any robots involved in the contact event
                    if((state_vector_list.kin_chains_robot_indices_independant[i] > -1)){
                        robot_indices.push_back(state_vector_list.kin_chains_robot_indices_independant[i]);
                    }

                    found = true;
                    break; // break the inner loop
                }
            }
            if (found) {
                break; // break the outer loop
            }
        }

        // Contact 2
        found = false;
        for (size_t i = 0; i < state_vector_list.kinematic_chain_bodies_independant.size(); ++i) {
            const auto& body_chain = state_vector_list.kinematic_chain_bodies_independant[i];
            for (int body : body_chain) {
                if (body == contact.second) {
                    // Store the index of the chain instead of the body
                    relevant_kinematic_chains.push_back(static_cast<int>(i));

                    // Keep track of the indices of any robots involved in the contact event
                    if((state_vector_list.kin_chains_robot_indices_independant[i] > -1)){
                        robot_indices.push_back(state_vector_list.kin_chains_robot_indices_independant[i]);
                    }

                    found = true;
                    break; // break the inner loop
                }
            }
            if (found) {
                break; // break the outer loop
            }
        }
    }

    // TODO - Maybe make this optional?
   // Check for any other affected kinematic chains
//   for(auto & other_contact : all_contacts) {
//        if(other_contact == contact) continue; // Skip the current contact
//
//        // Check if the other contact is in the same kinematic chain
//        for (size_t i = 0; i < state_vector_list.kinematic_chains_bodies.size(); ++i) {
//            const auto& body_chain = state_vector_list.kinematic_chains_bodies[i];
//            for (int body : body_chain) {
//                if (body == other_contact.first || body == other_contact.second) {
//                    // Store the index of the chain instead of the body
//                    relevant_kinematic_chains.push_back(static_cast<int>(i));
//                    break; // break the inner loop
//                }
//            }
//        }
//    }

    // Stage 2 - convert all bodies to state vector indices
    if(!sep_kin_chains){
        for( const auto &kinematic_chain : relevant_kinematic_chains){
            for(int i = 0; i < state_vector_list.kinematic_chain_state_indices[kinematic_chain].size(); i++){
                contact_state_indices.push_back(state_vector_list.kinematic_chain_state_indices[kinematic_chain][i]);
            }
        }
    }
    else{
        for( const auto &kinematic_chain : relevant_kinematic_chains){
            for(int i = 0; i < state_vector_list.kinematic_chain_state_indices_independant[kinematic_chain].size(); i++){
                contact_state_indices.push_back(state_vector_list.kinematic_chain_state_indices_independant[kinematic_chain][i]);
            }
        }
    }


    return contact_state_indices;
}

static inline void KinematicChain(int state_index, const stateVectorList &state_vector_list, vector<int>& keypoints){
    int chain_index = 0;
    for(const auto& chain : state_vector_list.kinematic_chain_state_indices){
        bool found = false;
        for(int state_indices : chain) {
            if (state_indices == state_index) {
                found = true;
                break; // break the inner loop
            }
        }
        if(found){
            break;
        }
        chain_index++;
    }

    // If the state index is found in a kinematic chain, add all indices of that chain
    for(int body_index : state_vector_list.kinematic_chain_state_indices[chain_index]) {
        keypoints.push_back(body_index);
    }
}

static inline void AddLastRowKeypointsContact(std::vector<int>& new_last_row,
                                              std::vector<int>& row,
                                              const std::vector<std::vector<int>>& keypoints,
                                              int t){
    // Also need to add keypoints for the previous time-step...
    // Add keypoints for the previous time-step
    std::vector<int> prev_row = keypoints[t - 1];
    // Insertion sort extra key-points from row into previous row
    for(int link : row){
        // Check if the link is already in the previous row
        bool already_exists = false;
        for(int prev_link : prev_row){
            if(prev_link == link){
                already_exists = true;
                break;
            }
        }
        // If it does not exist, add it
        if(!already_exists){
            prev_row.push_back(link);
        }
    }
    new_last_row = prev_row; // Update the new last row with the previous row
}

//void KeypointGenerator::ContactAwareKeypointsSep(const std::vector<MatrixXd> &trajectory_states,
//                              const std::vector<MatrixXd> &trajectory_controls,
//                              const std::vector<std::vector<std::pair<int, int>>> &trajectory_contacts,
//                              const stateVectorList &state_vector_list){
//    // Enforce first time-step must have all keypoints
//    std::vector<int> full_row(dof, 0);
//
//    for(int i = 0; i < dof; i++){
//        full_row[i] = i;
//    }
//    keypoints.push_back(full_row);
//
//    std::vector<std::pair<int, int>> current_contacts = trajectory_contacts[0];
//
//    //Start with just considering contact considerations
//    for(int t = 1; t < horizon - 1; t++){
//        // Initialise empty row object to be populated
//        std::vector<int> row;
//
//        // ---------------- Contact made / broken rules ----------------------
//        std::vector<std::pair<int, int>> new_contacts = trajectory_contacts[t];
//        bool change_in_contact = false;
//        std::vector<int> new_last_row;
//
//        // Check for new contacts
//        for(const auto & contact : new_contacts){
//            bool found = false;
//            for(const auto & old_contact : current_contacts){
//                if(contact == old_contact){
//                    found = true;
//                    break;
//                }
//            }
//            if(!found){
//                change_in_contact = true;
//                // Add keypoint at this time-step as well as the previous time-step
//                // Consider both kinematic chains when adding keypoints
//                row = AddKeypointsFromContactSeparate(contact, new_contacts, state_vector_list);
//
//                // Also need to add keypoints for the previous time-step...
//                // Add keypoints for the previous time-step
//                AddLastRowKeypointsContact(new_last_row, row, keypoints, t);
//            }
//        }
//
//        // Check for lost contacts
//        for(const auto & contact : current_contacts){
//            bool found = false;
//            for(const auto & new_contact : new_contacts){
//                if(contact == new_contact){
//                    found = true;
//                    break;
//                }
//            }
//            if(!found){
//                change_in_contact = true;
//                // Add keypoint at this time-step as well as the previous time-step
//                // Consider both kinematic chains when adding keypoints
//                row = AddKeypointsFromContactSeparate(contact, new_contacts, state_vector_list);
//                // Also need to add keypoints for the previous time-step...
//                // Add keypoints for the previous time-step
//                AddLastRowKeypointsContact(new_last_row, row, keypoints, t);
//            }
//        }
//
//        // Update current contact list
//        current_contacts = new_contacts;
//
//        // TODO - Do we need to sort the key-points?
//        if(change_in_contact){
//            // Sort the row to ensure keypoints are in order
//            std::sort(row.begin(), row.end());
//
//            keypoints[t - 1] = new_last_row; // Update the previous row with the new keypoints
//        }
//        keypoints.push_back(row);
//    }
//
//    // Manually enforce last keypoint for all dofs at horizon - 1
//    keypoints.push_back(full_row);
//
//    // Sort the keypoints
//    for(int i = 0; i < horizon; i++){
//        std::sort(keypoints[i].begin(), keypoints[i].end());
//    }
//
//    // Delete any duplicates
//    for(int i = 0; i < horizon; i++){
//        keypoints[i].erase(std::unique(keypoints[i].begin(), keypoints[i].end()), keypoints[i].end());
//    }
//}

void KeypointGenerator::ContactChangeDyn(const std::vector<std::vector<std::pair<int, int>>> &trajectory_contacts,
                                    const stateVectorList &state_vector_list,
                                    bool dyn_mode, bool sep_kin_chains, bool enforce_intervals,
                                    bool contact_adaptive_intervals){

    std::vector<std::vector<int>> kp_contact;
    std::vector<std::vector<int>> kp_robot_contact;
    std::vector<std::vector<int>> kp_robot_dynamics;

    // ------ Enforce first time-step must have all keypoints ----------
    std::vector<int> full_row(dof, 0);
    for(int i = 0; i < dof; i++){
        full_row[i] = i;
    }

    std::vector<int> full_robot_row(state_vector_list.robots.size(), 0);
    for(int i = 0; i < state_vector_list.robots.size(); i++){
        full_robot_row[i] = i;
        kp_robot_contact.push_back(std::vector<int>());
        kp_robot_contact[i].push_back(0);
        kp_robot_dynamics.push_back(std::vector<int>());
    }

    // Every row starts empty, except the first and last time-steps which always contain all DoFs
    kp_contact.assign(horizon, std::vector<int>());
    kp_contact[0] = full_row;

    // ------------------------------------------------------
    //
    //  Step 1 - Find every time-step where each contact pair is made or broken
    //
    // ------------------------------------------------------
    std::map<std::pair<int, int>, std::vector<int>> contact_toggles;
    std::set<std::pair<int, int>> prev_contacts(trajectory_contacts[0].begin(), trajectory_contacts[0].end());
    for(int t = 1; t < horizon - 1; t++){
        std::set<std::pair<int, int>> curr_contacts(trajectory_contacts[t].begin(), trajectory_contacts[t].end());

        // RULE 1 - New contact is made
        for(const auto &contact : curr_contacts){
            if(prev_contacts.find(contact) == prev_contacts.end()){
                contact_toggles[contact].push_back(t);
            }
        }

        // RULE 2 - Contact is broken
        for(const auto &contact : prev_contacts){
            if(curr_contacts.find(contact) == curr_contacts.end()){
                contact_toggles[contact].push_back(t);
            }
        }

        prev_contacts = std::move(curr_contacts);
    }

    // ------------------------------------------------------
    //
    //  Step 2 - Debounce contact changes and place key-points
    //
    //  Toggles of the same contact pair that are closer than
    //  contact_debounce time-steps form one "burst" (e.g. contact chattering).
    //  Each burst is only key-pointed at its first and last toggle, so
    //  key-points are not spent on noisy chattering derivatives, but both the
    //  start of the contact event and the time it settles are captured.
    //  contact_debounce <= 1 means every toggle is its own event (no debouncing).
    //
    //  Key-points are merged into the rows for every contact that changes, so
    //  multiple contacts changing at the same time-step are all accounted for.
    //
    // ------------------------------------------------------
    const int debounce = std::max(1, current_keypoint_method.contact_debounce);

    // For the "transient" contact activity mode: DoFs affected by a contact event are marked
    // active for contact_window time-steps after the event
    std::vector<std::vector<bool>> transient_active;
    if(contact_adaptive_intervals && current_keypoint_method.contact_activity == "transient"){
        transient_active.assign(horizon, std::vector<bool>(dof, false));
    }
    for(const auto &[contact, toggles] : contact_toggles){
        std::vector<int> event_times;
        size_t burst_start = 0;
        for(size_t k = 1; k <= toggles.size(); k++){
            bool burst_ends = (k == toggles.size()) || (toggles[k] - toggles[k - 1] >= debounce);
            if(burst_ends){
                event_times.push_back(toggles[burst_start]);
                if(k - 1 != burst_start){
                    event_times.push_back(toggles[k - 1]);
                }
                burst_start = k;
            }
        }

        for(int t : event_times){
            // Add key-points at this time-step and the previous time-step for both kinematic chains
            std::vector<int> robot_indices;
            std::vector<int> chain_dofs = AddKeypointsFromContact(contact, trajectory_contacts[t], state_vector_list,
                                                                  robot_indices, sep_kin_chains);
            kp_contact[t - 1].insert(kp_contact[t - 1].end(), chain_dofs.begin(), chain_dofs.end());
            kp_contact[t].insert(kp_contact[t].end(), chain_dofs.begin(), chain_dofs.end());

            for(int robot_index : robot_indices){
                kp_robot_contact[robot_index].push_back(t - 1);
                kp_robot_contact[robot_index].push_back(t);
            }

            if(!transient_active.empty()){
                int window_end = std::min(horizon - 1, t + std::max(0, current_keypoint_method.contact_window));
                for(int t_active = t; t_active <= window_end; t_active++){
                    for(int dof_index : chain_dofs){
                        transient_active[t_active][dof_index] = true;
                    }
                }
            }
        }
    }

    // Manually enforce last keypoint for all dofs at horizon - 1
    kp_contact[horizon - 1] = full_row;
    for(int i = 0; i < state_vector_list.robots.size(); i++){
        kp_robot_contact[i].push_back(horizon - 1);
    }

    // Delete duplicates in kp_robot_contact
    for(int i = 0; i < kp_robot_contact.size(); i++){
        std::sort(kp_robot_contact[i].begin(), kp_robot_contact[i].end());
        kp_robot_contact[i].erase(std::unique(kp_robot_contact[i].begin(), kp_robot_contact[i].end()), kp_robot_contact[i].end());
    }

    // Print out the robot keypoints here
//    for(int i = 0; i < kp_robot_contact.size(); i++){
//        std::cout << "Robot " << i << " keypoints: ";
//        for(int t = 0; t < kp_robot_contact[i].size(); t++){
//            std::cout << kp_robot_contact[i][t] << " ";
//        }
//        std::cout << "\n";
//    }

    // --------------------------------------------------------------------
    //
    //  (OPTIONAL Step 3) Loop over trajectory and analyse dynamics changes
    //
    // --------------------------------------------------------------------
    if(dyn_mode){
        // Loop through robots and check for dynamics changes
        for(int robot_index = 0; robot_index < state_vector_list.robots.size(); robot_index++){
//            std::vector<bool> robot_keypoint_required(state_vector_list.robots.size(), false);
            std::string robot_name = state_vector_list.robots[robot_index].name;
            auto robot = state_vector_list.robots[robot_index];

            std::vector<double> last_robot_joint_positions;
            std::vector<double> last_robot_joint_velocities;
            std::vector<double> last_robot_joint_controls;

            std::vector<double> new_robot_joint_positions;
            std::vector<double> new_robot_joint_velocities;
            std::vector<double> new_robot_joint_controls;

            // Get joint limits
            vector<double> joint_limits;
            vector<double> control_limits;
            MuJoCo_helper->GetRobotJointLimits(robot_name, joint_limits);
            MuJoCo_helper->GetRobotControlLimits(robot_name, control_limits);

            std::vector<int> &robot_keypoints = kp_robot_contact[robot_index];

            // Loop through time-steps and check for dynamics changes
            for(int kpt_index = 1; kpt_index < robot_keypoints.size(); kpt_index++) {
                int t_start = robot_keypoints[kpt_index - 1];
                int t_end = robot_keypoints[kpt_index];

                MuJoCo_helper->GetRobotJointsPositions(robot_name, last_robot_joint_positions,
                                                       MuJoCo_helper->saved_systems_state_list[t_start]);
                MuJoCo_helper->GetRobotJointsVelocities(robot_name, last_robot_joint_velocities,
                                                        MuJoCo_helper->saved_systems_state_list[t_start]);
                MuJoCo_helper->GetRobotJointsControls(robot_name, last_robot_joint_controls,
                                                      MuJoCo_helper->saved_systems_state_list[t_start]);

                // Loop through time-steps between key-points
                for (int t = t_start + 1; t < t_end; t++) {
                    // Check for dynamics changes
                    // For each robot, check for position, velocity and control changes
                    bool robot_keypoint_required_flag = false;

                    // Get the current values
                    MuJoCo_helper->GetRobotJointsPositions(robot_name, new_robot_joint_positions,
                                                           MuJoCo_helper->saved_systems_state_list[t]);
                    MuJoCo_helper->GetRobotJointsVelocities(robot_name, new_robot_joint_velocities,
                                                            MuJoCo_helper->saved_systems_state_list[t]);
                    MuJoCo_helper->GetRobotJointsControls(robot_name, new_robot_joint_controls,
                                                          MuJoCo_helper->saved_systems_state_list[t]);

                    for(int i = 0; i < robot.joint_names.size(); i++){

                        // ---- POSITION CHECK RULE --------
                        double joint_change_threshold;
                        // If joint limits are too close together, implying the joint is unbounded
                        if(joint_limits[2*i+1] - joint_limits[2*i] < 0.0001){
                            joint_change_threshold = PI * robot.pos_change_threshold;
                        }
                        else{
                            joint_change_threshold = (joint_limits[2*i+1] - joint_limits[2*i]) * robot.pos_change_threshold;
                        }

                        if(std::abs(new_robot_joint_positions[i] - last_robot_joint_positions[i]) >
                           joint_change_threshold){
                            robot_keypoint_required_flag = true;
//                            std::cout << "Pos rule triggered \n";
                        }

                        if(robot_keypoint_required_flag){
                            break; // No need to check further joints for this robot
                        }

                        // ---- VELOCITY CHECK RULE --------
                        if(std::abs(new_robot_joint_velocities[i] - last_robot_joint_velocities[i]) >
                           robot.vel_change_threshold){
                            robot_keypoint_required_flag = true;
//                            std::cout << "Vel rule triggered \n";
                        }

                        if(robot_keypoint_required_flag){
                            break; // No need to check further joints for this robot
                        }
                    }

                    // Only check controls if required
                    if(!robot_keypoint_required_flag){
                        // Loop through controls
                        for(int i = 0; i < robot.actuator_names.size(); i++){
                            // Check if the control has changed significantly
                            double control_change_threshold;
                            // TODO - When control limits don't exist. We can't use percentage method. This might be fine
                            // most of the time robots have actuator limits.
                            if(control_limits[2*i+1] - control_limits[2*i] < 0.0001){
                                control_change_threshold = robot.control_change_threshold;
                            }
                            else{
                                control_change_threshold = (control_limits[2*i+1] - control_limits[2*i]) * robot.control_change_threshold;
                            }

                            if(std::abs(new_robot_joint_controls[i] - last_robot_joint_controls[i]) >
                               control_change_threshold){
                                robot_keypoint_required_flag = true;
//                                std::cout << "control rule triggered\n";
                                break;
                            }
                        }
                    }

                    // Using boolean keypoint robots variable
                    if (robot_keypoint_required_flag) { // If keypoint is required for this robot
                        // Add all kinematic chain state indices for this robot
//                        int joint_id = mj_name2id(MuJoCo_helper->model, mjOBJ_JOINT,
//                                                  state_vector_list.robots[robot_index].joint_names[0].c_str());
//                        int qpos_index = MuJoCo_helper->model->jnt_qposadr[joint_id];
//                        int state_index = Model_translator->QPosIndexToStateIndex(qpos_index, state_vector_list);
//                        KinematicChain(state_index, state_vector_list, row);

                        // Update the last values for positions, velocities and controls for this robot
                        last_robot_joint_positions = new_robot_joint_positions;
                        last_robot_joint_velocities = new_robot_joint_velocities;
                        last_robot_joint_controls = new_robot_joint_controls;

                        // Add keypoint
                        kp_robot_dynamics[robot_index].push_back(t);
                    }
                }
            }
        }
    }

    // Print out additional key-points as determined by robot dynamics
    if(dyn_mode){
//        for(int robot_index = 0; robot_index < state_vector_list.robots.size(); robot_index++){
//            std::cout << "Robot " << state_vector_list.robots[robot_index].name << " dynamics keypoints: ";
//            for(int i = 0; i < kp_robot_dynamics[robot_index].size(); i++){
//                std::cout << kp_robot_dynamics[robot_index][i] << " ";
//            }
//            std::cout << "\n";
//        }
    }

    // Now we need to process additional keypoints determined by robot dynamics and add these
    for(int t = 0; t < horizon; t++){
        // Loop through robots and add any dynamics keypoints
        for(int robot_index = 0; robot_index < state_vector_list.robots.size(); robot_index++){
            // Check if this time-step is in the dynamics keypoints for this robot
            for(int i = 0; i < kp_robot_dynamics[robot_index].size(); i++){
                if(kp_robot_dynamics[robot_index][i] == t){
                    // Add all kinematic chain state indices for this robot
                    int joint_id = mj_name2id(MuJoCo_helper->model, mjOBJ_JOINT,
                                              state_vector_list.robots[robot_index].joint_names[0].c_str());
                    int qpos_index = MuJoCo_helper->model->jnt_qposadr[joint_id];
                    int state_index = Model_translator->QPosIndexToStateIndex(qpos_index, state_vector_list);
                    KinematicChain(state_index, state_vector_list, kp_contact[t]);
                }
            }
        }
    }

    // Sort the keypoints
    for(int i = 0; i < horizon; i++){
        std::sort(kp_contact[i].begin(), kp_contact[i].end());
    }

    // Delete any duplicates
    for(int i = 0; i < horizon; i++){
        kp_contact[i].erase(std::unique(kp_contact[i].begin(), kp_contact[i].end()), kp_contact[i].end());
    }

    // Copy over to keypoints
    keypoints = kp_contact;


    // Post processing step - contact adaptive maximum intervals.
    // For each DoF, the maximum allowed gap between key-points depends on whether that DoF's
    // kinematic chain is in active contact at the current time-step:
    //      in contact      -> max_N_contact (small, derivatives change quickly)
    //      not in contact  -> max_N         (large, derivatives change slowly)
    if(contact_adaptive_intervals){
        const int max_n_free = std::max(1, current_keypoint_method.max_N);
        const int max_n_contact = std::max(1, current_keypoint_method.max_N_contact);

        const std::string &activity = current_keypoint_method.contact_activity;
        if(activity != "any" && activity != "dynamic" && activity != "transient"){
            std::cerr << "ERROR: unknown contact_activity '" << activity << "' (use any, dynamic or transient)\n";
            exit(1);
        }

        // A body is part of the static environment if it is not in any kinematic chain of the state vector
        auto is_static_body = [&state_vector_list](int body_id){
            for(const auto &chain : state_vector_list.kinematic_chains_bodies){
                if(std::find(chain.begin(), chain.end(), body_id) != chain.end()) return false;
            }
            return true;
        };

        // Cache the DoFs affected by each contact pair
        std::map<std::pair<int, int>, std::vector<int>> contact_dofs_cache;

        std::vector<int> last_keypoint_indices(dof, 0);
        std::vector<bool> dof_in_contact(dof, false);
        for(int t = 0; t < horizon; t++){
            // Which DoFs are in contact at this time-step?
            std::fill(dof_in_contact.begin(), dof_in_contact.end(), false);
            if(activity == "transient"){
                dof_in_contact = transient_active[t];
            }
            else for(const auto &contact : trajectory_contacts[t]){
                if(activity == "dynamic" && (is_static_body(contact.first) || is_static_body(contact.second))){
                    continue;
                }
                auto it = contact_dofs_cache.find(contact);
                if(it == contact_dofs_cache.end()){
                    std::vector<int> unused_robot_indices;
                    it = contact_dofs_cache.emplace(contact, AddKeypointsFromContact(contact, trajectory_contacts[t],
                                                    state_vector_list, unused_robot_indices, sep_kin_chains)).first;
                }
                for(int dof_index : it->second){
                    dof_in_contact[dof_index] = true;
                }
            }

            for(int i = 0; i < dof; i++){
                bool is_keypoint = std::find(keypoints[t].begin(), keypoints[t].end(), i) != keypoints[t].end();
                int max_gap = dof_in_contact[i] ? max_n_contact : max_n_free;
                if(!is_keypoint && t - last_keypoint_indices[i] >= max_gap){
                    keypoints[t].push_back(i);
                    is_keypoint = true;
                }
                if(is_keypoint){
                    last_keypoint_indices[i] = t;
                }
            }
            std::sort(keypoints[t].begin(), keypoints[t].end());
        }
    }

    // Post processing step - for all dofs enforce that keypoints are not father apart than max_N
    if(enforce_intervals){
        std::vector<int> last_keypoint_indices(dof, 0); // Track last keypoint for each dof
        for(int t = 0; t < horizon; t++){
            for(int i = 0; i < dof; i++){
                // Check if this dof is a keypoint at this time-step
                bool is_keypoint = false;
                for(int kp_index : keypoints[t]){
                    if(kp_index == i){
                        is_keypoint = true;
                        last_keypoint_indices[i] = t; // Update last keypoint index
                        break;
                    }
                }
                // If not a keypoint, check if max_N exceeded
                if(!is_keypoint){
                    if(t - last_keypoint_indices[i] >= current_keypoint_method.max_N){
                        // Add keypoint
                        keypoints[t].push_back(i);
                        last_keypoint_indices[i] = t; // Update last keypoint index
                    }
                }
            }
            // Sort the keypoints at this time-step
            std::sort(keypoints[t].begin(), keypoints[t].end());
        }

    }
}

void KeypointGenerator::GenerateKeyPoints(const std::vector<MatrixXd> &trajectory_states,
                       const std::vector<MatrixXd> &trajectory_controls,
                       const std::vector<std::vector<std::pair<int, int>>> &trajectory_contacts,
                       const stateVectorList &state_vector_list,
                       std::vector<MatrixXd> &A, std::vector<MatrixXd> &B){

    if(keypoints_computed){
        return;
    }
    keypoints.clear();

    if(current_keypoint_method.name == "set_interval"){
        GenerateKeyPointsSetInterval();
    }
    else if(current_keypoint_method.name == "contact_change"){
        // Print out contact sequence
        // for(int t = 0; t < horizon; t++){
        //     std::cout << "time " << t << " :";
        //     for(const auto & contact : trajectory_contacts[t]){
        //         std::cout << " (" << contact.first << ", " << contact.second << ") ";
        //     }
        //     std::cout << "\n";
        // }
        ContactChangeDyn(trajectory_contacts, state_vector_list, false, false, false);
        // for(int t = 0; t < horizon; t++){
        //     if(keypoints[t].empty()) continue; // Skip empty keypoint rows
        //     std::cout << "time " << t << " :";
        //     for(int i = 0; i < keypoints[t].size(); i++){
        //         std::cout << keypoints[t][i] << " ";
        //     }
        //     std::cout << "\n";
        // }
    }
    else if(current_keypoint_method.name == "contact_change_sep"){
        // Print out contact sequence
//        for(int t = 0; t < horizon; t++){
//            std::cout << "time " << t << " :";
//            for(const auto & contact : trajectory_contacts[t]){
//                std::cout << " (" << contact.first << ", " << contact.second << ") ";
//            }
//            std::cout << "\n";
//        }
        ContactChangeDyn(trajectory_contacts, state_vector_list, false, true, false);
//        ContactAwareKeypointsSep(trajectory_states, trajectory_controls, trajectory_contacts, state_vector_list);
    }
    else if(current_keypoint_method.name == "contact_change_dyn"){
//        for(int t = 0; t < horizon; t++){
//            std::cout << "time " << t << " :";
//            for(const auto & contact : trajectory_contacts[t]){
//                std::cout << " (" << contact.first << ", " << contact.second << ") ";
//            }
//            std::cout << "\n";
//        }
        ContactChangeDyn(trajectory_contacts, state_vector_list, true, false, false);
//        for(int t = 0; t < horizon; t++){
//            if(keypoints[t].empty()) continue; // Skip empty keypoint rows
//            std::cout << "time " << t << " :";
//            for(int i = 0; i < keypoints[t].size(); i++){
//                std::cout << keypoints[t][i] << " ";
//            }
//            std::cout << "\n";
//        }
    }
    else if(current_keypoint_method.name == "contact_adaptive_maxN"){
        ContactChangeDyn(trajectory_contacts, state_vector_list, false, false, false, true);
    }
    else if(current_keypoint_method.name == "contact_change_maxN"){
        ContactChangeDyn(trajectory_contacts, state_vector_list, false, false, true);
//        for(int t = 0; t < horizon; t++){
//            if(keypoints[t].empty()) continue; // Skip empty keypoint rows
//            std::cout << "time " << t << " :";
//            for(int i = 0; i < keypoints[t].size(); i++){
//                std::cout << keypoints[t][i] << " ";
//            }
//            std::cout << "\n";
//        }
    }
    else{
        std::cerr << "ERROR: key point method not recognised \n";
        exit(1);
    }

    //Print out the key points
//    for(int t = 0; t < horizon; t++){
//        if(keypoints[t].empty()) continue; // Skip empty keypoint rows
//        std::cout << "time " << t << " :";
//        for(int i = 0; i < keypoints[t].size(); i++){
//            std::cout << keypoints[t][i] << " ";
//        }
//        std::cout << "\n";
//    }

    UpdateLastPercentageDerivatives(keypoints);

    // Print the dof percentages
//    std::cout << "dof percent derivs: ";
//    for(int i = 0; i < dof; i++){
//        std::cout << last_percentages[i] << " ";
//    }
//    std::cout << "\n";
}

void KeypointGenerator::GenerateKeyPointsSetInterval(){

    std::vector<int> full_row(dof, 0);
    std::vector<int> empty_row;

    for(int i = 0; i < dof; i++){
        full_row[i] = i;
    }

    for(int t = 0; t < horizon - 1; t++){
        if(t % current_keypoint_method.min_N == 0){
            keypoints.push_back(full_row);
        }
        else{
            keypoints.push_back(empty_row);
        }
    }

    // Always push the last row
    keypoints.push_back(full_row);
}

void KeypointGenerator::UpdateLastPercentageDerivatives(std::vector<std::vector<int>> &keypoints){
    last_percentages = ComputePercentageDerivatives(keypoints);
}

std::vector<double> KeypointGenerator::ComputePercentageDerivatives(std::vector<std::vector<int>> &keypoints){
    std::vector<int> dof_count = std::vector<int>(dof, 0);
    std::vector<double> percentages = std::vector<double>(dof, 0);
    for(int t = 0; t < horizon; t++){
        for(int i = 0; i < keypoints[t].size(); i++){
            for(int j = 0; j < dof; j++){
                // if match between keypoint and dof
                if(j == keypoints[t][i]){
                    dof_count[j]++;
                    break;
                }
            }
        }
    }

//    std::cout << "dof count: ";
    for(int i = 0; i < dof; i++){
        last_num_keypoints[i] = dof_count[i];
        percentages[i] = ((double)dof_count[i] / (double)(horizon)) * 100;
//        std::cout << dof_count[i] << " ";
    }
//    std::cout << std::endl;

    return percentages;
}

void KeypointGenerator::InterpolateDerivatives(const std::vector<std::vector<int>> &keyPoints, int T,
                            std::vector<MatrixXd> &A, std::vector<MatrixXd> &B,
                            std::vector<std::vector<MatrixXd>> &r_x, std::vector<std::vector<MatrixXd>> &r_u,
                            bool residual_derivs, int num_ctrl){
    // Interpolation of B matrices
    MatrixXd startB;
    MatrixXd endB;
    MatrixXd addB;

    // Interpolation of position part of A matrices
    MatrixXd startACol1;
    MatrixXd endACol1;
    MatrixXd addACol1;

    // Interpolation of velocity part of A matrices
    MatrixXd startACol2;
    MatrixXd endACol2;
    MatrixXd addACol2;

    // Residual interpolation
//    int num_residuals = r_x[0].size();
//    vector<double> start_val_r_x_pos(num_residuals);
//    vector<double> end_val_r_x_pos(num_residuals);
//    vector<double> add_val_r_x_pos(num_residuals);
//
//    vector<double> start_val_r_x_vel(num_residuals);
//    vector<double> end_val_r_x_vel(num_residuals);
//    vector<double> add_val_r_x_vel(num_residuals);
//
//    vector<double> start_val_r_u(num_residuals);
//    vector<double> end_val_r_u(num_residuals);
//    vector<double> add_val_r_u(num_residuals);

    // Create an array to track startIndices of next interpolation for each dof
    int startIndices[dof];
    for(int i = 0; i < dof; i++){
        startIndices[i] = 0;
    }

    // Loop through all the time indices - can skip the first
    // index as we preload the first index as the start index for all dofs.
    for(int t = 1; t < T; t++){
        // Loop through all the dofs
        for(int i = 0; i < dof; i++){
            // Check the current vector at that time segment for the current dof
            std::vector<int> columns = keyPoints[t];

            // If there are no keypoints, continue onto second run of the loop
            if(columns.empty()){
                continue;
            }

            for(int j = 0; j < columns.size(); j++){

                // If there is a match, interpolate between the start index and the current index
                // For the given columns
                if(i == columns[j]){
//                    cout << "dof: " << i << " end index: " << t << " start index: " << startIndices[i] << "\n";
                    startACol1 = A[startIndices[i]].block(0, i, 2*dof, 1);
                    endACol1 = A[t].block(0, i, 2*dof, 1);
                    addACol1 = (endACol1 - startACol1) / (t - startIndices[i]);

                    // Same again for column 2 which is dof + i
                    startACol2 = A[startIndices[i]].block(0, i + dof, 2*dof, 1);
                    endACol2 = A[t].block(0, i + dof, 2*dof, 1);
                    addACol2 = (endACol2 - startACol2) / (t - startIndices[i]);

//                    if(residual_derivs) {
//                        for (int resid = 0; resid < num_residuals; resid++) {
//                            start_val_r_x_pos[resid] = r_x[startIndices[i]][resid](i, 0);
//                            end_val_r_x_pos[resid] = r_x[t][resid](i, 0);
//                            add_val_r_x_pos[resid] = (end_val_r_x_pos[resid] - start_val_r_x_pos[resid]) / (t - startIndices[i]);
//
//                            start_val_r_x_vel[resid] = r_x[startIndices[i]][resid](i + dof, 0);
//                            end_val_r_x_vel[resid] = r_x[t][resid](i + dof, 0);
//                            add_val_r_x_vel[resid] = (end_val_r_x_vel[resid] - start_val_r_x_vel[resid]) / (t - startIndices[i]);
//                        }
//
//                        if(i < num_ctrl){
//                            for (int resid = 0; resid < num_residuals; resid++) {
//                                start_val_r_u[resid] = r_u[startIndices[i]][resid](i, 0);
//                                end_val_r_u[resid] = r_u[t][resid](i, 0);
//                                add_val_r_u[resid] = (end_val_r_u[resid] - start_val_r_u[resid]) / (t - startIndices[i]);
//                            }
//                        }
//                    }

                    if(i < num_ctrl){
                        startB = B[startIndices[i]].block(0, i, 2*dof, 1);
                        endB = B[t].block(0, i, 2*dof, 1);
                        addB = (endB - startB) / (t - startIndices[i]);
                    }

                    for(int k = startIndices[i] + 1; k < t; k++){
                        A[k].block(0, i, 2*dof, 1) = startACol1 + ((k - startIndices[i]) * addACol1);

                        A[k].block(0, i + dof, 2*dof, 1) = startACol2 + ((k - startIndices[i]) * addACol2);

//                        for (int resid = 0; resid < num_residuals; resid++) {
//                            r_x[k][resid](i, 0) = start_val_r_x_pos[resid] + ((k - startIndices[i]) * add_val_r_x_pos[resid]);
//                            r_x[k][resid](i + dof, 0) = start_val_r_x_vel[resid] + ((k - startIndices[i]) * add_val_r_x_vel[resid]);
//                            if(i < num_ctrl)
//                                r_u[k][resid](i, 0) = start_val_r_u[resid] + ((k - startIndices[i]) * add_val_r_u[resid]);
//                        }

                        if(i < num_ctrl){
                            B[k].block(0, i, 2*dof, 1) = startB + ((k - startIndices[i]) * addB);
                        }
                    }
                    startIndices[i] = t;
                }
            }
        }
    }
}

std::vector<int> KeypointGenerator::ConvertPercentagesToNumKeypoints(const std::vector<double> &percentages){
    std::vector<int> num_keypoints = std::vector<int>(dof, 0);
    for(int i = 0; i < dof; i++){
        num_keypoints[i] = (int)round((percentages[i] / 100) * horizon);
    }
    return num_keypoints;
}

std::vector<double> KeypointGenerator::ConvertNumKeypointsToPercentages(const std::vector<int> &num_keypoints){
    std::vector<double> percentages = std::vector<double>(dof, 0);
    for(int i = 0; i < dof; i++){
        percentages[i] = ((double)num_keypoints[i] / (double)horizon) * 100;
    }
    return percentages;
}

void KeypointGenerator::ResetCache(){
    keypoints_computed = false;
}

// ----------------------------------------------------------------------------------------------
//                                  Legacy Code
// ----------------------------------------------------------------------------------------------
//void KeypointGenerator::GenerateKeyPointsAdaptive(const std::vector<MatrixXd> &trajec_profile) {
//    std::vector<int> full_row(dof, 0);
//
//    for(int i = 0; i < dof; i++){
//        full_row[i] = i;
//    }
//    keypoints.push_back(full_row);
//
//    int last_indices[dof];
//    for(int i = 0; i < dof; i++){
//        last_indices[i] = 0;
//        max_last_jerk[i] = trajec_profile[0](i, 0);
//        min_last_jerk[i] = trajec_profile[0](i, 0);
//    }
//
//    for(int t = 1; t < horizon - 1; t++){
//        std::vector<int> row;
//        for(int j = 0; j < dof; j++){
//            if((t - last_indices[j]) >= current_keypoint_method.min_N){
//                if(trajec_profile[t](j, 0) > current_keypoint_method.jerk_thresholds[j]){
//                    row.push_back(j);
//                    last_indices[j] = t;
//                }
//            }
//            if((t - last_indices[j]) >= current_keypoint_method.max_N){
//                row.push_back(j);
//                last_indices[j] = t;
//            }
//
//            // Update min and max values
//            if(trajec_profile[t](j, 0) > max_last_jerk[j]){
//                max_last_jerk[j] = trajec_profile[t](j, 0);
//            }
//
//            if(trajec_profile[t](j, 0) < min_last_jerk[j]){
//                min_last_jerk[j] = trajec_profile[t](j, 0);
//            }
//        }
//        keypoints.push_back(row);
//    }
//    keypoints.push_back(full_row);
//}

//void KeypointGenerator::GenerateKeypointsOrderOfImportance(const std::vector<MatrixXd> &trajectory_states,
//                                                           const std::vector<int> &num_keypoints){
//    // Generate jerk profile.
//    GenerateJerkProfile(trajectory_states);
//
//    std::vector<std::vector<int>> keypoints_per_dof(dof);
//
//    for(int i = 0; i < dof; i++){
//        std::vector<double> jerk_vals;
//        for(int t = 1; t < horizon - 2; t++) {
//            jerk_vals.push_back(jerk_profile[t](i, 0));
//        }
//
//        // Sort jerks in order of magnitude
//        std::vector<int> sorted_indices = SortIndices(jerk_vals, false);
//
//        // Have to push the first and last time indices
//        keypoints_per_dof[i].push_back(0);
//        keypoints_per_dof[i].push_back(horizon - 1);
//
//        // Minus 2 as we enforce first and last timestep
//        for (int k = 0; k < num_keypoints[i] - 2; k++) {
//            keypoints_per_dof[i].push_back(sorted_indices[k]);
//        }
//    }
//
//    //Print the keypoints per dof
////    for(int i = 0; i < dof; i++){
////        cout << "DOF " << i << ": ";
////        for(int j = 0; j < keypoints_per_dof[i].size(); j++){
////            cout << keypoints_per_dof[i][j] << " ";
////        }
////        cout << "\n";
////    }
//
//    // clear the previous keypoints
//    keypoints.clear();
//
//    // Construct keypoints per timestep
//    for(int i = 0; i < horizon; i++){
//        std::vector<int> row;
//        for(int j = 0; j < dof; j++){
//            // loop throguh keypoints_per_dof
//            for(int k = 0; k < keypoints_per_dof[j].size(); k++){
//                if(keypoints_per_dof[j][k] == i){
//                    row.push_back(j);
////                    keypoints_per_dof.erase(keypoints_per_dof.begin() + i);
//                    break;
//                }
//            }
//        }
//        keypoints.push_back(row);
//    }
//}

//std::vector<std::vector<int>> KeypointGenerator::GenerateKeyPointsIteratively(int horizon, std::vector<MatrixXd> trajectory_states,
//                                                                              std::vector<MatrixXd> &A, std::vector<MatrixXd> &B) {
//    int dof = trajectory_states[0].rows() / 2;
//
//    std::vector<std::vector<int>> keypoints;
//    bool bins_complete[dof];
//    std::vector<index_tuple> index_tuples;
//    int start_index = 0;
//    int end_index = horizon - 1;
//
//    // Initialise variables
//    for(int i = 0; i < dof; i++){
//        bins_complete[i] = false;
////        computed_keypoints.push_back(std::vector<int>());
//    }
//
//    // Resize the outer vector to 'dof'
//    computed_keypoints.resize(dof);
//
//    // Resize each inner vector to 'T' and initialize with 'false'
//    for (auto& innerVec : computed_keypoints) {
//        innerVec.resize(horizon, false);
//    }
//
//    for(int i = 0; i < horizon; i++){
//        keypoints.push_back(std::vector<int>());
//    }
//
//    // Loop through all dofs in the system
////    #pragma omp parallel for
//    for(int i = 0; i < dof; i++){
////        std::cout << "---------------------  Generating key points for dof --------------------------------- " << i << std::endl;
//        std::vector<index_tuple> list_of_indices_check;
//        index_tuple initial_tuple;
//        initial_tuple.start_index = start_index;
//        initial_tuple.end_index = end_index;
//        list_of_indices_check.push_back(initial_tuple);
//
//        std::vector<index_tuple> sub_list_indices;
//        std::vector<int> sub_list_with_midpoints;
//
//        while(!bins_complete[i]){
//            bool allChecksComplete = true;
//
//            for(int j = 0; j < list_of_indices_check.size(); j++) {
//
//                int midIndex = (list_of_indices_check[j].start_index + list_of_indices_check[j].end_index) / 2;
////                cout <<"dof: " << i <<  ": index tuple: " << list_of_indices_check[j].start_index << " " << list_of_indices_check[j].end_index << endl;
//                bool approximationGood = CheckDOFColumnError(list_of_indices_check[j], i, dof, A, B);
//
//                if (!approximationGood) {
//                    allChecksComplete = false;
//                    index_tuple tuple1;
//                    tuple1.start_index = list_of_indices_check[j].start_index;
//                    tuple1.end_index = midIndex;
//                    index_tuple tuple2;
//                    tuple2.start_index = midIndex;
//                    tuple2.end_index = list_of_indices_check[j].end_index;
//                    sub_list_indices.push_back(tuple1);
//                    sub_list_indices.push_back(tuple2);
//                }
//                else{
//                    sub_list_with_midpoints.push_back(list_of_indices_check[j].start_index);
//                    sub_list_with_midpoints.push_back(midIndex);
//                    sub_list_with_midpoints.push_back(list_of_indices_check[j].end_index);
//                }
//            }
//
//            if(allChecksComplete){
//                bins_complete[i] = true;
//                sub_list_with_midpoints.clear();
//            }
//
//            list_of_indices_check = sub_list_indices;
//            sub_list_indices.clear();
//        }
//    }
//
//    // Loop over the horizon
//    for(int i = 0; i < horizon; i++){
//        // Loop over the dofs
//        for(int j = 0; j < dof; j++){
//            if(computed_keypoints[j][i]){
//                keypoints[i].push_back(j);
//            }
//        }
//    }
//
//    // Sort list into order
//    for(int i = 0; i < horizon; i++){
//        std::sort(keypoints[i].begin(), keypoints[i].end());
//    }
//
//    // Remove duplicates
//    for(int i = 0; i < horizon; i++){
//        keypoints[i].erase(std::unique(keypoints[i].begin(), keypoints[i].end()), keypoints[i].end());
//    }
//
//    return keypoints;
//}
//
//bool KeypointGenerator::CheckDOFColumnError(index_tuple indices, int dof_index, int num_dofs,
//                                            std::vector<MatrixXd> &A, std::vector<MatrixXd> &B) {
//    int state_vector_size = num_dofs * 2;
//
//    // The two columns of the "A" matrix we will compare (position, velocity) for that dof to evaluate our approximation
//    MatrixXd mid_columns_approximated[2];
//    for(int i = 0; i < 2; i++){
//        mid_columns_approximated[i] = MatrixXd::Zero(state_vector_size, 1);
//    }
//
//    // Middle index in trajectory between start and end index passed from "indices" struct
//    int mid_index = (indices.start_index + indices.end_index) / 2;
//    if((indices.end_index - indices.start_index) <= current_keypoint_method.min_N){
//        return true;
//    }
//
//    MatrixXd blank1, blank2, blank3, blank4;
//
//    bool start_index_computed = false;
//    bool mid_index_computed = false;
//    bool end_index_computed = false;
//
//    if(computed_keypoints[dof_index][indices.start_index]){
//        start_index_computed = true;
//    }
//
//    if(computed_keypoints[dof_index][mid_index]){
//        mid_index_computed = true;
//    }
//
//    if(computed_keypoints[dof_index][indices.end_index]){
//        end_index_computed = true;
//    }
//
//    std::vector<int> cols;
//    cols.push_back(dof_index);
//
//    // Gets thread id so we can make sure we use different data structure for F.D computations
//    int tid = omp_get_thread_num();
//
//    if(!start_index_computed){
//        differentiator->DynamicsDerivatives(A[indices.start_index], B[indices.start_index], cols,
//                                            indices.start_index, tid, true, 1e-6);
//        computed_keypoints[dof_index][indices.start_index] = true;
//    }
//
//    if(!mid_index_computed){
//        differentiator->DynamicsDerivatives(A[mid_index], B[mid_index], cols,
//                                            mid_index, tid, true, 1e-6);
//        computed_keypoints[dof_index][mid_index] = true;
//    }
//
//    if(!end_index_computed){
//        differentiator->DynamicsDerivatives(A[indices.end_index], B[indices.end_index], cols,
//                                            indices.end_index, tid, true, 1e-6);
//        computed_keypoints[dof_index][indices.end_index] = true;
//    }
//
//    mid_columns_approximated[0] = (A[indices.start_index].block(0, dof_index, num_dofs * 2, 1) + A[indices.end_index].block(0, dof_index, num_dofs * 2, 1)) / 2;
//    mid_columns_approximated[1] = (A[indices.start_index].block(0, dof_index + num_dofs, num_dofs * 2, 1) + A[indices.end_index].block(0, dof_index + num_dofs, num_dofs * 2, 1)) / 2;
//
//    double error_sum = 0.0f;
//    int counter = 0;
//
//    for(int i = 0; i < 2; i++){
//        int A_col_indices[2] = {dof_index, dof_index + num_dofs};
//        for(int j = num_dofs; j < num_dofs*2; j++){
//            double square_difference = pow((A[mid_index](j, A_col_indices[i]) - mid_columns_approximated[i](j, 0)), 2);
//
//            counter++;
//            error_sum += square_difference;
//        }
//    }
//
//    double average_error;
//    if(counter > 0){
//        average_error = error_sum / counter;
//    }
//    else{
//        average_error = 0.0f;
//    }
//
////    if(dofIndex == 0){
////        cout << "average error: " << average_error << "\n";
////    }
//
//    if(average_error < current_keypoint_method.iterative_error_threshold){
//        return true;
//    }
//    return false;
//}
//
//void KeypointGenerator::GenerateKeyPointsVelocityChange(const std::vector<MatrixXd> &velocity_profile) {
//
//    std::vector<int> full_row(dof, 0);
//
//    for(int i = 0; i < dof; i++){
//        full_row[i] = i;
//    }
//    keypoints.push_back(full_row);
//
//    // Keeps track of interval from last keypoint for this dof
//    std::vector<int> last_keypoint_counter = std::vector<int>(dof, 0);
//    std::vector<double> last_vel_value = std::vector<double>(dof, 0);
//    std::vector<double> last_vel_direction = std::vector<double>(dof, 0);
//
//    for(int i = 0; i < dof; i++){
////        last_vel_value[i] = velocity_profile[0](i, 0);
//        last_vel_value[i] = 0.0;
//
//        min_last_velocity[i] = velocity_profile[0](i, 0);
//        max_last_velocity[i] = velocity_profile[0](i, 0);
//    }
//
//    // Loop over the horizon
//    for(int t = 1; t < horizon; t++){
//        std::vector<int> row;
//
//        // Loop over the velocity dofs
//        for(int i = 0; i < dof; i++){
//
//            last_keypoint_counter[i]++;
//            double current_vel_direction = velocity_profile[t](i, 0) - velocity_profile[t - 1](i, 0);
////            double current_vel_change_since_last_keypoint = velocity_profile[t](i, 0) - last_vel_value[i];
//            last_vel_value[i] += abs(velocity_profile[t](i, 0));
//
//            // If the vel change is above the required threshold
//            if(last_keypoint_counter[i] >= current_keypoint_method.min_N){
//                if(abs(last_vel_value[i]) > current_keypoint_method.velocity_change_thresholds[i]){
//                    row.push_back(i);
////                    last_vel_value[i] = velocity_profile[t](i, 0);
//                    last_vel_value[i] = 0.0;
//                    last_keypoint_counter[i] = 0;
//                    continue;
//                }
//            }
//
//            // If the interval is greater than min_N
//            if(last_keypoint_counter[i] >= current_keypoint_method.min_N){
//                // If the direction of the velocity has changed
//                if(current_vel_direction * last_vel_direction[i] < 0){
//                    row.push_back(i);
////                    last_vel_value[i] = velocity_profile[t](i, 0);
//                    last_vel_value[i] = 0.0;
//                    last_keypoint_counter[i] = 0;
//                    continue;
//                }
//            }
//            else{
//                last_vel_direction[i] = current_vel_direction;
//            }
//
//            // If interval is greater than max_N
//            if(last_keypoint_counter[i] >= current_keypoint_method.max_N){
//                row.push_back(i);
////                last_vel_value[i] = velocity_profile[t](i, 0);
//                last_vel_value[i] = 0.0;
//                last_keypoint_counter[i] = 0;
//                continue;
//            }
//
//            // Update min and max velocities
//            if(velocity_profile[t](i, 0) < min_last_velocity[i]){
//                min_last_velocity[i] = velocity_profile[t](i, 0);
//            }
//
//            if(velocity_profile[t](i, 0) > max_last_velocity[i]){
//                max_last_velocity[i] = velocity_profile[t](i, 0);
//            }
//        }
//
//        keypoints.push_back(row);
//    }
//
//    // Enforce last keypoint for all dofs at horizonLength - 1
//    for(int i = 0; i < dof; i++){
//        keypoints[horizon - 1].push_back(i);
//    }
//}
//
//void KeypointGenerator::GenerateJerkProfile(const std::vector<MatrixXd> &trajectory_states){
//
//    MatrixXd jerk(dof, 1);
//
//    MatrixXd state1(trajectory_states[0].rows(), 1);
//    MatrixXd state2(trajectory_states[0].rows(), 1);
//    MatrixXd state3(trajectory_states[0].rows(), 1);
//
//    MatrixXd accell1(dof*2, 1);
//    MatrixXd accell2(dof*2, 1);
//
//    for(int t = 0; t < horizon - 2; t++){
//        state1 = trajectory_states[t];
//        state2 = trajectory_states[t + 1];
//        state3 = trajectory_states[t + 2];
//
//        accell1 = (state2 - state1) / physics_simulator->ReturnModelTimeStep();
//        accell2 = (state3 - state2) / physics_simulator->ReturnModelTimeStep();
//
//        for(int j = 0; j < dof; j++){
//            jerk(j, 0) = abs((accell2(j+dof, 0) - accell1(j+dof, 0)) / physics_simulator->ReturnModelTimeStep());
//        }
//
//        jerk_profile[t] = jerk;
//    }
//
//    // Set last two time-steps to zero
//    for(int i = 0; i < dof; i++){
//        jerk_profile[horizon - 2](i, 0) = 0;
//        jerk_profile[horizon - 1](i, 0) = 0;
//    }
//}
//
//std::vector<MatrixXd> KeypointGenerator::GenerateAccellerationProfile(int horizon, std::vector<MatrixXd> trajectory_states) {
//    int dof = trajectory_states[0].rows() / 2;
//    MatrixXd accel(dof, 1);
//
//    MatrixXd state1(trajectory_states[0].rows(), 1);
//    MatrixXd state2(trajectory_states[0].rows(), 1);
//
//    std::vector<MatrixXd> accelleration_profile;
//
//    for(int i = 0; i < horizon - 1; i++){
//        state1 = trajectory_states[i];
//        state2 = trajectory_states[i + 1];
//
//        MatrixXd accell_states = state2 - state1;
//
//        for(int j = 0; j < dof; j++){
//            accel(j, 0) = accell_states(j + dof, 0);
//        }
//
//        accelleration_profile.push_back(accel);
//    }
//
//    return accelleration_profile;
//}
//
//void KeypointGenerator::GenerateVelocityProfile(const std::vector<MatrixXd> &trajectory_states) {
//    int dof = trajectory_states[0].rows() / 2;
//
//    MatrixXd velocities(dof, 1);
//
//    for(int t = 0; t < horizon; t++){
//        for(int i = 0; i < dof; i++){
//            velocities(i, 0) = trajectory_states[t](i+dof, 0);
//        }
//        velocity_profile[t] = velocities;
//    }
//}
//
//void KeypointGenerator::AdjustKeyPointMethod(double expected, double actual,
//                                             std::vector<MatrixXd> &trajectory_states,
//                                             std::vector<double> &dof_importances){
//
//
//    // If we are not in auto-adjust mode, then return
//    if(!current_keypoint_method.auto_adjust){
//        return;
//    }
//
//    // Compute lower limit for number of key-points, based on the max_N
//    int lower_lim_num_derivs = ceil((double)horizon / (double)current_keypoint_method.max_N) + 1;
//
//    std::vector<int> desired_num_keypoints = std::vector<int>(dof);
//    std::vector<double> desired_derivative_percentages = std::vector<double>(dof);
//
//    // New desired percentages
//
////    std::vector<int> desired_derivative_nums = std::vector<int>(dof, 0);
//
//    // Print last num keypoints
////    cout << "Last num keypoints: ";
////    for(int i = 0; i < dof; i++){
////        cout << last_num_keypoints[i] << " ";
////    }
////    cout << "\n";
////
////    cout << "last percentages: ";
////    for(int i = 0; i < dof; i++){
////        cout << last_percentages[i] << " ";
////    }
////    cout << "\n";
//
//    // If the last optimisation decreased the cost
//    desired_derivative_percentages = DesiredPercentageDerivs(expected, actual, dof_importances);
//
////    std::cout << "desired derivative percentages: ";
////    for(int i = 0; i < dof; i++){
////        std::cout << desired_derivative_percentages[i] << " ";
////    }
////    std::cout << std::endl;
//
//    // Convert percentages to number of key-points
//    desired_num_keypoints = ConvertPercentagesToNumKeypoints(desired_derivative_percentages);
//
//    // Enforce minimum and maximum number of key-points
//    for(int i = 0; i < dof; i++){
//        if(desired_num_keypoints[i] < lower_lim_num_derivs){
//            desired_num_keypoints[i] = lower_lim_num_derivs;
//        }
//
//        if(desired_num_keypoints[i] > horizon){
//            desired_num_keypoints[i] = horizon;
//        }
//    }
//
////    std::cout << "last percentages: ";
////    for(int i = 0; i < dof; i++){
////        std::cout << last_percentages[i] << " ";
////
////    }
////    std::cout << std::endl;
////
////    std::cout << "desired percentages: ";
////    for(int i = 0; i < dof; i++){
////        std::cout << desired_derivative_percentages[i] << " ";
////    }
////    std::cout << std::endl;
//
//    AutoAdjustKeypointParameters(trajectory_states, desired_num_keypoints, 3);
//}
//
//std::vector<double> KeypointGenerator::DesiredPercentageDerivs(double expected, double actual,
//                                                               std::vector<double> &dof_importances){
//
//    std::vector<double> desired_derivative_percentages = std::vector<double>(dof);
//
//    double surprise = actual / expected;
////    std:: cout << "actual was: " << actual << " expected was: " << expected << "surprise was: " << surprise << std::endl;
//
//    // If we has some cost reduction
//    if(actual > 0){
//        // Make the key-points greedier
//
//        // When surprise is low, dont update
//        double raw_adjust_factor;
//        if(surprise < surprise_lower){
////            std::cout << "surprise was low" << std::endl;
//            raw_adjust_factor = -2 - pow(expected, 2);
//
//            if(raw_adjust_factor < -5){
//                raw_adjust_factor = -5;
//            }
//        }
//            // Lets scale our greediness depending on how much surprise we received
//        else{
//            // This might need caps on it.
//            raw_adjust_factor = 3 * pow(surprise, 2) + 2;
//        }
//
//        // Cap the adjust factor
//        if(raw_adjust_factor > 5){
//            raw_adjust_factor = 5;
//        }
//
////        std::cout << "raw adjust factor  " << raw_adjust_factor << std::endl;
//
//        for(int i = 0; i < dof; i++){
//
//            // Take into account the dof importances, if a dof is very important, we want to be less greedy
//            // If a dof is not important, we want to be more greedy
//            double adjust_factor;
//
//            if(dof_importances[i] == 0.0){
//                adjust_factor = raw_adjust_factor;
//            }
//            else{
//                adjust_factor = raw_adjust_factor * (1.0 / dof_importances[i]);
//            }
//            desired_derivative_percentages[i] = last_percentages[i] - adjust_factor;
//        }
//    }
//        // If we had no cost reduction
//    else{
//        // Make the key-points less greedy
//        for(int i = 0; i < dof; i++) {
//
//            // TODO(DMackRus) we might need to take into acount the old cost also.
//            double raw_adjust_factor = pow(expected, 2);
//
//            if(raw_adjust_factor > 5){
//                raw_adjust_factor = 5;
//            }
//
//            double adjust_factor = raw_adjust_factor * dof_importances[i];
//
//            desired_derivative_percentages[i] = last_percentages[i] + adjust_factor;
//        }
//    }
//
//    return desired_derivative_percentages;
//}
//
//void KeypointGenerator::AutoAdjustKeypointParameters(const std::vector<MatrixXd> &trajectory_states,
//                                                     const std::vector<int> &desired_num_keypoints, int num_iterations){
//
//    std::vector<double> dof_percentages;
//    std::vector<MatrixXd> empty;
//
////    std::cout << "desired derivs: ";
////    for(int i = 0; i < dof; i++){
////        std::cout << desired_num_keypoints[i] << " ";
////    }
////    std::cout << std::endl;
//
//    GenerateKeypointsOrderOfImportance(trajectory_states, desired_num_keypoints);
//    UpdateLastPercentageDerivatives(keypoints);
//
////    std::cout << "actual derivs: ";
////    for(int i = 0; i < dof; i++){
////        std::cout << last_num_keypoints[i] << " ";
////    }
////    std::cout << std::endl;
////
////    std::cout << "new percentages: ";
////    for(int i = 0; i < dof; i++){
////        std::cout << last_percentages[i] << " ";
////    }
////    std::cout << std::endl;
//
////    for(int i = 0; i < keypoints.size(); i++){
////        cout << "timestep " << i << ": ";
////        for(int j = 0; j < keypoints[i].size(); j++){
////            cout << keypoints[i][j] << " ";
////        }
////        cout << "\n";
////    }
//
//    // Prevents recomputation for next iteration as we have already adjusted.
//    keypoints_computed = true;
//}

//    else if(current_keypoint_method.name == "adaptive_jerk"){
//        auto start_jerk = std::chrono::high_resolution_clock::now();
//        GenerateJerkProfile(trajectory_states);
////        std::cout << "Jerk profile generation time: " << std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start_jerk).count() / 1000.0f << "ms\n";
//        GenerateKeyPointsAdaptive(jerk_profile);
//    }
//    else if(current_keypoint_method.name == "adaptive_accel"){
//        std::vector<MatrixXd> acceleration_profile = GenerateAccellerationProfile(horizon, trajectory_states);
//        GenerateKeyPointsAdaptive(acceleration_profile);
//    }
//    else if(current_keypoint_method.name == "iterative_error"){
//        computed_keypoints.clear();
//        physics_simulator->InitModelForFiniteDifferencing();
//        keypoints = GenerateKeyPointsIteratively(horizon, trajectory_states, A, B);
//        physics_simulator->ResetModelAfterFiniteDifferencing();
//
//    }
//    else if(current_keypoint_method.name == "velocity_change"){
//        GenerateVelocityProfile(trajectory_states);
//        GenerateKeyPointsVelocityChange(velocity_profile);
//    }