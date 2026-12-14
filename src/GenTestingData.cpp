#include "GenTestingData.h"

std::shared_ptr<ModelTranslator> activeModelTranslator;
std::shared_ptr<Differentiator> activeDifferentiator;
std::shared_ptr<Optimiser> activeOptimiser;
std::shared_ptr<iLQR> iLQROptimiser;
std::shared_ptr<SCVX> SCVXOptimiser;
std::shared_ptr<Visualiser> activeVisualiser;
std::shared_ptr<FileHandler> yamlReader;

int assign_task(std::string task){
    if(task == "acrobot"){
        std::shared_ptr<Acrobot> myAcrobot = std::make_shared<Acrobot>();
        activeModelTranslator = myAcrobot;
    }
    // else if(task == "reaching"){
    //     std::shared_ptr<LWRReaching> myReaching = std::make_shared<LWRReaching>();
    //     activeModelTranslator = myReaching;
    // }
    else if(task == "pushing_no_clutter"){
        std::shared_ptr<TwoDPushing> myTwoDPushing = std::make_shared<TwoDPushing>(noClutter);
        activeModelTranslator = myTwoDPushing;
    }
    else if(task == "pushing_low_clutter"){
        std::shared_ptr<TwoDPushing> myTwoDPushing = std::make_shared<TwoDPushing>(lowClutter);
        activeModelTranslator = myTwoDPushing;
    }
    else if(task == "pushing_moderate_clutter"){
        std::shared_ptr<TwoDPushing> myTwoDPushing = std::make_shared<TwoDPushing>(heavyClutter);
        activeModelTranslator = myTwoDPushing;
    }
    else if(task == "pushing_moderate_clutter_constrained"){
        std::shared_ptr<TwoDPushing> myTwoDPushing = std::make_shared<TwoDPushing>(constrainedClutter);
        activeModelTranslator = myTwoDPushing;
    }
    else if(task == "place_low_clutter"){
        std::shared_ptr<PlaceObject> my_place_object = std::make_shared<PlaceObject>("end_effector", "goal", lowClutter);
        activeModelTranslator = my_place_object;
    }
    else if(task == "place_heavy_clutter"){
        std::shared_ptr<PlaceObject> my_place_object = std::make_shared<PlaceObject>("end_effector", "goal", heavyClutter);
        activeModelTranslator = my_place_object;
    }
    else if(task == "3D_pushing"){
        std::shared_ptr<ThreeDPushing> myThreeDPushing = std::make_shared<ThreeDPushing>();
        activeModelTranslator = myThreeDPushing;
    }
    else if(task == "box_push_toppling"){
        cout << "not implemented task yet " << endl;
        return EXIT_FAILURE;
    }
    else if(task == "walker_walk"){
        std::shared_ptr<walker> myLocomotion = std::make_shared<walker>(PLANE, WALK);
        activeModelTranslator = myLocomotion;
    }
    else if(task == "walker_run"){
        std::shared_ptr<walker> myLocomotion = std::make_shared<walker>(UNEVEN, RUN);
        activeModelTranslator = myLocomotion;
    }
    else if(task == "walker_uneven"){
        std::shared_ptr<walker> myLocomotion = std::make_shared<walker>(UNEVEN, WALK);
        activeModelTranslator = myLocomotion;
    }
    else if(task == "anyMal"){
        std::shared_ptr<anyMal> my_anyMal = std::make_shared<anyMal>();
        activeModelTranslator = my_anyMal;
    }
    else if(task == "bimanual_pickup"){
        std::shared_ptr<BimanualPickup> my_bimanual_pickup = std::make_shared<BimanualPickup>();
        activeModelTranslator = my_bimanual_pickup;
    }
    else if(task == "box_sweep"){
        std::shared_ptr<BoxSweep> myBoxSweep = std::make_shared<BoxSweep>();
        activeModelTranslator = myBoxSweep;
    }
    else if(task == "impact_large_box"){
        std::shared_ptr<ImpactLargeBox> my_impact_large_box = std::make_shared<ImpactLargeBox>();
        activeModelTranslator = my_impact_large_box;
    }
    else if(task == "piston_block"){
        std::shared_ptr<PistonBlock> my_piston_block = std::make_shared<PistonBlock>();
        activeModelTranslator = my_piston_block;
    }
    else if(task == "humanoid"){
        std::shared_ptr<Humanoid> my_humanoid = std::make_shared<Humanoid>();
        activeModelTranslator = my_humanoid;
    }
    else{
        std::cout << "invalid scene selected, " << task << " does not exist" << std::endl;
    }
    return EXIT_SUCCESS;
}

int main(int argc, char **argv){

    // Minimum Expected arguments
    // 1. Program name
    // 2. run_mode
    // 3. task_name
    // 4. Optimiser
    if(argc < 3){
        std::cout << "Insufficient arguments, intended usage is {program name} {run_mode} {task_name}" << endl;
        return EXIT_FAILURE;
    }

    std::string run_mode = argv[1];
    std::string task_name = argv[2];
    std::string optimizer_name = argv[3];

    if(assign_task(task_name) == EXIT_FAILURE){
        std::cout << "Task specified does not exist \n";
        return EXIT_FAILURE;
    }

    int opt_horizon = activeModelTranslator->openloop_horizon;

    yamlReader = std::make_shared<FileHandler>();
    activeDifferentiator = std::make_shared<Differentiator>(activeModelTranslator, activeModelTranslator->MuJoCo_helper);
    activeModelTranslator->MuJoCo_helper->AppendSystemStateToEnd(activeModelTranslator->MuJoCo_helper->master_reset_data);
    activeVisualiser = std::make_shared<Visualiser>(activeModelTranslator, true);
    iLQROptimiser = std::make_shared<iLQR>(activeModelTranslator,
                                           activeModelTranslator->MuJoCo_helper,
                                           activeDifferentiator,
                                           opt_horizon, activeVisualiser, yamlReader);
    SCVXOptimiser = std::make_shared<SCVX>(activeModelTranslator,
                                              activeModelTranslator->MuJoCo_helper,
                                             activeDifferentiator,
                                             opt_horizon, activeVisualiser, yamlReader);

    if(optimizer_name == "iLQR"){
        activeOptimiser = iLQROptimiser;
    }
    else if (optimizer_name == "SCVX"){
        activeOptimiser = SCVXOptimiser;
    }
    else {
        std::cerr << "Invalid optimizer selection \n";
        return EXIT_FAILURE;
    }

//    yamlReader->ReadSettingsFile("/generalConfigs/" + config_file_name + ".yaml");

    if(run_mode == "Generate_openloop_data"){
        GenTestingData myTestingObject(activeOptimiser, activeModelTranslator,
                                       activeDifferentiator, activeVisualiser, yamlReader);
        int task_horizon = activeModelTranslator->openloop_horizon;
        return myTestingObject.GenDataOpenLoopMultipleMethods(task_horizon);
    }
    if(run_mode == "Generate_asynchronus_mpc_data"){
        GenTestingData myTestingObject(activeOptimiser, activeModelTranslator,
                                       activeDifferentiator, activeVisualiser, yamlReader);

        int task_horizon = activeModelTranslator->MPC_horizon;
        int task_timeout = 2000;
        int re_add_dofs;
        double K_threshold;

//        if(argc > 2){
//            task_horizon = std::atoi(argv[2]);
//        }

        if(argc > 3){
            task_timeout = std::atoi(argv[3]);
        }

        if(argc > 4){
            re_add_dofs = std::atoi(argv[4]);
            K_threshold = std::atof(argv[5]);

            myTestingObject.SetParamsiLQR_SVR(re_add_dofs, K_threshold);
            std::cout << "set optimiser parameters \n";
        }

        return myTestingObject.GenDataAsyncMPC(task_horizon, task_timeout);
    }

    if(run_mode == "Generate_syncronus_mpc_data"){
        GenTestingData myTestingObject(activeOptimiser, activeModelTranslator,
                                       activeDifferentiator, activeVisualiser, yamlReader);

        int task_timeout = 1500;

        if(argc > 2){
            task_timeout = std::atoi(argv[2]);
        }

        return myTestingObject.GenDataMPCHorizons(task_timeout);
    }

    if(run_mode == "Generate_dynamics_data"){
        GenTestingData myTestingObject(iLQROptimiser, activeModelTranslator,
                                       activeDifferentiator, activeVisualiser, yamlReader);

        return myTestingObject.GenerateDynamicsDerivsData(100, 4);
    }

    if(run_mode == "Generate_test_scenes"){
        GenTestingData myTestingObject(iLQROptimiser, activeModelTranslator,
                                       activeDifferentiator, activeVisualiser, yamlReader);

        return myTestingObject.GenerateTestScenes(100);
    }

    if(run_mode == "Analyse_toy_contact"){
        GenTestingData myTestingObject(activeOptimiser, activeModelTranslator,
                                       activeDifferentiator, activeVisualiser, yamlReader);

        int task_horizon = activeModelTranslator->openloop_horizon;

        return myTestingObject.AnalyseToyContact(task_horizon);
    }

    if(run_mode == "Analyse_toy_contact_keypoints"){
        GenTestingData myTestingObject(activeOptimiser, activeModelTranslator,
                                       activeDifferentiator, activeVisualiser, yamlReader);

        int task_horizon = activeModelTranslator->openloop_horizon;

        return myTestingObject.AnalyseToyContactKeypoints(task_horizon);
    }

    return EXIT_SUCCESS;

}

GenTestingData::GenTestingData(std::shared_ptr<Optimiser> optimiser_,
                               std::shared_ptr<ModelTranslator> activeModelTranslator_,
                               std::shared_ptr<Differentiator> activeDifferentiator_,
                               std::shared_ptr<Visualiser> activeVisualiser_,
                               std::shared_ptr<FileHandler> yamlReader_) {

    optimiser = optimiser_;
    activeModelTranslator = activeModelTranslator_;
    activeDifferentiator = activeDifferentiator_;
    activeVisualiser = activeVisualiser_;
    yamlReader = yamlReader_;

    activeDifferentiator = activeDifferentiator_;
}

int GenTestingData::GenDataOpenLoopMultipleMethods(int task_horizon){
    int tests_fine = EXIT_SUCCESS;
    int this_test_fine = EXIT_SUCCESS;

    int num_trials = 100;
    int min_iterations = 4;
    int max_iterations = 10;

    // Keypoint methods to be tested
    std::vector<std::string> keypoint_method_names = {"contact_adaptive_maxN", "contact_adaptive_maxN",
                                                    "set_interval", "set_interval", "set_interval",
                                                      "contact_change", "contact_change_dyn"};
    std::vector<int> keypoint_method_min_N = {1, 1, 1, 5, 1000, 1, 1};
    std::vector<int> keypoint_method_max_N = {100, 100, 1, 1, 1, 1, 1};
    std::vector<int> maxNContact = {1, 2, 1, 1, 1, 1, 1};

    assert(keypoint_method_names.size() == keypoint_method_min_N.size());
    assert(keypoint_method_names.size() == keypoint_method_max_N.size());
    assert(keypoint_method_names.size() == maxNContact.size());
    // asserts are compiled out in Release builds, so check at runtime too
    if(keypoint_method_min_N.size() != keypoint_method_names.size() ||
       keypoint_method_max_N.size() != keypoint_method_names.size() ||
       maxNContact.size() != keypoint_method_names.size()){
        std::cerr << "GenDataOpenLoopMultipleMethods: keypoint method parameter vectors have different lengths\n";
        return EXIT_FAILURE;
    }

    keypoint_method keypoint_method = optimiser->ReturnCurrentKeypointMethod();

    for(size_t i = 0; i < keypoint_method_names.size(); i++) {
        keypoint_method.name = keypoint_method_names[i];
        keypoint_method.min_N = keypoint_method_min_N[i];
        keypoint_method.max_N = keypoint_method_max_N[i];
        keypoint_method.max_N_contact = maxNContact[i];

        // Set the keypoint method
        optimiser->SetCurrentKeypointMethod(keypoint_method);

        // Print name of key-point method
        std::cout << "---------------------------------------------------- \n";
        std::cout << "Starting key-point tests for method: " << keypoint_method.name << " with min_N: " << keypoint_method.min_N << ", maxN: " << keypoint_method.max_N << "\n";
        std::cout << "----------------------------------------------------- \n";

        // iLQR tests
        if(1){
            this_test_fine = GenDataOpenloopOptimisation(task_horizon, num_trials, min_iterations, max_iterations);
        }
        // SCVX tests
        else{
            this_test_fine = GenDataOpenLoopSCVX(task_horizon, num_trials, min_iterations, max_iterations);
        }


        if(this_test_fine != EXIT_SUCCESS){
            tests_fine = this_test_fine;
        }
        
    }

    return tests_fine;
}

int GenTestingData::GenDataOpenLoopSCVX(int task_horizon, int num_trials, int min_iterations, int max_iterations){
    std::cout << "Beginning testing openloop optimisation for " << activeModelTranslator->model_name << std::endl;

    // ------------------ Data we want to save ----------------------
    // Individual trajectory information, including;
    // New cost, iteration time, dofs, % derivs, time derivs, time QP, time FP

    // Summary file over all N trajectories, with:
    // Cost reduction, optimisation time, num iterations, avg dofs, avg %derivs, avg time derivs, avg time QP, avg time FP

    // Create the file directory root path dynamically
    std::string scvx_name = "openloop_" + std::to_string(min_iterations) + "_" + std::to_string(max_iterations);
    std::string method_directory = CreateTestName(scvx_name, min_iterations, max_iterations);

    // ------------------------- data storage -------------------------------------
    std::vector<double> cost_reductions;
    std::vector<double> final_costs;
    std::vector<double> optimisation_times;
    std::vector<int>    num_iterations;
    std::vector<double> avg_num_dofs;
    std::vector<double> avg_percent_derivs;
    std::vector<double> total_time_derivs;
    std::vector<double> total_time_keypoint_generation;
    std::vector<double> total_time_FD;
    std::vector<double> total_time_interpolation;
    std::vector<double> total_time_residuals;
    std::vector<double> total_time_qp;
    std::vector<double> total_time_fp;
    // -----------------------------------------------------------------------------

    auto startTimer = std::chrono::high_resolution_clock::now();
    optimiser->verbose_output = true;

    for (int i = 0; i < num_trials; i++) {
        std::cout << "trial: " << i << "\n";

        // Reset internal optimisation data and clear key-points cache
        optimiser->Reset();
        optimiser->keypoint_generator->ResetCache();

        // Load the task from CSV file
        yamlReader->LoadTaskFromFile(activeModelTranslator->model_name, i, activeModelTranslator->full_state_vector, activeModelTranslator->residual_list);

        // Reset state vector (only really applicable for iLQR_SVR method)
        activeModelTranslator->ResetSVR();
        activeModelTranslator->InitialiseSystemToStartState(activeModelTranslator->MuJoCo_helper->master_reset_data);

        // Setup mj data objects
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);

        mj_step(activeModelTranslator->MuJoCo_helper->model, activeModelTranslator->MuJoCo_helper->master_reset_data);

        if (!activeModelTranslator->MuJoCo_helper->CheckIfDataIndexExists(0)) {
            activeModelTranslator->MuJoCo_helper->AppendSystemStateToEnd(
                    activeModelTranslator->MuJoCo_helper->master_reset_data);
        }

        // Perform any setup controls for this task
        std::vector<MatrixXd> initSetupControls = activeModelTranslator->CreateInitSetupControls(1000);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->master_reset_data,
                                                              activeModelTranslator->MuJoCo_helper->main_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);

        // Create init optimisation controls
        std::vector<MatrixXd> init_opt_controls = activeModelTranslator->CreateInitOptimisationControls(task_horizon);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(
                activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0],
                activeModelTranslator->MuJoCo_helper->master_reset_data);

        // Optimiser the trajectory - reset any settings specific to SCVX first
        // TODO - reset trust region radius
        optimiser->ResetParams();
        std::vector<MatrixXd> optimised_controls = optimiser->Optimise(
                activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], init_opt_controls, max_iterations, min_iterations,
                task_horizon);

        // --------- Save trial specific information to a folder labelled as trial number --------
        std::string trial_directory = method_directory + "/" + std::to_string(i);
        if (!std::filesystem::exists(trial_directory)) {
            std::filesystem::create_directories(trial_directory);
        }

        std::string filename = trial_directory + "/summary.csv";

        ofstream file_output;
        file_output.open(filename);

        // Make header
        file_output << "Iteration" << "," << "Cost" << "," << "Cost reduction" << "," << "time (ms)" << std::endl;

        // Loop through rows
        for(int j = 0; j < optimiser->num_iterations; j++){
            file_output << j << "," << optimiser->cost_after_iteration[j] << ",";
            file_output << optimiser->cost_reduction_after_iteration[j] << "," << optimiser->time_after_iteration_ms[j] << std::endl;
        }

        file_output.close();

        // ------------------------- Update the data storages -------------------------------------
        cost_reductions.push_back(optimiser->cost_reduction);
        final_costs.push_back(optimiser->new_cost);
        optimisation_times.push_back(optimiser->opt_time_ms);
        num_iterations.push_back(optimiser->num_iterations);
        avg_num_dofs.push_back(optimiser->avg_dofs);
        avg_percent_derivs.push_back(optimiser->avg_percent_derivs);
        total_time_keypoint_generation.push_back(std::accumulate(optimiser->time_keypoints_ms.begin(), optimiser->time_keypoints_ms.end(), 0.0));
        total_time_FD.push_back(std::accumulate(optimiser->time_FD_derivs_ms.begin(), optimiser->time_FD_derivs_ms.end(), 0.0));
        total_time_interpolation.push_back(std::accumulate(optimiser->time_interpolation_ms.begin(), optimiser->time_interpolation_ms.end(), 0.0));
        total_time_residuals.push_back(std::accumulate(optimiser->time_cost_derivs_ms.begin(), optimiser->time_cost_derivs_ms.end(), 0.0));
        total_time_derivs.push_back(std::accumulate(optimiser->time_get_derivs_ms.begin(), optimiser->time_get_derivs_ms.end(), 0.0));
        // TODO - create a timing variable for QP in optimizer base class?
        total_time_qp.push_back(std::accumulate(optimiser->time_qp_ms.begin(), optimiser->time_qp_ms.end(), 0.0));
        total_time_fp.push_back(std::accumulate(optimiser->time_forwardsPass_ms.begin(), optimiser->time_forwardsPass_ms.end(), 0.0));
    }

    // ----------------------- Save data to file -------------------------------------
    std::string filename = method_directory + "/summary.csv";

    ofstream file_output;
    file_output.open(filename);

    // Make header
    file_output << "Cost reduction" << "," << "Final cost" << "," << "Optimisation time (ms)" << "," << "Number iterations" << ",";
    file_output << "Average num dofs" << "," << "Average percent derivs" << "," << "Total time derivs (ms)" << ",";
    file_output << "Total time keypoints (ms)" << "," << "Total time FD (ms)" << "," << "Total time interpolation (ms)" << ",";
    file_output << "Total time cost derivs (ms)" << "," << "Total time QP (ms)" << "," << "Total time FP (ms)" << std::endl;

    // Loop through rows
    for(int i = 0; i < cost_reductions.size(); i++){
        file_output << cost_reductions[i] << "," << final_costs[i] << "," << optimisation_times[i] << "," << num_iterations[i] << ",";
        file_output << avg_num_dofs[i] << "," << avg_percent_derivs[i] << "," << total_time_derivs[i] << ",";
        file_output << total_time_keypoint_generation[i] << "," << total_time_FD[i] << ",";
        file_output << total_time_interpolation[i] << "," << total_time_residuals[i] << ",";
        file_output << total_time_qp[i] << "," << total_time_fp[i] << std::endl;
    }

    file_output.close();

    SaveTestSummaryData(optimiser->activeKeyPointMethod, task_horizon,
                        controls_noise, optimiser->ReturnName(),
                        method_directory);

    return EXIT_SUCCESS;
}

int GenTestingData::GenDataOpenloopOptimisation(int task_horizon, int num_trials, int min_iterations, int max_iterations){
    std::cout << "begining testing openloop optimisation for " << activeModelTranslator->model_name << std::endl;
    std::cout << "optimisation horizon is: " << task_horizon << std::endl;

    // --------------------------- Data we want to save ------------------------------
    // Individual trajectory information, including;
    // New cost, iteration time, dofs, % derivs, time derivs, time bp, time fp

    // Summary file over all N trajectories, with:
    // Cost reduction, optimisation time, num iterations, avg dofs, avg %derivs, avg time derivs, avg time bp, avg time fp

    // Create the file directory root path dynamically
    std::string openloop_name = "openloop_" + std::to_string(min_iterations) + "_" + std::to_string(max_iterations);
    std::string method_directory = CreateTestName(openloop_name, min_iterations,  max_iterations);

    // ------------------------- data storage -------------------------------------
    std::vector<double> cost_reductions;
    std::vector<double> final_costs;
    std::vector<double> optimisation_times;
    std::vector<int>    num_iterations;
    std::vector<double> avg_num_dofs;
    std::vector<double> avg_percent_derivs;
    std::vector<double> total_time_derivs;
    std::vector<double> total_time_keypoint_generation;
    std::vector<double> total_time_FD;
    std::vector<double> total_time_interpolation;
    std::vector<double> total_time_residuals;
    std::vector<double> total_time_bp;
    std::vector<double> total_time_fp;
    // -----------------------------------------------------------------------------

    auto startTimer = std::chrono::high_resolution_clock::now();
    optimiser->verbose_output = true;

    for (int i = 0; i < num_trials; i++) {
        std::cout << "trial: " << i << "\n";

        // Reset internal optimisation data and clear key-points cache
        optimiser->Reset();
        optimiser->keypoint_generator->ResetCache();
        // Load start and desired state from csv file

        // Load the task from CSV file
        yamlReader->LoadTaskFromFile(activeModelTranslator->model_name, i, activeModelTranslator->full_state_vector, activeModelTranslator->residual_list);

        // Reset state vector (only really applicable for iLQR_SVR method)
        activeModelTranslator->ResetSVR();
        activeModelTranslator->InitialiseSystemToStartState(activeModelTranslator->MuJoCo_helper->master_reset_data);

        // Setup mj data objects
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);

//        MatrixXd test_state_start = activeModelTranslator->ReturnStateVector(activeModelTranslator->MuJoCo_helper->master_reset_data,
//                                                                             activeModelTranslator->full_state_vector);
//        std::cout << "state vector after initialised: " << test_state_start.transpose() << "\n";

        mj_step(activeModelTranslator->MuJoCo_helper->model, activeModelTranslator->MuJoCo_helper->master_reset_data);
//        test_state_start = activeModelTranslator->ReturnStateVector(activeModelTranslator->MuJoCo_helper->master_reset_data,
//                                                                    activeModelTranslator->full_state_vector);
//        std::cout << "state vector after step: " << test_state_start.transpose() << "\n";

        if (!activeModelTranslator->MuJoCo_helper->CheckIfDataIndexExists(0)) {
            activeModelTranslator->MuJoCo_helper->AppendSystemStateToEnd(
                    activeModelTranslator->MuJoCo_helper->master_reset_data);
        }

        // Perform any setup controls for this task
        std::vector<MatrixXd> initSetupControls = activeModelTranslator->CreateInitSetupControls(1000);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->master_reset_data,
                                                              activeModelTranslator->MuJoCo_helper->main_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);

        // Create init optimisation controls
        std::vector<MatrixXd> init_opt_controls = activeModelTranslator->CreateInitOptimisationControls(task_horizon);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                              activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(
                activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0],
                activeModelTranslator->MuJoCo_helper->master_reset_data);

        // Do the optimisation!
        optimiser->lambda = 0.01;
        std::vector<MatrixXd> optimised_controls = optimiser->Optimise(
                activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], init_opt_controls, max_iterations, min_iterations,
                task_horizon);

        // --------- Save trial specific information to a folder labelled as trial number --------
        std::string trial_directory = method_directory + "/" + std::to_string(i);
        if (!std::filesystem::exists(trial_directory)) {
            std::filesystem::create_directories(trial_directory);
        }

        std::string filename = trial_directory + "/summary.csv";

        ofstream file_output;
        file_output.open(filename);


        // Make header
        file_output << "Iteration" << "," << "Cost" << "," << "Cost reduction" << "," << "time (ms)" << std::endl;

        // Loop through rows
        for(int j = 0; j < optimiser->num_iterations; j++){
            file_output << j << "," << optimiser->cost_after_iteration[j] << ",";
            file_output << optimiser->cost_reduction_after_iteration[j] << "," << optimiser->time_after_iteration_ms[j] << std::endl;
        }

        file_output.close();

        // ------------------------- Update the data storages -------------------------------------
        cost_reductions.push_back(optimiser->cost_reduction);
        final_costs.push_back(optimiser->new_cost);
        optimisation_times.push_back(optimiser->opt_time_ms);
        num_iterations.push_back(optimiser->num_iterations);
        avg_num_dofs.push_back(optimiser->avg_dofs);
        avg_percent_derivs.push_back(optimiser->avg_percent_derivs);
        total_time_keypoint_generation.push_back(std::accumulate(optimiser->time_keypoints_ms.begin(), optimiser->time_keypoints_ms.end(), 0.0));
        total_time_FD.push_back(std::accumulate(optimiser->time_FD_derivs_ms.begin(), optimiser->time_FD_derivs_ms.end(), 0.0));
        total_time_interpolation.push_back(std::accumulate(optimiser->time_interpolation_ms.begin(), optimiser->time_interpolation_ms.end(), 0.0));
        total_time_residuals.push_back(std::accumulate(optimiser->time_cost_derivs_ms.begin(), optimiser->time_cost_derivs_ms.end(), 0.0));
        total_time_derivs.push_back(std::accumulate(optimiser->time_get_derivs_ms.begin(), optimiser->time_get_derivs_ms.end(), 0.0));
        total_time_bp.push_back(std::accumulate(optimiser->time_backwards_pass_ms.begin(), optimiser->time_backwards_pass_ms.end(), 0.0));
        total_time_fp.push_back(std::accumulate(optimiser->time_forwardsPass_ms.begin(), optimiser->time_forwardsPass_ms.end(), 0.0));
    }

    // ----------------------- Save data to file -------------------------------------
    std::string filename = method_directory + "/summary.csv";

    ofstream file_output;
    file_output.open(filename);

    // Make header
    file_output << "Cost reduction" << "," << "Final cost" << "," << "Optimisation time (ms)" << "," << "Number iterations" << ",";
    file_output << "Average num dofs" << "," << "Average percent derivs" << "," << "Total time derivs (ms)" << ",";
    file_output << "Total time keypoints (ms)" << "," << "Total time FD (ms)" << "," << "Total time interpolation (ms)" << ",";
    file_output << "Total time cost derivs (ms)" << "," << "Total time BP (ms)" << "," << "Total time FP (ms)" << std::endl;

    // Loop through rows
    for(int i = 0; i < cost_reductions.size(); i++){
        file_output << cost_reductions[i] << "," << final_costs[i] << "," << optimisation_times[i] << "," << num_iterations[i] << ",";
        file_output << avg_num_dofs[i] << "," << avg_percent_derivs[i] << "," << total_time_derivs[i] << ",";
        file_output << total_time_keypoint_generation[i] << "," << total_time_FD[i] << ",";
        file_output << total_time_interpolation[i] << "," << total_time_residuals[i] << ",";
        file_output << total_time_bp[i] << "," << total_time_fp[i] << std::endl;
    }

    file_output.close();

    SaveTestSummaryData(optimiser->activeKeyPointMethod, task_horizon,
                        controls_noise, optimiser->ReturnName(),
                        method_directory);

    return EXIT_SUCCESS;
}

int GenTestingData::GenDataAsyncMPC(int task_horizon, int task_timeout){

    std::cout << "beginning testing asynchronus MPC for " << activeModelTranslator->model_name << std::endl;
    std::cout << "optimisation horizon is: " << task_horizon << " task timeout : " << task_timeout << "\n";

    keypoint_method keypoint_method = optimiser->ReturnCurrentKeypointMethod();
    int num_trials = 2;

    // --------------------- Set interval 1 ----------------------------------
    // keypoint_method.name = "set_interval";
    // keypoint_method.min_N = 1;
    // keypoint_method.max_N = 1;
    // keypoint_method.auto_adjust = false;
    // optimiser->SetCurrentKeypointMethod(keypoint_method);
    //
    // TestingMPC(keypoint_method, true, num_trials, task_horizon, task_timeout);

    // --------------------- Set interval 5 ----------------------------------
    // keypoint_method.name = "set_interval";
    // keypoint_method.min_N = 5;
    // keypoint_method.max_N = 1;
    // keypoint_method.auto_adjust = false;
    // optimiser->SetCurrentKeypointMethod(keypoint_method);
    //
    // TestingMPC(keypoint_method, true, num_trials, task_horizon, task_timeout);

    // --------------------- Set interval 1000 ----------------------------------
    // keypoint_method.name = "set_interval";
    // keypoint_method.min_N = 1000;
    // keypoint_method.max_N = 1;
    // keypoint_method.auto_adjust = false;
    // optimiser->SetCurrentKeypointMethod(keypoint_method);
    //
    // TestingMPC(keypoint_method, true, num_trials, task_horizon, task_timeout);

    // --------------------- Contact_change ----------------------------------
    keypoint_method.name = "contact_change";
    keypoint_method.min_N = 1;
    keypoint_method.max_N = 1;
    keypoint_method.auto_adjust = false;
    optimiser->SetCurrentKeypointMethod(keypoint_method);

    TestingMPC(keypoint_method, true, num_trials, task_horizon, task_timeout);

    // --------------------- Contact_change Dyn ----------------------------------
    keypoint_method.name = "contact_change_dyn";
    keypoint_method.min_N = 1;
    keypoint_method.max_N = 1;
    keypoint_method.auto_adjust = false;
    optimiser->SetCurrentKeypointMethod(keypoint_method);

    TestingMPC(keypoint_method, true, num_trials, task_horizon, task_timeout);

    // --------------------- Contact_change maxN ----------------------------------
    // keypoint_method.name = "contact_adaptive_maxN";
    // keypoint_method.min_N = 1;
    // keypoint_method.max_N = 100;
    // keypoint_method.max_N_contact = 2;
    // keypoint_method.auto_adjust = false;
    // optimiser->SetCurrentKeypointMethod(keypoint_method);
    //
    // TestingMPC(keypoint_method, true, num_trials, task_horizon, task_timeout);

    // --------------------- Contact_change maxN ----------------------------------
    // keypoint_method.name = "contact_adaptive_maxN";
    // keypoint_method.min_N = 1;
    // keypoint_method.max_N = 100;
    // keypoint_method.max_N_contact = 5;
    // keypoint_method.auto_adjust = false;
    // optimiser->SetCurrentKeypointMethod(keypoint_method);
    //
    // TestingMPC(keypoint_method, true, num_trials, task_horizon, task_timeout);

    return EXIT_SUCCESS;
}

int GenTestingData::GenDataMPCHorizons(int task_timeout){
    std::cout << "Beginning testing, synchronous MPC for " << activeModelTranslator->model_name << std::endl;

    std::vector<int> horizons = {20, 30, 40, 50, 60, 70, 80};

    // Load keypoint method
    keypoint_method keypoint_method = optimiser->ReturnCurrentKeypointMethod();
    int num_trials = 100;

    // -------------------- Set interval 1 ----------------------------
    keypoint_method.name = "set_interval";
    keypoint_method.min_N = 1;
    for(int horizon : horizons){
        TestingMPC(keypoint_method, false, num_trials, horizon, task_timeout);
    }
//
//    // ------------------- Set interval 5 -----------------------------
    keypoint_method.min_N = 5;
    for(int horizon : horizons){
        TestingMPC(keypoint_method, false, num_trials, horizon, task_timeout);
    }
//
//    // ------------------- Set interval 20 ----------------------------
    keypoint_method.min_N = 20;
    for(int horizon : horizons){
        TestingMPC(keypoint_method, false, num_trials, horizon, task_timeout);
    }
//
//    // ------------------- Adaptive Jerk ------------------------------
    keypoint_method.name = "adaptive_jerk";
    keypoint_method.min_N = 2;
    keypoint_method.max_N = 20;
    for(int horizon : horizons){
        TestingMPC(keypoint_method, false, num_trials, horizon, task_timeout);
    }
//
//    // ------------------- Velocity change ----------------------------
    keypoint_method.name = "velocity_change";
    keypoint_method.min_N = 2;
    keypoint_method.max_N = 20;
    for(int horizon : horizons){
        TestingMPC(keypoint_method, false, num_trials, horizon, task_timeout);
    }

    // ------------------- Iterative error ----------------------------
    keypoint_method.name = "iterative_error";
    keypoint_method.min_N = 2;
    for(int horizon : horizons){
        TestingMPC(keypoint_method, false, num_trials, horizon, task_timeout);
    }

    return EXIT_SUCCESS;
}

int GenTestingData::TestingMPC(const keypoint_method& keypoint_method, bool asynchronus,
                                   int num_trials, int task_horzion, int task_timeout){

    std::string method_directory;
    if(asynchronus){
        method_directory = CreateTestName("asynchronus_mpc", 1, 1);
    }
    else{
        method_directory = CreateTestName("synchronus_mpc", 1, 1);
    }

    // ------------------------- data storage -------------------------------------
    std::vector<double> final_costs;
    std::vector<double> final_distances;
    std::vector<double> final_num_dofs;
    std::vector<double> avg_opt_time;
    std::vector<double> avg_percent_derivs;
    std::vector<double> avg_time_derivs;
    std::vector<double> avg_time_bp;
    std::vector<double> avg_time_fp;
    std::vector<double> avg_surprise;
    // -----------------------------------------------------------------------------

    auto startTimer = std::chrono::high_resolution_clock::now();
    optimiser->verbose_output = false;

    optimiser->SetCurrentKeypointMethod(keypoint_method);

    for (int i = 0; i < num_trials; i++) {
        std::cout << "trial: " << i << "\n";
        optimiser->keypoint_generator->ResetCache();
        // Load start and desired state from csv file

        yamlReader->LoadTaskFromFile(activeModelTranslator->model_name, i, activeModelTranslator->full_state_vector, activeModelTranslator->residual_list);
        activeModelTranslator->ResetSVR();

        activeModelTranslator->InitialiseSystemToStartState(activeModelTranslator->MuJoCo_helper->master_reset_data);


        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data, activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data, activeModelTranslator->MuJoCo_helper->master_reset_data);

        mj_step(activeModelTranslator->MuJoCo_helper->model, activeModelTranslator->MuJoCo_helper->master_reset_data);
        if(!activeModelTranslator->MuJoCo_helper->CheckIfDataIndexExists(0)){
            activeModelTranslator->MuJoCo_helper->AppendSystemStateToEnd(activeModelTranslator->MuJoCo_helper->master_reset_data);
        }

        std::vector<MatrixXd> initSetupControls = activeModelTranslator->CreateInitSetupControls(1000);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->master_reset_data, activeModelTranslator->MuJoCo_helper->main_data);

        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data, activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data, activeModelTranslator->MuJoCo_helper->master_reset_data);

        // Perform the optimisation MPC test here asynchronously
        SingleMPCRun(true, asynchronus, method_directory, i, task_horzion, task_timeout);

        // ------------------------- data storage -------------------------------------
        final_costs.push_back(final_cost);
        final_distances.push_back(final_dist);
        final_num_dofs.push_back(average_dof);
        avg_opt_time.push_back(average_opt_time_ms);
        avg_percent_derivs.push_back(average_percent_derivs);
        avg_time_derivs.push_back(average_time_derivs_ms);
        avg_time_bp.push_back(average_time_bp_ms);
        avg_time_fp.push_back(average_time_fp_ms);
        avg_surprise.push_back(average_surprise);
    }

    // ----------------------- Save data to file -------------------------------------
    std::string filename = method_directory + "/summary.csv";

    ofstream file_output;
    file_output.open(filename);

    // Make header
    file_output << "Final cost" << "," << "Final dist" << "," << "Average dofs" << "," << "Average optimisation time (ms)" << "," << "Average percent derivs" << ",";
    file_output << "Average time derivs (ms)" << "," << "Average time BP (ms)" << "," << "Average time FP (ms)" << "," << "Average surprise" << std::endl;

    // Loop through rows
    for(int i = 0; i < num_trials; i++){
        file_output << final_costs[i] << "," << final_distances[i] << "," << final_num_dofs[i] << "," << avg_opt_time[i] << "," << avg_percent_derivs[i] << ",";
        file_output << avg_time_derivs[i] << "," << avg_time_bp[i] << "," << avg_time_fp[i] << "," << avg_surprise[i] << std::endl;
    }

    file_output.close();

    SaveTestSummaryData(keypoint_method, task_horzion,
                        controls_noise, optimiser->ReturnName(),
                        method_directory);

    return EXIT_SUCCESS;
}

int GenTestingData::SingleMPCRun(bool visualise, bool asynchronus,
                                         const std::string& method_directory,
                                         int task_number,
                                         int task_horizon,
                                         const int TASK_TIMEOUT){

    activeVisualiser->trajectory_controls.clear();
    activeVisualiser->trajectory_states.clear();
    activeVisualiser->controlBuffer.clear();
    activeVisualiser->current_control_index = 0;
    stop_opt_thread = false;
    apply_next_control = false;
    reoptimise = true;

    std::thread MPC_controls_thread;
    // Start the thread running
    MPC_controls_thread = std::thread(&GenTestingData::AsyncronusMPCWorker, this, method_directory, task_number, task_horizon);

    int vis_counter = 0;
    MatrixXd next_control;

    // timer variables
    std::chrono::steady_clock::time_point begin;
    std::chrono::steady_clock::time_point end;

    int task_time = 0;

    while(task_time < TASK_TIMEOUT){
        begin = std::chrono::steady_clock::now();

        if(asynchronus || (!asynchronus && apply_next_control)){

            if(activeVisualiser->current_control_index < num_controls_apply && activeVisualiser->current_control_index < activeVisualiser->controlBuffer.size()){

                next_control = activeVisualiser->controlBuffer[activeVisualiser->current_control_index];
                // Increment the current control index
                activeVisualiser->current_control_index++;

                if(activeVisualiser->current_control_index >= num_steps_replan){
                    // Applied correct number of controls so lets replan
                    {
                        std::unique_lock<std::mutex> lock(mtx);
                        reoptimise = true;
//                        std::cout << "reoptimise set to true \n";
                        if(!asynchronus){
                            apply_next_control = false;
                        }
                    }
                }
            }
            else{
                std::vector<double> grav_compensation;
                std::string robot_name = activeModelTranslator->current_state_vector.robots[0].name;
                activeModelTranslator->MuJoCo_helper->GetRobotJointsGravityCompensationControls(robot_name, grav_compensation,
                                                                                                activeModelTranslator->MuJoCo_helper->vis_data);
                MatrixXd empty_control(activeModelTranslator->current_state_vector.num_ctrl, 1);
//                empty_control.setZero();
                for(int i = 0; i < activeModelTranslator->current_state_vector.num_ctrl; i++){
                    empty_control(i) = grav_compensation[i];
                }
                next_control = empty_control;

            }

            // Control noise code
//            MatrixXd control_lims = activeModelTranslator->ReturnControlLimits(activeModelTranslator->current_state_vector);
//            for(int i = 0; i < activeModelTranslator->current_state_vector.num_ctrl; i++){
//                double control_noise = ((control_lims(i*2 + 1) - control_lims(i*2)) / 100) * controls_noise;
//
//                double gauss_noise = GaussNoise(0, control_noise);
//                next_control(i, 0) += gauss_noise;
//            }

            // Store latest control and state in a replay buffer
            activeVisualiser->trajectory_controls.push_back(next_control);
            MatrixXd next_state = activeModelTranslator->ReturnStateVector(activeModelTranslator->MuJoCo_helper->vis_data, activeModelTranslator->full_state_vector);
            activeVisualiser->trajectory_states.push_back(next_state);

            // Set the latest control
            activeModelTranslator->SetControlVector(next_control, activeModelTranslator->MuJoCo_helper->vis_data,
                                                    activeModelTranslator->current_state_vector);

            // Update the simulation
            mj_step(activeModelTranslator->MuJoCo_helper->model, activeModelTranslator->MuJoCo_helper->vis_data);
            task_time++;

            // Check if task complete
            if(activeModelTranslator->TaskComplete(activeModelTranslator->MuJoCo_helper->vis_data, final_dist)){
                cout << "task complete - dist: " << final_dist  << endl;
                break;
            }
        }

        // Update the visualisation
        // Unsure why rendering every time causes it to lag so much more???
        vis_counter++;
        if(vis_counter > 5 && visualise){
            activeVisualiser->render("live-MPC");
            vis_counter = 0;
        }

        end = std::chrono::steady_clock::now();
        // time taken
        auto time_taken = std::chrono::duration_cast<std::chrono::microseconds>(end - begin).count();

        // compare how long we took versus the timestep of the model
        int difference_ms = (activeModelTranslator->MuJoCo_helper->ReturnModelTimeStep() * 1000) - (time_taken / 1000.0f) + 1;

        if(difference_ms > 0) {
//            difference_ms += 16;
            std::this_thread::sleep_for(std::chrono::milliseconds(difference_ms));
        }
    }

    // Stop MPC thread
    {
        std::unique_lock<std::mutex> lock(mtx);
        stop_opt_thread = true;
        std::cout << "stop opt thread called \n";
    }

    MPC_controls_thread.join();

    if(1){
        // Change cost

    }

    final_cost = 0.0;
    bool terminal = false;
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data, activeModelTranslator->MuJoCo_helper->master_reset_data);
    for(int i = 0; i < activeVisualiser->trajectory_states.size(); i++){
        activeModelTranslator->SetControlVector(activeVisualiser->trajectory_controls[i], activeModelTranslator->MuJoCo_helper->vis_data,
                                                activeModelTranslator->full_state_vector);
        activeModelTranslator->SetStateVector(activeVisualiser->trajectory_states[i], activeModelTranslator->MuJoCo_helper->vis_data,
                                              activeModelTranslator->full_state_vector);
        activeModelTranslator->MuJoCo_helper->ForwardSimulator(activeModelTranslator->MuJoCo_helper->vis_data);

        if(i == activeVisualiser->trajectory_states.size() - 1){
            terminal = true;
        }

        MatrixXd residuals(activeModelTranslator->residual_list.size(), 1);
        activeModelTranslator->Residuals(activeModelTranslator->MuJoCo_helper->vis_data, residuals);
        final_cost += activeModelTranslator->CostFunction(residuals,
                                          activeModelTranslator->full_state_vector, terminal);

//        if(i % 5 == 0){
//            activeVisualiser->render("replay");
//        }
    }

    std::cout << "final cost of entire MPC trajectory was: " << final_cost << "\n";
    std::cout << "avg opt time: " << average_opt_time_ms << " ms \n";
    std::cout << "avg num dofs: " << average_dof << "\n";
    std::cout << "avg percent derivs: " << average_percent_derivs << " % \n";
    std::cout << "avg time derivs: " << average_time_derivs_ms << " ms \n";
    std::cout << "avg time BP: " << average_time_bp_ms << " ms \n";
    std::cout << "avg time FP: " << average_time_fp_ms << " ms \n";

    return EXIT_SUCCESS;
}

void GenTestingData::AsyncronusMPCWorker(const std::string& method_directory, int task_number, int task_horizon){
    std::vector<double> time_iteration;
    std::vector<int> num_dofs;
    std::vector<double> time_get_derivs;
    std::vector<double> time_bp;
    std::vector<double> time_fp;
    std::vector<double> percent_derivs_computed;
    std::vector<double> surprise;
    std::vector<double> expected;
    std::vector<double> new_cost;

    std::vector<MatrixXd> optimised_controls;

    // Instantiate init controls
    std::vector<MatrixXd> init_opt_controls;

    MatrixXd current_state;

    // Create init optimisation controls and reset system state
    optimised_controls = activeModelTranslator->CreateInitOptimisationControls(task_horizon);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data, activeModelTranslator->MuJoCo_helper->master_reset_data);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], activeModelTranslator->MuJoCo_helper->master_reset_data);

//    optimised_controls = optimiser->Optimise(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], init_opt_controls, 1, 1, task_horizon);

    int bestMatchingStateIndex = 0;

    while(!stop_opt_thread){
        if(reoptimise){
//            std::cout << "reoptimise called \n";
            // Copy current state of system (vis data) to starting data object for optimisation
            activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], activeModelTranslator->MuJoCo_helper->vis_data);

            // Delete all controls before control index
            optimised_controls.erase(optimised_controls.begin(), optimised_controls.begin() + bestMatchingStateIndex);

            // Copy last control to keep control trajectory the same size
            MatrixXd last_control = optimised_controls.back();
            for (int i = 0; i < bestMatchingStateIndex; ++i) {
                optimised_controls.push_back(last_control);
            }

            optimised_controls = optimiser->Optimise(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0],
                                                     optimised_controls, 1, 1, task_horizon);

//        std::cout << "optimised controls: " << optimised_controls[0].transpose() << "\n";

            // Store last iteration timing results
            time_iteration.push_back(optimiser->opt_time_ms);
            num_dofs.push_back(optimiser->dof_used_last_optimisation);
            time_get_derivs.push_back(optimiser->avg_time_get_derivs_ms);
            time_bp.push_back(optimiser->avg_time_backwards_pass_ms);
            time_fp.push_back(optimiser->avg_time_forwards_pass_ms);
            percent_derivs_computed.push_back(optimiser->avg_percent_derivs);
            surprise.push_back(0.0);
            expected.push_back(0.0);
            new_cost.push_back(0.0);

            int opt_time_to_timestep = optimiser->opt_time_ms / (activeModelTranslator->MuJoCo_helper->ReturnModelTimeStep() * 1000);

            current_state = activeModelTranslator->ReturnStateVector(activeModelTranslator->MuJoCo_helper->vis_data,
                                                                     activeModelTranslator->current_state_vector);

            // Compute the best starting state
            double smallestError = 1000.00;

            bestMatchingStateIndex = opt_time_to_timestep;
            if(bestMatchingStateIndex >= task_horizon){
                bestMatchingStateIndex = task_horizon - 1;
            }
//            for(int i = 0; i < task_horizon - 1; i++){
////                std::cout << "i: " << i << " state: " << activeOptimiser->X_old[i].transpose() << std::endl;
////                std::cout << "correct state: " << current_vis_state.transpose() << std::endl;
//                double currError = 0.0f;
//                for(int j = 0; j < activeModelTranslator->current_state_vector.dof*2; j++){
//                    // TODO - im not sure about this, should we use full state?
//                    currError += abs(optimiser->X_old[i](j) - current_state(j));
//                }
//                if(currError < smallestError){
//                    smallestError = currError;
//                    bestMatchingStateIndex = i;
//                }
//            }
//            bestMatchingStateIndex = 1;

            // Mutex lock
            {
                std::unique_lock<std::mutex> lock(mtx);

                activeVisualiser->controlBuffer = optimised_controls;

                // Set the current control index to the best matching state index
                activeVisualiser->current_control_index = bestMatchingStateIndex;

                apply_next_control = true;
                reoptimise = false;
            }
        }
    }

    // Save specific trajectory data
    std::string filename = method_directory + "/" + std::to_string(task_number) + ".csv";

    ofstream file_output;
    file_output.open(filename);

    // Make header
    file_output << "Optimisation time (ms)" << "," << "num dofs" << "," << "% derivs" << ",";
    file_output << "derivs time (ms)" << "," << "BP time (ms)" << "," "FP time (ms)" << ",";
    file_output << "surprise" << "," << "expected" << "," << "new cost" << std::endl;

    // Loop through rows
    for(int i = 0; i < time_get_derivs.size(); i++){
        file_output << time_iteration[i] << "," << num_dofs[i] << "," << percent_derivs_computed[i] << ",";
        file_output << time_get_derivs[i] << "," << time_bp[i] << "," << time_fp[i] << ",";
        file_output << surprise[i] << "," << expected[i] << "," << new_cost[i] << std::endl;
    }

    file_output.close();

    average_opt_time_ms = 0.0;
    average_dof = 0.0;
    average_time_derivs_ms = 0.0;
    average_time_bp_ms = 0.0;
    average_time_fp_ms = 0.0;
    average_percent_derivs = 0.0;
    average_surprise = 0.0;

    for(int i = 0; i < time_get_derivs.size(); i++){
        average_opt_time_ms += time_iteration[i];
        average_dof += num_dofs[i];
        average_time_derivs_ms += time_get_derivs[i];
        average_time_bp_ms += time_bp[i];
        average_time_fp_ms += time_fp[i];
        average_percent_derivs += percent_derivs_computed[i];
        average_surprise += surprise[i];
    }

    average_opt_time_ms /= time_iteration.size();
    average_dof /= num_dofs.size();
    average_time_derivs_ms /= time_get_derivs.size();
    average_time_bp_ms /= time_bp.size();
    average_time_fp_ms /= time_fp.size();
    average_percent_derivs /= percent_derivs_computed.size();
    average_surprise /= surprise.size();

}

int GenTestingData::GenerateDynamicsDerivsData(int num_trajecs, int num_iters_per_task){
    int count = 0;
    int file_num = 0;
    std::string task_name = activeModelTranslator->model_name;

    int optimisation_horizon = activeModelTranslator->openloop_horizon;

    while(count < num_trajecs){

        // Initialise system for task
        yamlReader->LoadTaskFromFile(task_name, file_num, activeModelTranslator->current_state_vector, activeModelTranslator->residual_list);
        activeModelTranslator->InitialiseSystemToStartState(activeModelTranslator->MuJoCo_helper->master_reset_data);

        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data, activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data, activeModelTranslator->MuJoCo_helper->master_reset_data);

        if(!activeModelTranslator->MuJoCo_helper->CheckIfDataIndexExists(0)){
            activeModelTranslator->MuJoCo_helper->AppendSystemStateToEnd(activeModelTranslator->MuJoCo_helper->master_reset_data);
        }

        std::vector<MatrixXd> initSetupControls = activeModelTranslator->CreateInitSetupControls(1000);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->master_reset_data, activeModelTranslator->MuJoCo_helper->main_data);

        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data, activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data, activeModelTranslator->MuJoCo_helper->master_reset_data);

        // Create initial optimisation controls
        std::vector<MatrixXd> initOptimisationControls;
        std::vector<MatrixXd> optimised_controls;

        initOptimisationControls = activeModelTranslator->CreateInitOptimisationControls(optimisation_horizon);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data, activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], activeModelTranslator->MuJoCo_helper->master_reset_data);
        activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data, activeModelTranslator->MuJoCo_helper->master_reset_data);

        optimised_controls = optimiser->Optimise(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], initOptimisationControls, 1, 1, optimisation_horizon);

        // Loop n times
        for(int i = 0; i < num_iters_per_task; i++){

            // Save Data (A, B, X, U)
            // TODO - needs fixing
            yamlReader->SaveTrajecInformation(optimiser->A, optimiser->B,
                                              optimiser->X_old, optimiser->U_old,
                                              task_name);

            count++;

            optimised_controls = optimiser->Optimise(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0],
                                                     optimised_controls, 1, 1, optimisation_horizon);

            std::cout << "optim iteration done " << count << " done \n";

        }

        file_num++;
    }

    return EXIT_SUCCESS;
}

int GenTestingData::GenerateTestScenes(int num_scenes){
    for(int i = 0; i < num_scenes; i++){
        activeModelTranslator->GenerateRandomGoalAndStartState();
        activeModelTranslator->InitialiseSystemToStartState(activeModelTranslator->MuJoCo_helper->vis_data);
        mj_forward(activeModelTranslator->MuJoCo_helper->model, activeModelTranslator->MuJoCo_helper->vis_data);
        activeVisualiser->render("Generating random test scenes");
        yamlReader->SaveTaskToFile(activeModelTranslator->model_name, i, activeModelTranslator->full_state_vector, activeModelTranslator->residual_list);
        std::cout << "scene " << i << " generated \n";
        //Sleep
//        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }

    return EXIT_SUCCESS;
}

std::string GenTestingData::CreateTestName(const std::string& testing_method, int min_iters, int max_iters) {

    // Go back two directories
    std::string project_parent_path = __FILE__;
    project_parent_path = project_parent_path.substr(0, project_parent_path.find_last_of("/\\"));
    project_parent_path = project_parent_path.substr(0, project_parent_path.find_last_of("/\\"));

    std::string task_prefix = activeModelTranslator->model_name;
    // Erase the forward slash at start of model name
    task_prefix.erase(0, 1);

    std::string optimiser_name = optimiser->ReturnName();

    std::string root_path = project_parent_path + "/TestingData/" + optimiser_name + "_" + std::to_string(min_iters) + "_" + std::to_string(max_iters);

    // Check if optimiser directory exists
    if (!filesystem::exists(root_path)) {
        if (!filesystem::create_directories(root_path)) {
            std::cerr << "Failed to create directory: " << root_path << std::endl;
        }
    }

    // Find lowest unused index
    int lowest_index = 0;
    std::string method_prefix = task_prefix + "_" + testing_method + "_";

    for (const auto& entry : filesystem::directory_iterator(root_path)) {
        // std::cout << "Folder name is: " << entry.path().filename().string() << std::endl;
        // std::cout << "Method prefix is: " << method_prefix << std::endl;

        if (!entry.is_directory()) {
            continue;
        }

        std::string folder_name = entry.path().filename().string();

        // Check if folder starts with desired prefix
        if (folder_name.rfind(method_prefix, 0) == 0) {

            // Extract index from folder name
            std::string index_string = folder_name.substr(method_prefix.length());
            // std::cout << "Index string is: " << index_string << std::endl;

            try {
                int index = std::stoi(index_string);

                if (index >= lowest_index) {
                    lowest_index = index + 1;
                }
            }
            catch (...) {
                // Ignore folders that don't have a valid numerical index
            }
        }
    }

    std::string method_directory = root_path + "/" + task_prefix + "_" + testing_method + "_" + std::to_string(lowest_index);

    // Check if method directory exists, if not create it
    if (!filesystem::exists(method_directory)) {
        if (!filesystem::create_directories(method_directory)) {
            std::cerr << "Failed to create directory: " << method_directory << std::endl;
            exit(1);
        }
    }

    return method_directory;
}

void GenTestingData::SaveTestSummaryData(keypoint_method keypoint_method,
                                         int opt_horizon,
                                         double control_noise,
                                         const std::string& optimiser_name,
                                         const std::string& testing_directory){

//  ------------------ make method name ------------------
    std::string keypoint_method_name;
    if(keypoint_method.auto_adjust){
        keypoint_method_name = "AA_" + std::to_string(keypoint_method.min_N) + "_" + std::to_string(keypoint_method.max_N);
    }
    else{
        if(keypoint_method.name == "set_interval") {
            keypoint_method_name = "SI_" + std::to_string(keypoint_method.min_N);
        }
        else if(keypoint_method.name == "velocity_change"){
            keypoint_method_name = "*VC_" +
                          std::to_string(keypoint_method.min_N) + "_" +
                          std::to_string(keypoint_method.max_N);
        }
        else if(keypoint_method.name == "adaptive_jerk"){
            keypoint_method_name = "AJ_" +
                          std::to_string(keypoint_method.min_N) + "_" +
                          std::to_string(keypoint_method.max_N);
        }
        else if(keypoint_method.name == "iterative_error"){
            keypoint_method_name = "*IE_" +
                          std::to_string(keypoint_method.min_N) + "_" +
                          std::to_string(keypoint_method.max_N);
        }
        else if(keypoint_method.name == "contact_change"){
            keypoint_method_name = "contact_change";
        }
        else{
            keypoint_method_name = keypoint_method.name;
        }
    }

    YAML::Emitter out;

    out << YAML::BeginMap;
    out << YAML::Key << "optimisation horizon";
    out << YAML::Value << opt_horizon;

    out << YAML::Key << "controls_noise";
    out << YAML::Value << control_noise;

    out << YAML::Key << "model timestep";
    out << YAML::Value << activeModelTranslator->MuJoCo_helper->ReturnModelTimeStep();

    // -------------------- Keypoint names and other parameters -----------------------
    out << YAML::Key << "keypoint_name";
    out << YAML::Value << keypoint_method_name;

    out << YAML::Key << "keypoint_min_N";
    out << YAML::Value << keypoint_method.min_N;

    out << YAML::Key << "keypoint_max_N";
    out << YAML::Value << keypoint_method.max_N;

    out << YAML::Key << "keypoint_max_N_contact";
    out << YAML::Value << keypoint_method.max_N_contact;

    out << YAML::Key << "contact_activity";
    out << YAML::Value << keypoint_method.contact_activity;

    out << YAML::Key << "contact_debounce";
    out << YAML::Value << keypoint_method.contact_debounce;

    // -------------------------- State vector reduction ----------------------------

    if(optimiser_name == "iLQR_SVR"){
        out << YAML::Key << "num_dofs_readd";
        out << YAML::Value << optimiser->num_dofs_readd;

        out << YAML::Key << "K_matrix_threshold";
        out << YAML::Value << optimiser->K_matrix_threshold;

        out << YAML::Key << "State reduction method";
        out << YAML::Value << optimiser->state_reduction_method;
    }
    out << YAML::EndMap;

    // Open a file for writing
    std::string file_name = testing_directory + "/summary.yaml";

    std::ofstream fout(file_name);
    fout << out.c_str();
    fout.close();
}

int GenTestingData::AnalyseToyContact(int horizon){

    // Perform special optimisation using iLQR. Do one iteration at a time, compare performance
    // when optimising with exact derivatives and approximated derivatives.
    // Save the exact derivatives, approximated derivatives, and the cost performance of each method.

    std::string project_parent_path = __FILE__;
    project_parent_path = project_parent_path.substr(0, project_parent_path.find_last_of("/\\"));
    project_parent_path = project_parent_path.substr(0, project_parent_path.find_last_of("/\\"));

    // Create the file directory root path dynamically
    std::string method_directory = CreateTestName("openloop", 0, 0);

    // ------------------------- data storage -------------------------------------
    std::vector<double> cost_reductions;
    std::vector<double> optimisation_times;
    std::vector<int>    num_iterations;
    std::vector<double> avg_num_dofs;
    std::vector<double> avg_percent_derivs;
    std::vector<double> total_time_derivs;
    std::vector<double> total_time_bp;
    std::vector<double> total_time_fp;
    // -----------------------------------------------------------------------------

    auto startTimer = std::chrono::high_resolution_clock::now();
    optimiser->verbose_output = true;

    // Arbitrary number of trials
    optimiser->keypoint_generator->ResetCache();
    // Load the task from CSV file
    yamlReader->LoadTaskFromFile(activeModelTranslator->model_name, 6, activeModelTranslator->full_state_vector, activeModelTranslator->residual_list);
    activeModelTranslator->InitialiseSystemToStartState(activeModelTranslator->MuJoCo_helper->master_reset_data);
    // Setup mj data objects
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);

    // Simulation stabilise
    for(int i = 0; i < 100; i++){
        mj_step(activeModelTranslator->MuJoCo_helper->model, activeModelTranslator->MuJoCo_helper->master_reset_data);
    }

    if (!activeModelTranslator->MuJoCo_helper->CheckIfDataIndexExists(0)) {
        activeModelTranslator->MuJoCo_helper->AppendSystemStateToEnd(
                activeModelTranslator->MuJoCo_helper->master_reset_data);
    }
    // Perform any setup controls for this task
    std::vector<MatrixXd> initSetupControls = activeModelTranslator->CreateInitSetupControls(1000);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->master_reset_data,
                                                          activeModelTranslator->MuJoCo_helper->main_data);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);

    // Create init optimisation controls
    std::vector<MatrixXd> init_opt_controls = activeModelTranslator->CreateInitOptimisationControls(horizon);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);
    activeModelTranslator->MuJoCo_helper->CopySystemState(
            activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0],
            activeModelTranslator->MuJoCo_helper->master_reset_data);

    keypoint_method saved_method = optimiser->activeKeyPointMethod;

    double old_cost;
    double new_cost_exact;
    std::vector<double> new_cost_approximated;
    std::vector<int> contact;
    std::string task_name = activeModelTranslator->model_name;

    double lambda_save = optimiser->lambda;

    // Different levels of contact smoothing
    for (int i = 1; i < 100; i++) {

        optimiser->lambda = lambda_save;

        // Do the optimisation with interpolated derivatives
        // ------------------ Manual optimisation iteration - detect the contact change and suggest key-points based on this ------------------------
        old_cost = optimiser->RolloutTrajectory(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0],
                                                       true, init_opt_controls);

        // Get the contact change list
        contact.clear();
        for(int t = 0; t < horizon; t++){
            bool contact_found = activeModelTranslator->MuJoCo_helper->CheckPairForCollisions("goal", "piston_rod",
                                                                                              activeModelTranslator->MuJoCo_helper->saved_systems_state_list[t]);
            contact.push_back(contact_found);
        }

        // Set the optimiser to smooth contact
        optimiser->smoothing_contact = true;
        optimiser->smoothing = i;

        // -----------------------------
        std::vector<MatrixXd> optimised_controls = optimiser->Optimise(
                activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], init_opt_controls, 1, 1,
                horizon);


        // Saving the data
        std::string file_prefix = task_name + "/iter_0" + "/smoothing_contact_" + std::to_string(i);
        yamlReader->SaveTrajecInformation(optimiser->A, optimiser->B,
                                          optimiser->X_old, optimiser->U_old,
                                          file_prefix);

        new_cost_approximated.push_back(optimiser->new_cost);

        // Set keypoint method to set interval 1 for exact derivatives
        optimiser->activeKeyPointMethod.name = "set_interval";
        optimiser->activeKeyPointMethod.min_N = 1;

        optimiser->SetCurrentKeypointMethod(optimiser->activeKeyPointMethod);

        // Reset the optimiser back to exact derivatives
        optimiser->smoothing_contact = false;
        optimiser->smoothing = 0;

        // Do the optimisation with exact derivatives!
        optimiser->lambda = lambda_save;
        optimised_controls = optimiser->Optimise(
                activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], init_opt_controls, 1, 1,
                horizon);

        // Saving the data
        file_prefix = task_name + "/iter_0" + "/exact_derivs";
        yamlReader->SaveTrajecInformation(optimiser->A, optimiser->B,
                                          optimiser->X_old, optimiser->U_old,
                                          file_prefix);

        new_cost_exact = optimiser->new_cost;

        // Reset keypoint method
        optimiser->activeKeyPointMethod = saved_method;
        optimiser->SetCurrentKeypointMethod(optimiser->activeKeyPointMethod);

        // Update the trajectory
//        init_opt_controls = optimised_controls;
    }

    // Save YAML file
    // old cost, new cost exact, new cost_1, new_cost_2 .....
    // contact list
    YAML::Emitter out;

    out << YAML::BeginMap;
    out << YAML::Key << "old_cost";
    out << YAML::Value << old_cost;

    out << YAML::Key << "new_cost_exact";
    out << YAML::Value << new_cost_exact;

    out << YAML::Key << "new_cost_approx";
    out << YAML::Value << new_cost_approximated;

    out << YAML::Key << "contact";
    out << YAML::Value << contact;

    out << YAML::EndMap;

    // Open a file for writing
    std::string file_name = project_parent_path + "/savedTrajecInfo" + task_name + "/iter_0" + "/performance.yaml";

    std::ofstream fout(file_name);
    fout << out.c_str();
    fout.close();

    return EXIT_SUCCESS;
}

int GenTestingData::AnalyseToyContactKeypoints(int horizon){

    // Perform special optimisation using iLQR. Do one iteration at a time, compare performance
    // when optimising with exact derivatives and approximated derivatives.
    // Save the exact derivatives, approximated derivatives, and the cost performance of each method.

    std::string project_parent_path = __FILE__;
    project_parent_path = project_parent_path.substr(0, project_parent_path.find_last_of("/\\"));
    project_parent_path = project_parent_path.substr(0, project_parent_path.find_last_of("/\\"));

    // Create the file directory root path dynamically
    std::string method_directory = CreateTestName("openloop", 1, 1);

    // ------------------------- data storage -------------------------------------
    std::vector<double> cost_reductions;
    std::vector<double> optimisation_times;
    std::vector<int>    num_iterations;
    std::vector<double> avg_num_dofs;
    std::vector<double> avg_percent_derivs;
    std::vector<double> total_time_derivs;
    std::vector<double> total_time_bp;
    std::vector<double> total_time_fp;
    // -----------------------------------------------------------------------------

    auto startTimer = std::chrono::high_resolution_clock::now();
    optimiser->verbose_output = true;

    // Arbitrary number of trials
    optimiser->keypoint_generator->ResetCache();
    // Load the task from CSV file
    yamlReader->LoadTaskFromFile(activeModelTranslator->model_name, 6, activeModelTranslator->full_state_vector, activeModelTranslator->residual_list);
    activeModelTranslator->InitialiseSystemToStartState(activeModelTranslator->MuJoCo_helper->master_reset_data);
    // Setup mj data objects
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);

    for(int i = 0; i < 100; i++){
        mj_step(activeModelTranslator->MuJoCo_helper->model, activeModelTranslator->MuJoCo_helper->master_reset_data);
    }

    if (!activeModelTranslator->MuJoCo_helper->CheckIfDataIndexExists(0)) {
        activeModelTranslator->MuJoCo_helper->AppendSystemStateToEnd(
                activeModelTranslator->MuJoCo_helper->master_reset_data);
    }
    // Perform any setup controls for this task
    std::vector<MatrixXd> initSetupControls = activeModelTranslator->CreateInitSetupControls(1000);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->master_reset_data,
                                                          activeModelTranslator->MuJoCo_helper->main_data);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->vis_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);

    // Create init optimisation controls
    std::vector<MatrixXd> init_opt_controls = activeModelTranslator->CreateInitOptimisationControls(horizon);
    activeModelTranslator->MuJoCo_helper->CopySystemState(activeModelTranslator->MuJoCo_helper->main_data,
                                                          activeModelTranslator->MuJoCo_helper->master_reset_data);
    activeModelTranslator->MuJoCo_helper->CopySystemState(
            activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0],
            activeModelTranslator->MuJoCo_helper->master_reset_data);

    keypoint_method saved_method = optimiser->activeKeyPointMethod;

    double old_cost;
    double new_cost_exact;
    std::vector<double> new_cost_approximated;
    std::vector<int> contact;
    std::string task_name = activeModelTranslator->model_name;

    double lambda_save = optimiser->lambda;

    // Rollout the nominal trajectory
    old_cost = optimiser->RolloutTrajectory(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0],
                                                true, init_opt_controls);

    // Compute dynamics derivatives fully.
    optimiser->GenerateDerivatives();
    yamlReader->SaveTrajecInformation(optimiser->A, optimiser->B,
                                      optimiser->X_old, optimiser->U_old,
                                      task_name + "/exact_derivs");

    // Save exact A and B matrices to file

    // Compute dynamics derivatives using key-points
    optimiser->activeKeyPointMethod.name = "adaptive_jerk";
    optimiser->activeKeyPointMethod.min_N = 2;
    optimiser->activeKeyPointMethod.max_N = 50;
    optimiser->SetCurrentKeypointMethod(optimiser->activeKeyPointMethod);

    optimiser->GenerateDerivatives();

    // Save approximated dynamics derivatives to file
    yamlReader->SaveTrajecInformation(optimiser->A, optimiser->B,
                                      optimiser->X_old, optimiser->U_old,
                                      task_name + "/approx_derivs_adaptive_jerk");

    yamlReader->SaveKeypointsToFile(task_name + "/keypoints_adaptive_jerk", 0, optimiser->keypoint_generator->keypoints);

//    for (int i = 1; i < 100; i++) {
//
//        optimiser->lambda = lambda_save;
//
//        // Do the optimisation with interpolated derivatives
//        // ------------------ Manual optimisation iteration - detect the contact change and suggest key-points based on this ------------------------
//        old_cost = optimiser->RolloutTrajectory(activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0],
//                                                true, init_opt_controls);
//
//        // Get the contact change list
//        contact.clear();
//        for(int t = 0; t < horizon; t++){
//            bool contact_found = activeModelTranslator->MuJoCo_helper->CheckPairForCollisions("goal", "piston_rod",
//                                                                                              activeModelTranslator->MuJoCo_helper->saved_systems_state_list[t]);
//            contact.push_back(contact_found);
//        }
//
//        // Set the optimiser to smooth contact
//        optimiser->smoothing_contact = true;
//        optimiser->smoothing = i;
//
//        // -----------------------------
//        std::vector<MatrixXd> optimised_controls = optimiser->Optimise(
//                activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], init_opt_controls, 1, 1,
//                horizon);
//
//
//        // Saving the data
//        std::string file_prefix = task_name + "/iter_0" + "/smoothing_contact_" + std::to_string(i);
//        yamlReader->SaveTrajecInformation(optimiser->A, optimiser->B,
//                                          optimiser->X_old, optimiser->U_old,
//                                          file_prefix);
//
//        new_cost_approximated.push_back(optimiser->new_cost);
//
//        // Set keypoint method to set interval 1 for exact derivatives
//        optimiser->activeKeyPointMethod.name = "set_interval";
//        optimiser->activeKeyPointMethod.min_N = 1;
//
//        optimiser->SetCurrentKeypointMethod(optimiser->activeKeyPointMethod);
//
//        // Reset the optimiser back to exact derivatives
//        optimiser->smoothing_contact = false;
//        optimiser->smoothing = 0;
//
//        // Do the optimisation with exact derivatives!
//        optimiser->lambda = lambda_save;
//        optimised_controls = optimiser->Optimise(
//                activeModelTranslator->MuJoCo_helper->saved_systems_state_list[0], init_opt_controls, 1, 1,
//                horizon);
//
//        // Saving the data
//        file_prefix = task_name + "/iter_0" + "/exact_derivs";
//        yamlReader->SaveTrajecInformation(optimiser->A, optimiser->B,
//                                          optimiser->X_old, optimiser->U_old,
//                                          file_prefix);
//
//        new_cost_exact = optimiser->new_cost;
//
//        // Reset keypoint method
//        optimiser->activeKeyPointMethod = saved_method;
//        optimiser->SetCurrentKeypointMethod(optimiser->activeKeyPointMethod);
//
//        // Update the trajectory
////        init_opt_controls = optimised_controls;
//    }

    // Save YAML file
    // old cost, new cost exact, new cost_1, new_cost_2 .....
    // contact list
//    YAML::Emitter out;
//
//    out << YAML::BeginMap;
//    out << YAML::Key << "old_cost";
//    out << YAML::Value << old_cost;
//
//    out << YAML::Key << "new_cost_exact";
//    out << YAML::Value << new_cost_exact;
//
//    out << YAML::Key << "new_cost_approx";
//    out << YAML::Value << new_cost_approximated;
//
//    out << YAML::Key << "contact";
//    out << YAML::Value << contact;
//
//    out << YAML::EndMap;
//
//    // Open a file for writing
//    std::string file_name = project_parent_path + "/savedTrajecInfo" + task_name + "/iter_0" + "/performance.yaml";
//
//    std::ofstream fout(file_name);
//    fout << out.c_str();
//    fout.close();

    return EXIT_SUCCESS;
}