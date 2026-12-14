%test_controllers.m
% FOR RVIZ SIMULATION ONLY

function test_controller(params, ur5)    
    % Sample poses provided in assignment
    g_start = [
        0 -1  0  0.25;
        -1  0  0  0.60;
        0  0 -1  0.22;
        0  0  0  1
        ];
    
    g_target = [
        0 -1  0  0.40;
        -1  0  0  0.45;
        0  0 -1  0.22;
        0  0  0  1
        ];

    % Test movement to first pose => HOME CONFIGURATION
    tic;
    q_home = params.HOME_CONFIGURATION;
    move_robot_with_logs_and_safety(params, ur5, q_home);

    q_initial = ur5.get_current_joints();
    q_initial = q_initial(:);
    disp('Initial joint angles (degrees):');
    disp(rad2deg(q_initial));
    Jb = ur5BodyJacobian(q_initial, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
    mu = manipulability(Jb, 'sigmamin');
    fprintf('Initial manipulability: %.8f\n', mu);
    fprintf('Manipulability threshold: %.8f\n', params.MU_TOLERANCE);
    
    switch params.CONTROLLER_TYPE
        case 'RR'
            finalerr = ur5RRcontrol(params, g_start, params.K_RR_CONTROLLER, ur5);
        case 'IK'
            finalerr = ur5IKControl(params, g_start, ur5);
        otherwise
            error('Invalid controller type.');
    end
    
    execution_time = toc;
    
    % Error reporting
    [has_converged, pos_error, rot_error, ~] = convergence_checker(params, ur5, g_start);
    
    fprintf('\n--- TEST RESULTS ---\n');
    fprintf('Controller: %s\n', params.CONTROLLER_TYPE);
    fprintf('Converged: %d\n', has_converged);
    fprintf('Positional error: %.6f m\n', pos_error);
    fprintf('Rotational error: %.6f\n', rot_error);
    fprintf('Execution time: %.2f s\n', execution_time);
end