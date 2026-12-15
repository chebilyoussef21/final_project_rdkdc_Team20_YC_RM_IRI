%test_push_movement.m
% FOR RVIZ SIMULATION ONLY

function test_push_movement(params, ur5)
    disp('Testing pushing movement');

    % Test movement to first pose => HOME CONFIGURATION
    q_home = params.HOME_CONFIGURATION;
    move_robot_with_logs_and_safety(params, ur5, q_home);

    q_start = deg2rad([0; -60; 90; -30; -90; 0]);
    move_robot_with_logs_and_safety(params, ur5, q_start);
    
    % Generate desired pushing endpoint
    g_push_end = generate_push_pose(params, ur5);
    
    %Execute push movement
    tic;
    switch params.CONTROLLER_TYPE
        case 'RR'
            finalerr = ur5RRcontrol(params, g_push_end, params.K_RR_CONTROLLER, ur5);
        case 'IK'
            finalerr = ur5IKControl(params, g_push_end, ur5);
        otherwise
            error('Invalid controller type.');
    end
    
    execution_time = toc;
    
    % Error reporting
    [has_converged, pos_error, rot_error, xi] = convergence_checker(params, ur5, g_push_end);
    
    fprintf('\n--- PUSH MOVEMENT TEST RESULTS ---\n');
    fprintf('Controller: %s\n', params.CONTROLLER_TYPE);
    fprintf('Converged: %d\n', has_converged);
    fprintf('Controller succeeded: %d\n', finalerr >= 0);
    fprintf('Desired displacement: %.4f m\n', params.PUSH_DISTANCE);
    fprintf('Positional error: %.6f m\n', pos_error);
    fprintf('Rotational error: %.6f\n', rot_error);
    fprintf('Execution time: %.2f s\n', execution_time);
end