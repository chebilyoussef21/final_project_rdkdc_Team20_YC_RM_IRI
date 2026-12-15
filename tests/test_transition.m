%test_transition.m
% FOR RVIZ SIMULATION ONLY

function test_transition(params, ur5)
    disp('Testing transition movement');
    
    % Test movement to first pose => HOME CONFIGURATION
    q_home = params.HOME_CONFIGURATION;
    move_robot_with_logs_and_safety(params, ur5, q_home, 0, 20);
    
    %intermediate starting position to mimic freedrive manual control for simulation
    q_start = params.SIMULATION_START_POSE;
    move_robot_with_logs_and_safety(params, ur5, q_start, 0, 20);
    
    % Retrieve initial tool pose
    q = ur5.get_current_joints();
    q = q(:);
    g_transition_start = ur5FwdKin(q, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
    
    % Generate desired poses
    poses = generate_transition_poses(params, g_transition_start);
    if isempty(poses)
        disp("No transition poses found");
        return
    end

    params.timer = tic;
        
    %Execute push movement
    gdesired = [];
    switch params.CONTROLLER_TYPE
        case 'RR'
            for i = 1:numel(poses)
                gdesired = poses{i};
                finalerr = ur5RRControl(params, gdesired, ur5);
                if finalerr < 0
                    warning('Transition failed at movement %d.', i);
                    return;
                end
            end
        case 'IK'
            for i = 1:numel(poses)
                gdesired = poses{i};
                finalerr = ur5IKControl(params, gdesired, ur5);
                if finalerr < 0
                    warning('Transition failed at movement %d.', i);
                    return;
                end
            end
        otherwise
            error('Invalid controller type.');
    end
    
    execution_time = toc;
    
    % Error reporting
    [has_converged, pos_error, rot_error, xi] = convergence_checker(params, ur5, gdesired);
    
    fprintf('\n--- TRANSITION MOVEMENT TEST RESULTS ---\n');
    fprintf('Controller: %s\n', params.CONTROLLER_TYPE);
    fprintf('Converged: %d\n', has_converged);
    fprintf('Controller succeeded: %d\n', finalerr >= 0);
    fprintf('Desired displacement: %.4f m\n', params.PUSH_DISTANCE);
    fprintf('Positional error: %.6f m\n', pos_error);
    fprintf('Rotational error: %.6f\n', rot_error);
    fprintf('Execution time: %.2f s\n', execution_time);
end