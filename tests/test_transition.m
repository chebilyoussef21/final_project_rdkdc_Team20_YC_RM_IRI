%test_transition.m
% FOR RVIZ SIMULATION ONLY

function test_transition(params, ur5)
    disp('Testing transition movement');
    pause(2);
    ur5.switch_to_ros_control(); %in case we stopped program at pendant control earlier
    pause(2);

    
    % Test movement to first pose => HOME CONFIGURATION
    disp("Starting robot at home");
    move_robot_with_logs_and_safety(params, ur5, params.HOME_CONFIG, 0, 15);
    
    %intermediate starting position to mimic freedrive manual control for simulation
    disp("going to start position");
    move_robot_with_logs_and_safety(params, ur5, params.START_CONFIG, 0, 15);
    
    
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