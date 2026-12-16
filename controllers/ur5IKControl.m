%ur5IKcontrol.m

function finalerr = ur5IKControl(params, g_desired, ur5, is_extra_task)
    arguments
        params
        g_desired
        ur5
        is_extra_task = false
    end
    finalerr = -1; % Assume error until convergence reached
    
    q = ur5.get_current_joints(); %current joint angles
    q = q(:);
    g_init = ur5FwdKin(q, params.ROBOT_TYPE, params.ACCESSORY_OFFSET); % current end-effector pose

    joint_vel_current = zeros(6,1); %current joint velocities
    for k = 1:params.NUM_IK_WAYPOINTS
        s = k / params.NUM_IK_WAYPOINTS; % interpolation parameter

        q = ur5.get_current_joints(); %current joint angles
        q = q(:);

        %Cartesian waypoint generation to find next desired position (to use later to find next joint movement)
        g_next = trajectory_interpolation(s, g_init, g_desired);

        % Inverse Kinematics
        ik_sols = ur5InvKin(g_next, params.ROBOT_TYPE, params.ACCESSORY_OFFSET); % gives us 8 solutions

        % Finding best solution among 8 IK solutions
        q_next = IK_best_solution_solver(params, ik_sols, q, g_next, joint_vel_current, is_extra_task);

        %if none of the solutions work then we abort
        if isempty(q_next)
            warning('IK controller aborted: No feasible IK solution found.');
            return;
        end
        q_dot = (q_next - q) / params.T_STEP;
    
        % we command robot to next joint config
        move_robot_with_logs_and_safety(params, ur5, q_next, k, params.T_STEP);
        
        % Post command movement convergence check to next pose (making sure we keep straight path)
        [has_converged, pos_error, rot_error, xi] = convergence_checker(params, ur5, g_next);
        if ~has_converged
            warning('IK controller aborted: Waypoint tolerance not achieved.');
            return;
        end

        %saving this to use in next iteration
        joint_vel_current = q_dot;

        % LOG for controller progress -> used this for debugging
        fprintf('Iteration %d: pos_error = %.4f cm, rot_error = %.6f\n', k, 100*pos_error, rot_error);
    end
    
    % Verify final convergence using actual robot configuration
    [has_converged, pos_error, rot_error, xi] = convergence_checker(params, ur5, g_desired);
    if has_converged
        finalerr = 100*pos_error; %final positional error in cm
        disp('Controller succeeded: Final waypoint reached');
        fprintf('Final positional error: %.4f cm\n', finalerr);
        fprintf('Final rotational error: %.6f\n', rot_error);
    else
        warning('Controller failed: Final pose tolerance not achieved.');
    end
end