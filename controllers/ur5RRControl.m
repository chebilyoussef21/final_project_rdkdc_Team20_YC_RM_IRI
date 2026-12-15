%ur5RRControl.m

function finalerr = ur5RRControl(params, g_desired, ur5)
    finalerr = -1; % Assume error until convergence reached
    
    K = params.K_RR_CONTROLLER;

    joint_vel_current = zeros(6,1);
    for k = 1:params.RR_MAX_ITERATIONS
        q = ur5.get_current_joints(); %current joint angles
        q = q(:);

        %Convergence checker
        [has_converged, pos_error, rot_error, xi] = convergence_checker(params, ur5, g_desired);
        if has_converged
            finalerr = 100*pos_error; %final positional error in cm
            fprintf('Convergence achieved after %d iterations\n', k);
            fprintf('Final positional error: %.4f cm\n', finalerr);
            fprintf('Final rotational error: %.6f\n', rot_error);
            return;
        end

        %otherwise we continue with RR control
        % Jacobian calculation to use later to find next joint movement
        Jb = ur5BodyJacobian(q, params.ROBOT_TYPE, params.ACCESSORY_OFFSET); %body Jacobian

        % we check proximity to singularities to stop if so
        mu = manipulability(Jb, 'sigmamin'); 
        if ~isfinite(mu) || mu < params.MU_TOLERANCE
            disp('Controller aborted: Near singularity');
            return;
        end
        %adding points to live plot for singularity debugging (transition)
        if isfield(params, 'h_mu') && isfield(params, 'h_q5')
            addpoints(params.h_q5, toc(params.timer), rad2deg(q(5)));
            addpoints(params.h_mu, toc(params.timer), mu);
            drawnow limitrate;
        end
    
        % we compute the desired joint velocities & scale them to see if they exceed the speed limit
        if ~isreal(xi) || any(~isfinite(xi))
            warning('RR controller aborted: Invalid error twist.');
            return;
        end
        q_dot = -K*(Jb\xi); 
        max_speed = max(abs(q_dot));
        effective_limit = 0.999 * params.JOINT_VEL_LIMIT; %to avoid small matlab precision issues
        if max_speed > effective_limit
            q_dot = q_dot * (effective_limit / max_speed);
        end
    
        % Discrete-time resolved rate control
        q_next = q + params.T_STEP * q_dot;

        % SAFETY check
        is_safe_to_continue = safety_check_robot(params, q, q_next, joint_vel_current);
        if ~ is_safe_to_continue
            warning('RR controller aborted: Safety check failed.');
            return;
        end
    
        % we command robot to next joint config
        move_robot_with_logs_and_safety(params, ur5, q_next, k, params.T_STEP);

        %saving this to use in next iteration
        joint_vel_current = q_dot;

        % LOG for controller progress -> used this for debugging
        fprintf('Iteration %d: pos_error = %.4f cm, rot_error = %.6f\n', k, 100*pos_error, rot_error);
    end

    % Verify final convergence using actual robot configuration
    [has_converged, pos_error, rot_error, xi] = convergence_checker(params, ur5, g_desired);
    if has_converged
        finalerr = 100*pos_error; %final positional error in cm
        disp('Controller succeeded: Desired pose reached');
        fprintf('Final positional error: %.4f cm\n', finalerr);
        fprintf('Final rotational error: %.6f\n', rot_error);
    else
        warning('Controller failed: Maximum iterations reached');
    end
end