%IK_best_solution_solver.m
% Finding best solution among 8 IK solutions

function q_next = IK_best_solution_solver(params, ik_sols, q, g_next, joint_vel_current, is_extra_task)
    best_cost = Inf;
    q_next = [];
    rejection_reasons = {};
    for i = 1:8
        ik_solution = ik_sols(:,i); % 6 element column vector with each row containing theta value
    
        %numerical validation
        if ~isreal(ik_solution) || any(~isfinite(ik_solution))
            continue;
        end
    
        % angular periodicity to find smallest delta_q
        delta_q = ik_solution - q;
        delta_q = atan2(sin(delta_q), cos(delta_q)); % makes sure that 179deg -> -179deg uses shortest angular displacement (2 deg bcs -179deg = 360-179= 181 deg) instead of (358 deg)
    
        % Skip candidates that cannot improve the current best solution
        if is_extra_task
            cost = norm(delta_q(1:3))^2 + 0.05*norm(delta_q(4:6))^2;  %penalise shoulder and elbow movement=> prefers wrist movement
        else
            cost = norm(delta_q); % Joint displacement cost
        end
        if cost >= best_cost
            continue;
        end
    
        % Forward kinematics validation
        q_candidate = q + delta_q;
        g_candidate = ur5FwdKin(q_candidate, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
        g_candidate_error = FINV(g_next)*g_candidate;
        xi_candidate = getXi(g_candidate_error);
        if any(~isfinite(xi_candidate)) || ~isreal(xi_candidate) || norm(xi_candidate(1:3)) > params.V_TOLERANCE ||  norm(xi_candidate(4:6)) > params.OMEGA_TOLERANCE
            continue;
        end
    
        %singularity check
        Jb = ur5BodyJacobian(q_candidate, params.ROBOT_TYPE, params.ACCESSORY_OFFSET); %body Jacobian
        % we check proximity to singularities to stop if so
        mu = manipulability(Jb, 'sigmamin'); 
        if ~isfinite(mu) || mu < params.MU_TOLERANCE
            continue;
        end
    
        % SAFETY check
        [is_safe_to_continue, failure_reason] = safety_check_robot(params, q, q_candidate, joint_vel_current);
        if ~is_safe_to_continue
            rejection_reasons{end+1} = sprintf('Solution %d: %s', i, failure_reason);
            continue;
        end
    
        best_cost = cost;
        q_next = q_candidate;
        %best_mu = mu;
    end
    if isempty(q_next)
        warning('IK Solver:NoFeasibleSolution', 'No feasible IK solution found.');
        for i = 1:numel(rejection_reasons)
            fprintf('%s\n', rejection_reasons{i});
        end
    end
end