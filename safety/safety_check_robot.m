
%if we encounter any error we return False otherwise return True at the end
%once we finish all checks

function [safe_to_continue, failure_reason] = safety_check_robot(params, q_current, q_next, joint_vel_current)
    safe_to_continue = false; % Assume movement is unsafe until all checks pass
    failure_reason = '';

    % consistent vector dimensions
    q_current = q_current(:);
    q_next = q_next(:);
    joint_vel_current = joint_vel_current(:);
    
    % Invalid numerical values
    % 1. INPUT DIMENSIONS
    if numel(q_current) ~= 6 || numel(q_next) ~= 6 || numel(joint_vel_current) ~= 6 || numel(params.ACCESSORY_OFFSET) ~= 3
        failure_reason = 'Invalid input dimensions.';
        return;
    end
    % 2. NUMERICAL VALIDITY
    values = [q_current; q_next; joint_vel_current; params.ACCESSORY_OFFSET(:)];
    if any(isnan(values)) || any(isinf(values)) || ~isreal(values)
        failure_reason = 'Invalid numerical values.';
        return;
    end
    % 3. TIME INTERVAL
    time_interval = params.T_STEP;
    if ~isscalar(time_interval) || ~isreal(time_interval) || ~isfinite(time_interval) || time_interval <= 0
        failure_reason = 'Invalid time interval.';
        return;
    end

    % LIMITS
    % making sure safety limits are established
    if isempty(params.JOINT_MIN) || isempty(params.JOINT_MAX) || isempty(params.JOINT_VEL_LIMIT) || isempty(params.JOINT_ACC_LIMIT) || isempty(params.CARTESIAN_VEL_LIMIT)
        failure_reason = 'Safety limits not configured.';
        return;
    end

    % joint position limits
    if any(q_current < params.JOINT_MIN(:) | q_current > params.JOINT_MAX(:)) || any(q_next < params.JOINT_MIN(:) | q_next > params.JOINT_MAX(:))
        failure_reason = 'Joint position limit exceeded.';
        return;
    end

    % joint velocity limits
    joint_vel_next = (q_next - q_current) / time_interval; % JOINT VELOCITY
    if any(abs(joint_vel_next) > params.JOINT_VEL_LIMIT(:))
        failure_reason = sprintf('Joint velocity limit exceeded. Calculated velocity: %.16f, Velocity limit: %.16f', max(abs(joint_vel_next)), max(params.JOINT_VEL_LIMIT(:)));
        return;
    end

    % joint acceleration limits
    joint_acc_next = (joint_vel_next - joint_vel_current) / time_interval; % JOINT ACCELERATION
    if any(abs(joint_acc_next) > params.JOINT_ACC_LIMIT(:))
        failure_reason = 'Joint acceleration limit exceeded.';
        return;
    end

    % cartesian velocity limits
    g_current = ur5FwdKin(q_current, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
    p_current = g_current(1:3,4);
    g_next = ur5FwdKin(q_next, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
    p_next = g_next(1:3,4);
    cartesian_vel = (p_next - p_current) / time_interval; % CARTESIAN VELOCITY
    if norm(cartesian_vel) > params.CARTESIAN_VEL_LIMIT
        failure_reason = 'Cartesian velocity limit exceeded.';
        return;
    end

    % Checking calculated quantities (last check)
    calculated_values = [joint_vel_next; joint_acc_next; cartesian_vel];
    if any(~isfinite(calculated_values)) || ~isreal(calculated_values)
        failure_reason = 'Invalid calculated values.';
        return;
    end

    if ~collision_check(params, p_current, p_next)
        failure_reason = 'COLLISION.';
        return;
    end
    
    safe_to_continue = true; % all checks passed and controller is safe to continue
end
