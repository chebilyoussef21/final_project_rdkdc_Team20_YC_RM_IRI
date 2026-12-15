% move_robot_with_logs_and_safety.m
% -> this function moves the robot with all the safety checks and logs we used
%    in lab 1 such that we don't encounter any speed limit issue

function finalerr = move_robot_with_logs_and_safety(params, ur5, q_next, i, time_step)
    arguments
        params
        ur5
        q_next
        i = 0
        time_step = params.MVT_TIME_INTERVAL
    end
    % Read current joint angles
    current = ur5.get_current_joints();
    
    % Calculate required joint velocities
    required_velocity = abs(q_next - current) / time_step;
    
    % Check speed limit
    if max(required_velocity) > ur5.speed_limit
        warning('Configuration %d exceeds speed limit. Skipping.', i);
        return;
    end
    
    % Send movement command
    %fprintf('Moving to configuration %d...\n', i);
    ur5.move_joints(q_next, time_step);
    
    % Wait for movement to finish
    pause_time_sec = time_step / params.T_STEP_DIVIDER + params.T_STEP_SAFETY_RATIO * time_step; %divide it to make it faster if needed (i chose 1 for now for safety) and i added 0.5 just in case 
    %fprintf('Pausing for %d seconds to allow safe mvt..\n', pause_time_sec);
    pause(pause_time_sec);
    
    % Read actual joint angles
    actual = ur5.get_current_joints();
    
    %fprintf('Configuration %d completed.\n', i);
    disp(rad2deg(actual)');
end