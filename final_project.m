%final_project.m

function finalerr = final_project(params, ur5)
    finalerr = -1;

    % We start by setting robot to home configuration that we choose such that we limit any potential issue and make sure everything fits in workspace
    pause(2);
    ur5.switch_to_ros_control(); %in case we stopped program at pendant control earlier
    pause(2);
    disp("Starting robot at home");
    move_robot_with_logs_and_safety(params, ur5, params.HOME_CONFIGURATION, 0, 20); %20 so robot has enough time to go to home safely

    %STARTING Control:
    if ~params.SIMULATION
        %FIRST we switch to freedrive mode and pause to allow us to manually configure robot to starting position.
        move_robot_with_logs_and_safety(params, ur5, params.START_POSE, 0, 20); %20 so robot has enough time to go to home safely
        fprintf('switching to FREEEDRIVE MODE, get ready to position tool against cube. Pausing movement for %d seconds while we do this...\n', params.WAIT_FOR_PENDANT_CTRL);
        ur5.switch_to_pendant_control();
        pause(params.WAIT_FOR_PENDANT_CTRL);
        fprintf('Stop moving the robot, robot will start task in %d seconds\n', params.WAIT_FOR_PENDANT_CTRL/3);
        pause(params.WAIT_FOR_PENDANT_CTRL / 3);
        ur5.switch_to_ros_control();
        pause(2);
    else
        disp("Moving to start position (this is where we'd be manually driving robot using freedrive pendant ctrl)");
        move_robot_with_logs_and_safety(params, ur5, params.START_POSE, 0, 20);
    end

    % Depending on controller type requested, we run the controller to desired pose in which it will automatically handle push front 
    % WE INCLUDE transition to push back such that once the robot adjusts correctly to start push back action it then runs same command
    params.timer = tic;
    if strcmpi(params.CONTROLLER_TYPE, 'IK')
        disp('Executing first push (push front)');
        g_push_end = generate_push_pose(params, ur5, 'front'); 
        if isempty(g_push_end)
            warning('Operation aborted: Invalid pushing pose.');
            return;
        end
        err = ur5IKControl(params, g_push_end, ur5);
        if err < 0
            disp("ERROR in push front action");
            return
        end
        disp('Executing transition');
        poses = generate_transition_poses(params, g_push_end);
        if isempty(poses)
            disp("No transition poses found");
            return
        end
        for i = 1:numel(poses)
            fprintf("Step %d STARTING from transition", i);
            gdesired = poses{i};
            err = ur5IKControl(params, gdesired, ur5);
            if err < 0 
                disp("ERROR in transition action");
                return
            end
            fprintf("Step %d DONE from transition", i);
        end
        disp('Executing 2nd push (push back)');
        g_push_end = generate_push_pose(params, ur5, 'back');
        if isempty(g_push_end)
            warning('Operation aborted: Invalid pushing pose.');
            return;
        end
        err = ur5IKControl(params, g_push_end, ur5);
        if err < 0
            disp("ERROR in push back action");
            return
        end
    elseif strcmpi(params.CONTROLLER_TYPE, 'RR')
        %push front RR
        disp('Executing first push (push front)');
        g_push_end = generate_push_pose(params, ur5, 'front'); 
        if isempty(g_push_end)
            warning('Operation aborted: Invalid pushing pose.');
            return;
        end
        err = ur5RRControl(params, g_push_end, ur5);
        if err < 0
            disp("ERROR in push front action");
            return
        end
        input('Press ENTER to continue...', 's');
        %transition RR
        disp('Executing transition');
        poses = generate_transition_poses(params, g_push_end);
        if isempty(poses)
            disp("No transition poses found");
            return
        end
        for i = 1:numel(poses)
            fprintf("Step %d STARTING from transition", i);
            gdesired = poses{i};
            err = ur5RRControl(params, gdesired, ur5);
            if err < 0 
                disp("ERROR in transition action");
                return
            end
            fprintf("Step %d DONE from transition", i);
            input('Press ENTER to continue...', 's');
        end
        %push back RR
        disp('Executing 2nd push (push back)');
        g_push_end = generate_push_pose(params, ur5, 'back'); 
        if isempty(g_push_end)
            warning('Operation aborted: Invalid pushing pose.');
            return;
        end
        err = ur5RRControl(params, g_push_end, ur5);
        if err < 0
            disp("ERROR in push back action");
            return
        end
    else
        error('Invalid controller type');
    end

    %return HOME
    move_robot_with_logs_and_safety(params, ur5, params.HOME_CONFIGURATION, 0, 30); %20 so robot has enough time to go back to home safely
    finalerr = err;
    fprintf("\n=> Final Project Task DONE ! \n");
end
