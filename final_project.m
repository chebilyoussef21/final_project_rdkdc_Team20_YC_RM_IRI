%final_project.m

function finalerr = final_project(params, ur5)
    finalerr = -1;

    % We start by setting robot to home configuration that we choose such that we limit any potential issue and make sure everything fits in workspace
    %disp("Starting robot at home");
    %move_robot_with_logs_and_safety(params, ur5, params.HOME_CONFIG, 0, params.FIRST_MOVEMENT_TIME_STEP); %20 so robot has enough time to go to home safely

    %STARTING Control:
    if ~params.SIMULATION
        disp("Starting robot at our custom start position");
        move_robot_with_logs_and_safety(params, ur5, params.START_CONFIG, 0, params.FIRST_MOVEMENT_TIME_STEP); %20 so robot has enough time to go to home safely
        fprintf('switching to FREEEDRIVE MODE, get ready to position tool against cube. Pausing movement for %d seconds while we do this...\n', params.WAIT_FOR_PENDANT_CTRL);
        ur5.switch_to_pendant_control(); %we switch to freedrive mode and pause to allow us to manually configure robot to starting position.
        pause(params.WAIT_FOR_PENDANT_CTRL);
        input('Press ENTER to continue...', 's'); %we switch back to ros control to control robot with program
        ur5.switch_to_ros_control();
        pause(2);
    else
        disp("Moving to start position (this is where we'd be manually driving robot using freedrive pendant ctrl)");
        move_robot_with_logs_and_safety(params, ur5, params.START_CONFIG, 0, 20);
    end

    % PUSH CUBE TO FRONT -> TRANSITION TO OPPOSITE SIDE OF CUBE -> PUSH CUBE TO BACK
    params.timer = tic;
    push_front_err = push_cube(params, ur5, 'front');
    transition_err= transition_to_other_side_of_cube(params, ur5);
    push_back_err = push_cube(params, ur5, 'back');

    %return HOME
    push_cube(params, ur5, 'front', params.TRANSITION_CLEARANCE(2));
    move_robot_with_logs_and_safety(params, ur5, params.HOME_CONFIG, 0, 30); %20 so robot has enough time to go back to home safely
    finalerr = push_front_err && transition_err && push_back_err;
    fprintf("\n=> Final Project Task DONE ! \n");
end
