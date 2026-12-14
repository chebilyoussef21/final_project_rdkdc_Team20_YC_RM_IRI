%final_project.m

function finalerr = final_project(params)
    %Initialize an object to interface with UR5e via ROS2 Jazzy
    ur5 = ur5_interface();
    pause(2);

    % We start by setting robot to home configuration that we choose
    % such that we limit any potential issue and make sure everything fits
    % in workspace
    home_config = [];
    move_robot_with_logs_and_safety(ur5, home_config, 0);

    %Obtain current position 
    p_current = ur5FwdKin(q, params.ROBOT_TYPE, accessory_offset);

    %STARTING Control:
    %FIRST we switch to freedrive mode and pause to allow us to 
    % manually configure robot to starting position.
    ur5.switch_to_pendant_control()
    pause(60);

    % Depending on controller type requested, we run the controller to
    % desired pose in which it will automatically handle push front 
    % WE INCLUDE transition to push back such that once the robot adjusts 
    % correctly to start push back action it then runs same command
    if strcmpi(params.CONTROLLER_TYPE, 'IK')
        %push front
        gdesired = PUSH_DISTANCE ; %give its front +3 cm
        ur5IKControl(params, gdesired, K_RR_CONTROLLER, ur5, params.ROBOT_TYPE, accessory_offset);
        %transition 
        transition(CUBE_WIDTH, TRANSITION_CLEARANCE); %give cube width and safety clearance
        %push back
        gdesired = PUSH_DISTANCE ; %give its front +3 cm
        ur5IKControl(params, gdesired, K_RR_CONTROLLER, ur5, params.ROBOT_TYPE, accessory_offset);
    elseif strcmpi(params.CONTROLLER_TYPE, 'RR')
        %push front
        gdesired = PUSH_DISTANCE; %give its front +3 cm
        ur5RRControl(params, gdesired, K_RR_CONTROLLER, ur5, params.ROBOT_TYPE, accessory_offset);
        %transition 
        transition(CUBE_WIDTH, TRANSITION_CLEARANCE); %give cube width and safety clearance
        %push back
        gdesired = PUSH_DISTANCE ; %give its front +3 cm
        ur5RRControl(params, gdesired, K_RR_CONTROLLER, ur5, params.ROBOT_TYPE, accessory_offset);
    else
        error('Invalid controller type');
    end
    fprintf("\n=> Final Project Task DONE ! \n");
end
