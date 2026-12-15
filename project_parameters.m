%project_parameters.m

function params = project_parameters()
    params = struct();

    params.EXTRA_TASK_GESTURE = 'heart';
    
    params.SIMULATION = false;
    if params.SIMULATION
        params.T_STEP_DIVIDER = 1; %makes steps quicker but this guard is to make sure we don't run this IRL to not cause issues
        params.T_STEP_SAFETY_RATIO = 0.25;
        params.START_POSE = deg2rad([0; -60; 120; -60; 90; 0]);
    else
        params.WAIT_FOR_PENDANT_CTRL = 15;
        params.T_STEP_DIVIDER = 1;
        params.T_STEP_SAFETY_RATIO = 0.5; %we add 25% of time step in pause after movement
        params.START_POSE = [-0.7536; -1.7936; -2.2889; 4.0520; -0.5382; -3.8450];
    end

    %robot config
    params.ROBOT_TYPE = 'ur5';
    params.HOME_CONFIGURATION = deg2rad([-70; -70; -120; 200; -45; -200]);
    %params.HOME_CONFIGURATION = [-0.6757; -1.9436; -2.2259; 3.1648; -0.0414; -3.8183];
    params.LINK_TO_HEEL_DISTANCE = 0.16;
    params.ACCESSORY_OFFSET = [0.125, 0.05, 0]; % OFFSET X, Y, Z  ==> todo
    %params.ACCESSORY_ANGLE = 0;    % todo
    
    % controller parameters
    params.CONTROLLER_TYPE = 'RR'; % 'RR' for resolved rate controller and 'IK' for inverse kinematics controller
    %shared
    params.T_STEP = 0.5;                       % Time step (s)
    params.V_TOLERANCE = 0.001;                % translational tolerance (m)
    params.OMEGA_TOLERANCE = deg2rad(1);       % rotational tolerance (rad)
    params.MU_TOLERANCE = 0.01;                % singularity threshold
    %separate
    params.K_RR_CONTROLLER = 0.5;
    params.RR_MAX_ITERATIONS = 300;               % max # of iterations
    params.NUM_IK_WAYPOINTS = 20; %20;
    
    % controller safety check parameters 
    params.JOINT_MIN = - 2*pi*ones(6,1);           % todo
    params.JOINT_MAX = 2*pi*ones(6,1);             % todo
    params.JOINT_VEL_LIMIT = 0.20;
    params.JOINT_ACC_LIMIT = 0.5;                  % todo
    params.CARTESIAN_VEL_LIMIT = 0.5;             % todo

    % Task scene params
    params.CUBE_WIDTH = 0.13;             % 13 cm
    params.PUSH_DISTANCE = 0.03;          % 3 cm
    params.TRANSITION_CLEARANCE = 0.05;   % 5 cm
    params.RETRACTION_DISTANCE = params.TRANSITION_CLEARANCE; %retraction for transition
    params.LIFT_DISTANCE = params.CUBE_WIDTH + params.TRANSITION_CLEARANCE + params.ACCESSORY_OFFSET(2); %(cube_width=cube_height => cube_height/2 bcs center push * 2 for safety , 2/2=1)
    params.TRAVERSAL_DISTANCE = params.CUBE_WIDTH + 2*params.RETRACTION_DISTANCE + params.LINK_TO_HEEL_DISTANCE + params.ACCESSORY_OFFSET(1)/2; %moving across cube in transition

    %for movement with safety (speed limit avoidance)
    params.MVT_TIME_INTERVAL = 10;        % seconds
end