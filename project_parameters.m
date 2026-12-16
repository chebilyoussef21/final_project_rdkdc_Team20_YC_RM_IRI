%project_parameters.m

%WHITEBOARD SAFE DISTANCE WITH CUBE IN CENTER = 30 cm (whiteboard edge)

function params = project_parameters()
    params = struct();

    % Main params to change
    params.SIMULATION = false;
    params.ROBOT_TYPE = 'ur5';
    params.CONTROLLER_TYPE = 'RR'; % 'RR' for resolved rate controller and 'IK' for inverse kinematics controller
    params.PUSH_METHOD = 2; % 1 for pushing with z of end effector. 2 for pushing with pen (ee y axis)
    params.EXTRA_TASK_GESTURE = 'heart';
    params.FIRST_MOVEMENT_TIME_STEP = 30;

    if params.SIMULATION
        params.T_STEP_DIVIDER = 1; %makes steps quicker but this guard is to make sure we don't run this IRL to not cause issues
        params.T_STEP_SAFETY_RATIO = 0;
        %params.START_CONFIG = deg2rad([0; -60; 120; -60; 90; 0]);
    else
        params.WAIT_FOR_PENDANT_CTRL = 0; % 0 since we added input listener now but should be > 0 for extra security
        params.T_STEP_DIVIDER = 1; %in case we want to speed up movement
        params.T_STEP_SAFETY_RATIO = 0.05; %we add 10% of time step in pause after movement
    end

    %robot config
    params.HOME_CONFIG = deg2rad([-90; -90; -90; -180; -90; -180]);
    %params.HOME_CONFIG = deg2rad([-70; -70; -120; 0; -45; -200]);
    params.HOME_POSE = [0.5518    0.3310    0.7655   -0.0389;
                       -0.6565   -0.3938    0.6434    0.3439;
                        0.5144   -0.8575    0.0000    0.6018;
                        0         0         0         1.0000];
    params.UR5_ORIG_HOME_CONFIG = [0; -pi/2; 0; -pi/2; 0; 0];
    if params.PUSH_METHOD == 1
        params.START_CONFIG = deg2rad([-80; -90; -120; -90; -90; -180]); %[-0.7536; -1.7936; -2.2889; 4.0520; -0.5382; -3.8450];
    elseif params.PUSH_METHOD == 2
        params.START_CONFIG = deg2rad([-80; -85; -130; -55; 90; -180]);
    end
    params.START_POSE = [-0.0786   -0.9796    0.1849   -0.0965;
                         -0.0773    0.1909    0.9786    0.3574;
                         -0.9939    0.0626   -0.0907   -0.0217;
                          0         0         0         1.0000];
    params.LINK_TO_HEEL_DISTANCE = 0.145; % heel as in back of wrist but we use 'heel' bcs push back with method 1 looks like backheel
    params.ACCESSORY_OFFSET = [0.025, -0.05, 0.125]; % OFFSET X (width of pen), Y (length of pen holder), Z (height of pen and pen holder)
    %params.ACCESSORY_ANGLE = 0;    % todo
    
    % controller parameters
    %shared
    params.T_STEP = 0.5;                       % Time step (s)
    params.V_TOLERANCE = 0.001;                % translational tolerance (m)
    params.OMEGA_TOLERANCE = deg2rad(1);       % rotational tolerance (rad)
    params.MU_TOLERANCE = 0.01;                % singularity threshold
    %separate
    params.K_RR_CONTROLLER = 0.5;
    params.RR_MAX_ITERATIONS = 300;               % max # of iterations
    params.NUM_IK_WAYPOINTS = 30;
    
    % controller safety check parameters 
    params.JOINT_MIN = - 2*pi*ones(6,1);           % todo
    params.JOINT_MAX = 2*pi*ones(6,1);             % todo
    params.JOINT_VEL_LIMIT = 0.20;
    params.JOINT_ACC_LIMIT = 0.5;                  % todo
    params.CARTESIAN_VEL_LIMIT = 0.5;             % todo
    params.COLLISION_TOLERANCE = [0, 0, 0.03];

    % Task scene & Transition params
    params.DRAW_CONFIG = deg2rad([-80; -104; -125; -40; 90; -180]);
    params.TABLE_ORIGIN_Z = 0;
    params.CUBE_WIDTH = 0.13;             % 13 cm
    params.PUSH_DISTANCE = 0.03;          % 3 cm
    params.TRANSITION_CLEARANCE = [0.05, 0.02, 0.10];   % 5,2,10 cm
    params.RETRACTION_DISTANCE = params.TRANSITION_CLEARANCE(1); %retraction for transition
    params.LIFT_DISTANCE = params.CUBE_WIDTH / 2 + params.TRANSITION_CLEARANCE(3);  %cube_width=cube_height 
    if params.PUSH_METHOD == 1
        params.TRAVERSAL_DISTANCE = params.CUBE_WIDTH + 2*params.RETRACTION_DISTANCE + params.LINK_TO_HEEL_DISTANCE + params.ACCESSORY_OFFSET(3); %moving across cube in transition
        params.TRANSITION_LOWERING_OFFSET = 0.06; %to make sure
    elseif params.PUSH_METHOD == 2
        params.TRAVERSAL_DISTANCE = params.CUBE_WIDTH + 2*params.RETRACTION_DISTANCE; %moving across cube in transition
    end

    %for movement with safety (speed limit avoidance)
    params.MVT_TIME_INTERVAL = 10;        % seconds

    %EXTRA TASK Drawing params
    params.DRAWING_SURFACE = 'XY';
    params.DRAWING_SCALE = 0.0035;
    params.DRAWING_CLEARANCE = 0.05;
end