%project_parameters.m\

function params = project_parameters()
    params = struct();
    %robot config
    params.ROBOT_TYPE = 'ur5';
    params.HOME_CONFIGURATION = deg2rad([0; -90; 90; -90; -90; 0]);
    params.ACCESSORY_OFFSET = [0, 0, 0]; % OFFSET X, Y, Z  ==> todo
    %params.ACCESSORY_ANGLE = 0;    % todo
    
    % controller parameters
    params.CONTROLLER_TYPE = 'IK'; % 'RR' for resolved rate controller and 'IK' for inverse kinematics controller
    %shared
    params.T_STEP = 0.5;                       % Time step (s)
    params.V_TOLERANCE = 0.001;                % translational tolerance (m)
    params.OMEGA_TOLERANCE = deg2rad(1);       % rotational tolerance (rad)
    params.MU_TOLERANCE = 0.01;                % singularity threshold
    %separate
    params.K_RR_CONTROLLER = 0.5;
    params.RR_MAX_ITERATIONS = 300;               % max # of iterations
    params.NUM_IK_WAYPOINTS = 20;
    
    % controller safety check parameters 
    params.JOINT_MIN = - 2*pi*ones(6,1);           % todo
    params.JOINT_MAX = 2*pi*ones(6,1);             % todo
    params.JOINT_VEL_LIMIT = 0.20;
    params.JOINT_ACC_LIMIT = 0.5;                  % todo
    params.CARTESIAN_VEL_LIMIT = 0.5;             % todo

    % Task scene params
    params.CUBE_WIDTH = 0.13;             % 13 cm
    params.PUSH_DISTANCE = 0.03;          % 3 cm
    params.RETRACTION_DISTANCE = 0.03; %transition clearance
    
    %for movement with safety (speed limit avoidance)
    params.MVT_TIME_INTERVAL = 10;        % seconds
end