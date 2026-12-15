%test_home_config_candidates.m

clear;
clc;
% Initialize the UR interface
ur5 = ur5_interface();
pause(3);

params = project_parameters();

%choose candidates
zero_config = zeros(6,1);
tool_oriented_towards_base_x = deg2rad([0; -60; 120; -60; 0; 0]);

CONFIG_CANDIDATE = tool_oriented_towards_base_x;

%Start movement
move_robot_with_logs_and_safety(params, ur5, CONFIG_CANDIDATE, 0, 20);
pause(25);
disp('DONE moving to 0 configuration');

q = ur5.get_current_joints();
disp(rad2deg(q));

gst0 = ur5.get_current_transformation('base_link','tool0');
disp("THIS IS GST0:")
disp(gst0);