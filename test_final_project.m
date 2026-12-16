%test_final_project.m
clear;
clc;

addpath(genpath(fileparts(mfilename('fullpath'))));

params = project_parameters();

%Prep animated plots for singularity checking
figure;
tiledlayout(2,1);
%plot 1: joint 5 vs time
nexttile;
params.h_q5 = animatedline('LineWidth', 1.5);
yline(0, 'r--');
yline(180, 'r--');
yline(-180, 'r--');
xlabel('Time (s)');
ylabel('Joint 5 (deg)');
grid on;
%plot 2: mu vs time
nexttile;
params.h_mu = animatedline('LineWidth', 1.5);
yline(params.MU_TOLERANCE, 'r--');
xlabel('Time (s)');
ylabel('Minimum singular value');
grid on;

% TEST with retry mechanism
disp("Testing final project controller");
MAX_TRIES = 5;
for i = 1:MAX_TRIES
    try
        % Initialize robot interface
        ur5 = ur5_interface();
        pause(2);
        break
    catch ME
        fprintf('\nAttempt %d failed:\n', i);
        fprintf('%s\n', ME.message);
        if i == MAX_TRIES
            rethrow(ME);
        end
        pause(1);
    end
end
disp("UR5 INITIALIZED ");

%To find best home config
%{
ur5.switch_to_pendant_control();
input('Press ENTER to continue...', 's');
disp("CURRENT JOINTS:");
q=ur5.get_current_joints();
disp(q);
disp("CURRENT POSE with fwd kins of current joints");
disp(ur5FwdKin(q,params.ROBOT_TYPE, params.ACCESSORY_OFFSET))
%}

%Switch to ros control in case we stopped program at pendant control earlier
ur5.switch_to_ros_control(); 
pause(2);

%test_controller(params, ur5);
%test_push_movement(params, ur5);
%test_transition(params, ur5);
%test_extra_task(params, ur5);
final_project(params, ur5);

disp("Done testing final project controller");
