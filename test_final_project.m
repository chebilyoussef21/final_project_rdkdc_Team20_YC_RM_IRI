%test_final_project.m
clear;
clc;

addpath(genpath(fileparts(mfilename('fullpath'))));

params = project_parameters();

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
%test_controller(params, ur5);
%test_push_movement(params, ur5);
%test_transition(params, ur5);
final_project(params, ur5);
disp("Done testing final project controller");
