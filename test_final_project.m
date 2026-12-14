%test_final_project.m
clear;
clc;

addpath(genpath(fileparts(mfilename('fullpath'))));

params = project_parameters();

% TEST with retry mechanism
disp("Testing final project controller");
for i = 1:3
    try
        % Initialize robot interface
        ur5 = ur5_interface();
        pause(2);
        test_controller(params, ur5);
        %final_project(params);
        break
    catch ME
        fprintf('\nAttempt %d failed:\n', i);
        fprintf('%s\n', ME.message);
        if i == 3
            rethrow(ME);
        end
        pause(1);
    end
end
disp("Done testing final project controller");
