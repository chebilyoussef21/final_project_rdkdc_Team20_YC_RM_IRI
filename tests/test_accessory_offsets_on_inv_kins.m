%test_accessory_offsets_on_inv_kins.m
clear;
clc;

ROBOT_TYPES = {'ur5', 'ur5e'};

% Local accessory offsets (meters)
ACCESSORY_OFFSETS = [
    0,   0,   0;
    0.1, 0,   0;
    0,   0.1, 0;
    0,   0,   0.1;
    0.1, 0.2, 0.3
    ];

n_tests = 1000;
% Use identical random configurations for fair comparison
rng(1);
configs = (rand(6, n_tests) * 2*pi) - pi;

for r = 1:length(ROBOT_TYPES)
    ROBOT_TYPE = ROBOT_TYPES{r};

    fprintf('\n========================================\n');
    fprintf('TESTING FOR %s\n', upper(ROBOT_TYPE));
    fprintf('========================================\n');

    for j = 1:size(ACCESSORY_OFFSETS, 1)
        accessory_dims = ACCESSORY_OFFSETS(j, :);
        errors = zeros(6,1);

        for i = 1:n_tests
            q = configs(:,i);

            % Forward kinematics with accessory offset
            gBaseTool = ur5FwdKin(q, ROBOT_TYPE, accessory_dims);

            % Inverse kinematics with accessory offset
            q_sol = ur5InvKin(gBaseTool, ROBOT_TYPE, accessory_dims);

            % Find closest matching joint configuration
            [~, min_error_i] = min(vecnorm(q - q_sol, 1));

            % Accumulate absolute joint errors
            errors = errors + abs(q_sol(:,min_error_i) - q);
        end

        avg_errors = errors / n_tests;

        fprintf('\nTest %d - Accessory offsets: [%.2f %.2f %.2f] m\n', j, accessory_dims);
        fprintf('Average Joint Errors (rad): ');
        fprintf('[%.3e %.3e %.3e %.3e %.3e %.3e]\n', avg_errors);
        fprintf('Average Joint Errors (deg): ');
        fprintf('[%.3e %.3e %.3e %.3e %.3e %.3e]\n', rad2deg(avg_errors));
        fprintf('Overall average error: %.3e rad\n', mean(avg_errors));
    end
end

fprintf('\n========== TESTING COMPLETE ==========\n');