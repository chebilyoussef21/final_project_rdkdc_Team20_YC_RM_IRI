%test_accessory_offsets_on_fwd_kins.m

TOLERANCE = 1e-10;
ROBOT_TYPE = 'ur5';

% Test joint configurations
configs = [
    0,   0,    0,   0,   0,   0;
    0.3, -0.5, 0.8, 0.2, -0.4, 0.6
    ];

% Local accessory offsets (meters)
offsets = [
    0,   0,   0;
    0.1, 0,   0;
    0,   0.1, 0;
    0,   0,   0.1;
    0.1, 0.2, 0.3
    ];

finalerr = 0;
max_orientation_error = 0;

fprintf('\nTESTING ACCESSORY OFFSETS FOR %s\n', ROBOT_TYPE);

for j = 1:size(configs, 1)
    q = configs(j, :)';

    % Reference FK without accessory
    g_ref = ur5FwdKin(q, ROBOT_TYPE, [0 0 0]);
    R_ref = g_ref(1:3, 1:3);
    p_ref = g_ref(1:3, 4);

    fprintf('\nConfiguration %d\n', j);
    for i = 1:size(offsets, 1)
        accessory_dims = offsets(i, :);

        % FK with accessory offset
        g_offset = ur5FwdKin(q, ROBOT_TYPE, accessory_dims);

        % Expected and actual displacement
        expected = R_ref * accessory_dims';
        actual = g_offset(1:3, 4) - p_ref;

        % Calculate errors
        position_error = norm(actual - expected);
        orientation_error = norm(g_offset(1:3, 1:3) - R_ref, 'fro');

        finalerr = max(finalerr, position_error);
        max_orientation_error = max(max_orientation_error, orientation_error);

        % Print results
        fprintf('\nTest %d: Offset [%.2f %.2f %.2f] m\n', i, accessory_dims);
        fprintf('Expected displacement: [%+.6f %+.6f %+.6f] m\n', expected);
        fprintf('Actual displacement:   [%+.6f %+.6f %+.6f] m\n', actual);
        fprintf('Position error:    %.3e m\n', position_error);
        fprintf('Orientation error: %.3e\n', orientation_error);
    end
end

fprintf('\n========== FINAL RESULTS ==========\n');
fprintf('Robot type: %s\n', ROBOT_TYPE);
fprintf('Maximum position error:    %.3e m\n', finalerr);
fprintf('Maximum orientation error: %.3e\n', max_orientation_error);


if finalerr < TOLERANCE && max_orientation_error < TOLERANCE
    fprintf('ACCESSORY OFFSET TEST: PASSED\n');
else
    fprintf('ACCESSORY OFFSET TEST: FAILED\n');
end