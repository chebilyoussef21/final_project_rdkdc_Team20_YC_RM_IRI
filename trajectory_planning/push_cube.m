%push_cube.m

function push_err = push_cube(params, ur5, direction, distance_offset)
    arguments
        params
        ur5
        direction
        distance_offset = 0
    end

    push_err = -1;
    g_push_end = generate_push_pose(params, ur5, direction, distance_offset); 

    if isempty(g_push_end)
        error('Operation aborted: Invalid pushing pose.');
    end

    fprintf('Executing push %s', direction);

    if strcmpi(params.CONTROLLER_TYPE, 'IK')
        push_err = ur5IKControl(params, g_push_end, ur5);
    elseif strcmpi(params.CONTROLLER_TYPE, 'RR')
        push_err = ur5RRControl(params, g_push_end, ur5);
    else
        error('Invalid controller type');
    end

    if push_err < 0
        error("ERROR in push front action");
    end

    fprintf('Push %s completed successfully\n', direction);
end