%transition_to_other_side_of_cube.m

function transition_err = transition_to_other_side_of_cube(params, ur5)
    transition_err = -1;
    poses = generate_transition_poses(params, ur5);

    if isempty(poses)
        error("No transition poses found");
    end

    disp('Executing transition');

    for i = 1:numel(poses)
        fprintf("### Step %d STARTING from transition:\n", i);
        gdesired = poses{i};

        if strcmpi(params.CONTROLLER_TYPE, 'IK')
            transition_err = ur5IKControl(params, gdesired, ur5);
        elseif strcmpi(params.CONTROLLER_TYPE, 'RR')
            transition_err = ur5RRControl(params, gdesired, ur5);
        else
            error('Invalid controller type');
        end
        
        if transition_err < 0 
            error("ERROR in transition action");
        end

        fprintf("==> Step %d DONE from transition\n\n\n", i);
        %input('Press ENTER to continue...', 's');
    end

    fprintf('Transition completed successfully\n');
end