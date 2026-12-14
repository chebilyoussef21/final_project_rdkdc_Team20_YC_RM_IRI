function transition_poses = generate_transition_poses(params, g_push_end, push_direction)
    LIFT_DISTANCE = params.CUBE_WIDTH; %(cube_width=cube_height => cube_height/2 bcs center push * 2 for safety , 2/2=1)
    RETRACTION_DISTANCE = params.RETRACTION_DISTANCE;
    TRAVERSAL_DISTANCE = params.CUBE_WIDTH + 2*RETRACTION_DISTANCE;
    z_up = [0; 0; 1];
    transition_poses = cell(1,6);

    % 1st mvt: Retract from cube
    g_retract = g_push_end; %to get the rotational component of the pose we start the transition with (still in push orientation)
    g_retract(1:3,4) = g_push_end(1:3,4) - RETRACTION_DISTANCE * push_direction; %changing the translational component 
    % by subtracting by the retraction distance In the OPPOSITE (-) way of the push direction (back up)
    transition_poses{1} = g_retract;

    % 2ND mvt:  lift vertically
    g_lift = g_retract;
    g_lift(1:3,4) = g_retract(1:3,4) + LIFT_DISTANCE * z_up;
    transition_poses{2} = g_lift;

    % 3rd mvt : Move across cube
    g_traverse = g_lift;
    g_traverse(1:3,4) = g_lift(1:3,4)  + TRAVERSAL_DISTANCE*push_direction;
    % this time we ADD the traversal distance because we're trying to move across cube so In the SAME (+) way of the push direction
    transition_poses{3} = g_traverse;

    % 4th mvt: rotate tool by 180 deg around base frame +Z
    g_rotate = g_traverse;
    R_rotation = EXPCR(pi*z_up); %180 deg flip rotation to push back
    g_rotate(1:3,1:3) = R_rotation*g_traverse(1:3,1:3);
    transition_poses{4} = g_rotate;

    % 5th mvt: lower vertically
    g_lower = g_rotate;
    g_lower(1:3,4) = g_rotate(1:3,4) - LIFT_DISTANCE*z_up;
    transition_poses{5} = g_lower;

    % 6th final mvt: approach cube to start next push task
    g_approach = g_lower;
    pushback_direction = -push_direction; % in this case we're trying to approach BUT in the opposite side of the cube, so we flip push direction to be ready for push back task
    g_approach(1:3,4) = g_lower(1:3,4) + RETRACTION_DISTANCE*pushback_direction;
    % approach so we ADD (+) the new push direction*retraction distance
    transition_poses{6} = g_approach;
end