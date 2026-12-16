function transition_poses = generate_transition_poses(params, ur5)
    
    LIFT_DISTANCE = params.LIFT_DISTANCE; 
    RETRACTION_DISTANCE = params.RETRACTION_DISTANCE;
    TRAVERSAL_DISTANCE = params.TRAVERSAL_DISTANCE;

    q = ur5.get_current_joints();
    q = q(:);
    g_transition_start = ur5FwdKin(q, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);

    z_up = [0; 0; 1];
    
    if params.PUSH_METHOD == 1
        Z_AXIS_IDX = 3;
        push_direction = g_transition_start(1:3,Z_AXIS_IDX);

        transition_poses = cell(1,4);
        % 1st mvt: Retract & Lift from cube
        g_lift_and_retract = g_transition_start; %to get the rotational component of the pose we start the transition with (still in push orientation)
        g_lift_and_retract(1:3,4) = g_transition_start(1:3,4) - RETRACTION_DISTANCE*push_direction + LIFT_DISTANCE*z_up; %changing the translational component 
        % by subtracting by the retraction distance In the OPPOSITE (-) way of the push direction (back up)
        transition_poses{1} = g_lift_and_retract;

        % 2nd mvt: Move across cube
        %g_traverse = g_rotate_half;
        %g_traverse(1:3,4) = g_rotate_half(1:3,4) + TRAVERSAL_DISTANCE*push_direction;
        g_traverse = g_lift_and_retract;
        g_traverse(1:3,4) = g_lift_and_retract(1:3,4) + TRAVERSAL_DISTANCE*push_direction;
        transition_poses{2} = g_traverse;

        %these 2 are not combined bcs we don't want it to start pushing back by accident 
        % 3rd mvt: lower vertically
        g_lower = g_traverse;
        g_lower(1:3,4) = g_traverse(1:3,4) - (LIFT_DISTANCE - params.TRANSITION_LOWERING_OFFSET)*z_up ;  % - because we don't flip so we're just backing up to approach
        transition_poses{3} = g_lower;

        % 4th mvt: approach
        g_approach = g_lower;
        g_approach(1:3,4) = g_lower(1:3,4) - RETRACTION_DISTANCE*push_direction;  % - because we don't flip so we're just backing up to approach
        transition_poses{4} = g_approach;
    
        %COMBINED THE MOVEMENT
        %{
        % 1st mvt: Retract from cube
        g_retract = g_transition_start; %to get the rotational component of the pose we start the transition with (still in push orientation)
        g_retract(1:3,4) = g_transition_start(1:3,4) - RETRACTION_DISTANCE * push_direction; %changing the translational component 
        % by subtracting by the retraction distance In the OPPOSITE (-) way of the push direction (back up)
        transition_poses{1} = g_retract;
    
        % 2ND mvt:  lift vertically
        g_lift = g_retract;
        g_lift(1:3,4) = g_retract(1:3,4) + LIFT_DISTANCE * z_up;
        transition_poses{2} = g_lift;
        %}

        %REMOVED THE FLIP AND MADE IT PUSH WITH BACK OF WRITST (back heel)
        %{
        % 3rd mvt : Move across cube
        g_traverse = g_lift;
        g_traverse(1:3,4) = g_lift(1:3,4)  + TRAVERSAL_DISTANCE*push_direction;
        % this time we ADD the traversal distance because we're trying to move across cube so In the SAME (+) way of the push direction
        transition_poses{3} = g_traverse;
    
        % 4th mvt: First 90-degree rotation
        g_rotate_half = g_traverse;
        %%horizontal CW
        %rotation_axis = z_up; %singularity: joint 6 z axis lines up with joints 2 and 4 so loss of rank
        %%horizontal CCW
        %rotation_axis = - z_up; %singularity: joint 6 z axis lines up with joints 2 and 4 so loss of rank
        %%vertical CW
        rotation_axis = cross(push_direction, z_up); %no singularity but collision with table
        %%vertical CCW
        %rotation_axis = -cross(push_direction, z_up); %singularity fully extended arm
        rotation_axis = rotation_axis / norm(rotation_axis);
        R_rotation = EXPCR((pi/2)*rotation_axis);
        g_rotate_half(1:3,1:3) = R_rotation*g_traverse(1:3,1:3);
        transition_poses{4} = g_rotate_half;
        
        % 5th mvt: Second 90-degree rotation
        g_rotate = g_rotate_half;
        g_rotate(1:3,1:3) = R_rotation*g_rotate_half(1:3,1:3);
        transition_poses{5} = g_rotate;
        %}
    
        %{
        % 3rd mvt: First 90-degree rotation
        g_rotate_half = g_lift;
        R_rotation = EXPCR((pi/2)*z_up);
        g_rotate_half(1:3,1:3) = R_rotation*g_lift(1:3,1:3);
        transition_poses{3} = g_rotate_half;
        %}
    
        %{
        % 5th mvt: Second 90-degree rotation
        g_rotate = g_traverse;
        g_rotate(1:3,1:3) = R_rotation*g_traverse(1:3,1:3);
        transition_poses{5} = g_rotate;
        %}
    
        %COMBINED INTO 1 movement
        %{
        % 6th mvt: lower vertically
        %g_lower = g_rotate;
        %g_lower(1:3,4) = g_rotate(1:3,4) - LIFT_DISTANCE*z_up;
        g_lower = g_traverse;
        g_lower(1:3,4) = g_traverse(1:3,4) - (LIFT_DISTANCE - 0.03)*z_up ;
        transition_poses{3} = g_lower;
    
        % 7th final mvt: approach cube to start next push task
        g_approach = g_lower;
        pushback_direction = -push_direction; % in this case we're trying to approach BUT in the opposite side of the cube, so we flip push direction to be ready for push back task
        g_approach(1:3,4) = g_lower(1:3,4) + RETRACTION_DISTANCE*pushback_direction;
        % approach so we ADD (+) the new push direction*retraction distance
        transition_poses{5} = g_approach;
        %}
    elseif params.PUSH_METHOD == 2
        Y_AXIS_IDX = 2;
        push_direction = g_transition_start(1:3,Y_AXIS_IDX);

        transition_poses = cell(1,4);

        % 1st mvt: Retract & Lift from cube
        g_lift_and_retract = g_transition_start; %to get the rotational component of the pose we start the transition with (still in push orientation)
        g_lift_and_retract(1:3,4) = g_transition_start(1:3,4) - RETRACTION_DISTANCE*push_direction + LIFT_DISTANCE*z_up;  
        transition_poses{1} = g_lift_and_retract;
        
        % 2nd mvt: Move across cube
        g_traverse = g_lift_and_retract;
        g_traverse(1:3,4) = g_lift_and_retract(1:3,4) + TRAVERSAL_DISTANCE*push_direction;
        transition_poses{2} = g_traverse;

        %these 2 are not combined bcs we don't want it to start pushing back by accident 
        % 3rd mvt: lower vertically
        g_lower = g_traverse;
        g_lower(1:3,4) = g_traverse(1:3,4) - LIFT_DISTANCE*z_up ;  % - because we don't flip so we're just backing up to approach
        transition_poses{3} = g_lower;

        % 4th mvt: approach
        g_approach = g_lower;
        %g_approach(1:3,4) = g_lower(1:3,4) - (RETRACTION_DISTANCE + params.ACCESSORY_OFFSET(1))*push_direction;  % - because we don't flip so we're just backing up to approach
        g_approach(1:3,4) = g_lower(1:3,4) - (RETRACTION_DISTANCE)*push_direction;  % - because we don't flip so we're just backing up to approach
        transition_poses{4} = g_approach;
    else
        warning("PUSH METHOD specified is wrong");
    end
end