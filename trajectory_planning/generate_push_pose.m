%generate_push_pose.m

function g_push_end = generate_push_pose(params, ur5, direction, distance_offset)
    arguments
        params
        ur5
        direction
        distance_offset = 0
    end
    g_push_end = [];

    q = ur5.get_current_joints();
    q = q(:);
    g_push_start = ur5FwdKin(q, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
    
    if params.PUSH_METHOD == 1
        push_direction = g_push_start(1:3,3);
    elseif params.PUSH_METHOD == 2
        push_direction = [0; 1; 0]; %y direction 
    else
        warning("PUSH METHOD specified is wrong");
    end

    if strcmpi(direction, 'back')
        push_direction = - push_direction;
    end
    g_push_end = g_push_start; %for the end position for simple push movement we just take same orientation and translate it by 3 cm along push direction
    g_push_end(1:3,4) = g_push_start(1:3,4) + (params.PUSH_DISTANCE + distance_offset)*push_direction;
end