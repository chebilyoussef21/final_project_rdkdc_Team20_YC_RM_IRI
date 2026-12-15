%generate_push_pose.m

function g_push_end = generate_push_pose(params, ur5, direction)
    g_push_end = [];
    
    q = ur5.get_current_joints();
    q = q(:);
    g_push_start = ur5FwdKin(q, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
    push_direction = g_push_start(1:3,3);
    if strcmpi(direction, 'back')
        push_direction = - push_direction;
    end
    g_push_end = g_push_start; %for the end position for simple push movement we just take same orientation and translate it by 3 cm along push direction
    g_push_end(1:3,4) = g_push_start(1:3,4) + params.PUSH_DISTANCE * push_direction;
end