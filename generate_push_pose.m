%generate_push_pose.m

function g_push_end = generate_push_pose(params, g_push_start, push_direction)
    g_push_end = g_push_start;
    g_push_end(1:3,4) = g_push_start(1:3,4) + params.PUSH_DISTANCE * push_direction;
end