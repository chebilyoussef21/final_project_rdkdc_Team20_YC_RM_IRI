%collision_check.m 

function safe = collision_check(params, p_current, p_next)
    safe = false; % Assume movement is unsafe until all checks pass

    if p_current(3) < params.TABLE_ORIGIN_Z + params.COLLISION_TOLERANCE(3) 
        fprintf("Current z position: %d\nNext z position: %d\n", p_current(3), p_next(3));
        disp("Near collision with table for CURRENT position along z axis");
        return;
    end
        
    if p_next(3) < params.TABLE_ORIGIN_Z + params.COLLISION_TOLERANCE(3)
        fprintf("Current z position: %d\nNext z position: %d\n", p_current(3), p_next(3));
        disp("Near collision with table for NEXT position along z axis");
        return;
    end

    safe = true; % all checks passed and controller is safe to continue
end