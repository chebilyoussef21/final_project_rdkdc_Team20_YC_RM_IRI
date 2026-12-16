
%plan_extra_task.m

function plan = plan_extra_task(params, q0)
    q0 = q0(:);

    g0 = ur5FwdKin(q0, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);

    gesture = lower(char(params.EXTRA_TASK_GESTURE));

    switch gesture
        case 'wave'
            N = 65;
        case 'heart'
            N = 81;
        otherwise
            error('Select wave or heart.');
    end

    plan.robotType = params.ROBOT_TYPE;
    plan.gesture = gesture;
    plan.desired = zeros(4,4,N);

    plan.desired(:,:,1) = g0;

    % Generate Cartesian waypoints
    for k = 2:N
        fraction = (k-1)/(N-1);
        plan.desired(:,:,k) = gesture_pose(g0, gesture, fraction);
    end

    plan.segmentTime = params.T_STEP;
    plan.time = (0:N-1)*plan.segmentTime;

    % Planning statistics
    stats.minToolHeight = inf;
    stats.maxToolHeight = -inf;

    % Validate desired Cartesian trajectory
    for k = 1:N
        gd = plan.desired(:,:,k);

        assert(isreal(gd) && all(isfinite(gd),'all'), 'Invalid desired pose.');
        assert(norm(gd(1:3,1:3)'*gd(1:3,1:3)-eye(3),'fro') < 1e-8, 'Invalid rotation matrix.');
        assert(abs(det(gd(1:3,1:3))-1) < 1e-8, 'Invalid rotation determinant.');

        stats.minToolHeight = min(gd(3,4),stats.minToolHeight);
        stats.maxToolHeight = max(gd(3,4),stats.maxToolHeight);
    end

    % Verify that the drawing orientation stays fixed
    for k = 2:N
        dR = norm(plan.desired(1:3,1:3,k)-g0(1:3,1:3),'fro');
        assert(dR < 1e-8, 'Drawing orientation changed.');
    end

    plan.stats = stats;

    fprintf('Generated %d Cartesian drawing waypoints.\n',N);
    fprintf('Drawing gesture: %s\n',gesture);
    fprintf('Tool height range: %.4f to %.4f m\n',stats.minToolHeight,stats.maxToolHeight);
end
