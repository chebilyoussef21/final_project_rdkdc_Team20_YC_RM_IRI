%plan_extra_task.m

function plan = plan_extra_task(params, q0, gesture)
    q0 = q0(:);
    g0 = ur5FwdKin(q0, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);

    gesture = lower(char(gesture));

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
    plan.q = zeros(6,N);
    plan.desired = zeros(4,4,N);
    plan.achieved = zeros(4,4,N);

    plan.q(:,1) = q0;
    plan.desired(:,:,1) = g0;
    plan.achieved(:,:,1) = g0;

    joint_vel_current = zeros(6,1);

    % Generate and validate joint configurations
    for k = 2:N
        fraction = (k-1)/(N-1);
        gd = gesture_pose(g0, gesture, fraction);
        plan.desired(:,:,k) = gd;
        q_previous = plan.q(:,k-1);
        ik_sols = ur5InvKin(gd, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
        q_next = IK_best_solution_solver(params, ik_sols, q_previous, gd, joint_vel_current);

        if isempty(q_next)
            error('No feasible IK solution at waypoint %d.', k);
        end

        plan.q(:,k) = q_next;
        joint_vel_current = (q_next-q_previous)/params.T_STEP;
        plan.achieved(:,:,k) = ur5FwdKin(q_next, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
    end

    plan.segmentTime = params.T_STEP;
    plan.time = (0:N-1)*plan.segmentTime;

    % Planning statistics
    stats.maxPositionError = 0;
    stats.maxRotationError = 0;
    stats.minSingularValue = inf;
    stats.minToolHeight = inf;
    stats.minJointOriginHeight = inf;
    stats.maxInterpolatedPositionError = 0;
    stats.maxInterpolatedRotationError = 0;

    stats.maxJointStep = max(abs(diff(plan.q,1,2)), [], 'all');
    stats.maxJointExcursion = max(abs(plan.q-q0), [], 'all');
    stats.maxSampledJointRate = stats.maxJointStep/plan.segmentTime;

    assert(stats.maxJointStep <= 0.08 && stats.maxJointExcursion <= 0.55, 'Excessive joint step or excursion.');

    % Validate planned trajectory and intermediate configurations
    for k = 1:N-1
        for fraction = [0 0.25 0.5 0.75 1]
            q = (1-fraction)*plan.q(:,k) + fraction*plan.q(:,k+1);
            gd = gesture_pose(g0, gesture, (k-1+fraction)/(N-1));
            g = ur5FwdKin(q, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
            Jb = ur5BodyJacobian(q, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
            origins = get_joint_origins(q, params.ROBOT_TYPE);

            dp = norm(g(1:3,4)-gd(1:3,4));
            dR = norm(g(1:3,1:3)-gd(1:3,1:3),'fro');
            sigma = min(svd(Jb));
            assert(isreal(g) && all(isfinite(g),'all'), 'Invalid pose.');
            assert(all(q >= params.JOINT_MIN & q <= params.JOINT_MAX) && all(abs(q) <= pi-0.1), 'Joint limits exceeded.');
            assert(sigma >= max(0.05, params.MU_TOLERANCE),'Near singularity.');
            assert(g(3,4) >= 0.15 && min(origins(3,2:end)) >= 0.05, 'Insufficient clearance.');

            if fraction == 0 || fraction == 1
                stats.maxPositionError = max(dp,stats.maxPositionError);
                stats.maxRotationError = max(dR,stats.maxRotationError);
                assert(dp <= 1e-5 && dR <= 1e-4,  'Waypoint pose error exceeded.');
            end

            stats.maxInterpolatedPositionError =  max(dp,stats.maxInterpolatedPositionError);
            stats.maxInterpolatedRotationError = max(dR,stats.maxInterpolatedRotationError);
            stats.minSingularValue =  min(sigma,stats.minSingularValue);
            stats.minToolHeight = min(g(3,4),stats.minToolHeight);
            stats.minJointOriginHeight = min(min(origins(3,2:end)), stats.minJointOriginHeight);
        end
    end

    assert(stats.maxInterpolatedPositionError <= 0.002 && ...
           stats.maxInterpolatedRotationError <= 0.02, ...
           'Intermediate path error exceeded.');

    plan.stats = stats;
end