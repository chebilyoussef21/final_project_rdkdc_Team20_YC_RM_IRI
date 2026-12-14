function plan = plan_extra_credit(q0, robotType, gesture)
    % Calculate the entire air-tracing gesture before any robot command.
    % q0 is a taught or simulated reference pose, in radians.
    q0 = q0(:);
    [g0, ~] = extra_credit_kinematics(q0, robotType);
    gesture = lower(char(gesture));
    switch gesture
        case 'wave'
            N = 65;
        case 'heart'
            N = 81;
        otherwise
            error('Select wave or heart.');
    end
    
    plan.robotType = robotType;
    plan.gesture = gesture;
    plan.q = zeros(6,N);
    plan.desired = zeros(4,4,N);
    plan.achieved = zeros(4,4,N);
    plan.q(:,1) = q0;
    plan.desired(:,:,1) = g0;
    plan.achieved(:,:,1) = g0;
    
    for k = 2:N
        fraction = (k-1)/(N-1);
        gd = gesture_pose(g0, gesture, fraction);
        plan.desired(:,:,k) = gd;
        if k == N
            % Both motions close at exactly the same reference configuration.
            plan.q(:,k) = q0;
        else
            plan.q(:,k) = solve_pose(gd, plan.q(:,k-1), robotType);
        end
        plan.achieved(:,:,k) = extra_credit_kinematics(plan.q(:,k), robotType);
    end
    
    step = max(abs(diff(plan.q,1,2)), [], 'all');
    excursion = max(abs(plan.q-q0), [], 'all');
    assert(step <= 0.08 && excursion <= 0.55, ...
        'Excessive joint step or excursion. Choose a better reference pose.');
    plan.segmentTime = max(0.4, 1.5*step/0.1);
    plan.time = (0:N-1)*plan.segmentTime;
    
    stats.maxPositionError = 0;
    stats.maxRotationError = 0;
    stats.minSingularValue = inf;
    stats.minToolHeight = inf;
    stats.minJointOriginHeight = inf;
    stats.maxInterpolatedPositionError = 0;
    stats.maxInterpolatedRotationError = 0;
    stats.maxJointStep = step;
    stats.maxJointExcursion = excursion;
    stats.maxSampledJointRate = step/plan.segmentTime;
    
    % Check every waypoint, plus three intermediate samples of each straight
    % joint-space segment. This is a nominal model check, not a collision test.
    for k = 1:N-1
        for fraction = [0 0.25 0.5 0.75 1]
            q = (1-fraction)*plan.q(:,k)+fraction*plan.q(:,k+1);
            gd = gesture_pose(g0, gesture, (k-1+fraction)/(N-1));
            [g, Jb, origins] = extra_credit_kinematics(q, robotType);
            dp = norm(g(1:3,4)-gd(1:3,4));
            dR = norm(g(1:3,1:3)-gd(1:3,1:3),'fro');
            sigma = min(svd(Jb));
            assert(all(isfinite(g),'all') && all(abs(q) <= pi-0.1), ...
                'Invalid pose or conservative joint envelope exceeded.');
            assert(sigma >= 0.05, 'Near singularity. Choose a better reference pose.');
            assert(g(3,4) >= 0.15 && min(origins(3,2:end)) >= 0.05, ...
                'Nominal model clearance exceeded. Choose a higher reference pose.');
            if fraction == 0 || fraction == 1
                stats.maxPositionError = max(dp,stats.maxPositionError);
                stats.maxRotationError = max(dR,stats.maxRotationError);
                assert(dp <= 1e-5 && dR <= 1e-4, ...
                    'A waypoint did not reach its requested pose.');
            end
            stats.maxInterpolatedPositionError = max(dp,stats.maxInterpolatedPositionError);
            stats.maxInterpolatedRotationError = max(dR,stats.maxInterpolatedRotationError);
            stats.minSingularValue = min(sigma,stats.minSingularValue);
            stats.minToolHeight = min(g(3,4),stats.minToolHeight);
            stats.minJointOriginHeight = min(min(origins(3,2:end)),stats.minJointOriginHeight);
        end
    end
    assert(stats.maxInterpolatedPositionError <= 0.002 && ...
        stats.maxInterpolatedRotationError <= 0.02, ...
        'Intermediate path deviates too far from the desired path.');
    plan.stats = stats;
    end
    
    function gd = gesture_pose(g0, gesture, fraction)
    % Smooth phase gives zero parameter rate at the start and finish.
    phase = 2*pi*(3*fraction^2-2*fraction^3);
    gd = g0;
    if strcmp(gesture,'wave')
        % Two waves. Move gently sideways and turn the wrist about base x.
        angle = (12*pi/180)*sin(2*phase);
        c = cos(angle);
        s = sin(angle);
        Rx = [1 0 0; 0 c -s; 0 s c];
        gd(1:3,1:3) = Rx*g0(1:3,1:3);
        gd(2,4) = g0(2,4)+0.03*sin(2*phase);
    else
        % Trace a small heart in the vertical base y-z plane, in free air.
        scale = 0.0035;
        y = 16*sin(phase)^3;
        z = 13*cos(phase)-5*cos(2*phase)-2*cos(3*phase)-cos(4*phase);
        gd(1:3,4) = g0(1:3,4)+scale*[0; y; z-5];
    end
    end
    
    function q = solve_pose(gd, q, robotType)
    % Differential IK, seeded with the preceding joint solution.
    for iteration = 1:80
        [g, Jb] = extra_credit_kinematics(q,robotType);
        R = g(1:3,1:3)'*gd(1:3,1:3);
        v = g(1:3,1:3)'*(gd(1:3,4)-g(1:3,4));
        w = 0.5*[R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
        if norm(v) < 1e-8 && norm(R-eye(3),'fro') < 1e-8
            return
        end
        lambda = 0.01;
        delta = (Jb'*Jb+lambda^2*eye(6))\(Jb'*[v;w]);
        q = q + delta/max(1,max(abs(delta))/0.08);
    end
    error('Differential IK failed to converge. No path was generated.');
end
