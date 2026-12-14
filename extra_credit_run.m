function result = extra_credit_run(ur, robotType, gesture, isSimulation)
    % Execute a planned gesture from the current, stationary robot pose.
    if nargin < 4
        isSimulation = true;
    end
    validateattributes(isSimulation, {'logical'}, {'scalar'});
    if isSimulation
        domain = str2double(getenv('ROS_DOMAIN_ID'));
        assert(isfinite(domain) && domain > 0 && domain <= 232 && domain == fix(domain) && ...
            strcmp(getenv('ROS_AUTOMATIC_DISCOVERY_RANGE'), 'LOCALHOST') && ...
            isempty(getenv('ROS_STATIC_PEERS')), 'Use an isolated local ROS 2 simulation domain.');
    end
    assert(strcmp(ur.get_current_control_mode(), 'Position'), 'Switch the robot to position control first.');
    
    q0 = ur.get_current_joints();
    pause(0.15);
    q = ur.get_current_joints();
    assert(norm(q-q0, inf) < 0.003, 'Wait until the robot is stationary.');
    g = checkedPose(ur, q, robotType);
    plan = plan_extra_credit(q, robotType, gesture);
    Q = plan.q;
    t = plan.time(:).';
    assert(size(Q,1) == 6 && size(Q,2) > 1 && all(isfinite(Q(:))) && isreal(Q));
    assert(length(t) == size(Q,2) && all(isfinite(t)) && all(diff(t) > 0));
    assert(norm(Q(:,1)-q, inf) < 1e-6, 'The gesture must start at the current joint angles.');
    jointLimit = [2*pi; 2*pi; deg2rad(150); 2*pi; 2*pi; 2*pi];
    assert(all(all(abs(Q) < jointLimit)), 'A planned joint angle exceeds the conservative bounds.');
    assert(max(max(abs(diff(Q,1,2)))) < 0.15, 'A planned joint increment is too large.');
    
    if ~isSimulation
        p = reshape(plan.desired(1:3,4,:), 3, []);
        figure; plot3(p(1,:), p(2,:), p(3,:), 'b.-');
        axis equal; grid on; xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
        title('Proposed free-space tool path');
        fprintf('Have the TA check the matching simulation, configured limits and full robot/tool clearance.\n');
        approval = input('Enter TA APPROVED after supervised clearance, or anything else to abort: ', 's');
        assert(strcmp(approval, 'TA APPROVED'), 'Hardware execution was not approved.');
        q0 = ur.get_current_joints();
        assert(norm(q0-q, inf) < 0.003, 'The robot moved during approval. Plan again.');
        q = q0;
        g = checkedPose(ur, q, robotType);
    end
    
    N = size(Q,2);
    result.plan = plan;
    result.actualQ = zeros(6,N);
    result.actualPose = zeros(4,4,N);
    result.positionError = zeros(1,N);
    result.rotationError = zeros(1,N);
    result.elapsed = zeros(1,N);
    start = tic;
    for k = 1:N
        if k > 1
            assert(strcmp(ur.get_current_control_mode(), 'Position'), 'Position control was interrupted.');
            % Use conservative timing for an individual stop-to-stop segment.
            qNow = ur.get_current_joints();
            assert(norm(qNow-q, inf) < 0.005, 'Unexpected motion before the next waypoint.');
            duration = max(t(k)-t(k-1), 1.875*max(abs(Q(:,k)-qNow))/0.12);
            ur.move_joints(Q(:,k), duration);
            pause(duration);
            q = waitForPose(ur, Q(:,k), duration);
            g = checkedPose(ur, q, robotType);
        end
        target = plan.desired(:,:,k);
        ep = norm(g(1:3,4)-target(1:3,4));
        er = norm(g(1:3,1:3)-target(1:3,1:3), 'fro');
        assert(ep < 0.012 && er < 0.06, ...
            'Tracking error at waypoint %d (position %.4f m, rotation %.4f).', k, ep, er);
        result.actualQ(:,k) = q;
        result.actualPose(:,:,k) = g;
        result.positionError(k) = ep;
        result.rotationError(k) = er;
        result.elapsed(k) = toc(start);
    end
    fprintf('%s completed: pose error max %.4f m, rotation error max %.4f.\n', ...
        char(gesture), max(result.positionError), max(result.rotationError));
    end
    
    function g = checkedPose(ur, q, robotType)
    validateattributes(q, {'numeric'}, {'real','finite','size',[6,1]});
    g = ur.get_current_transformation('base_link', 'tool0');
    validateattributes(g, {'numeric'}, {'real','finite','size',[4,4]});
    gModel = extra_credit_kinematics(q, robotType);
    assert(norm(g(1:3,4)-gModel(1:3,4)) < 0.008 && ...
        norm(g(1:3,1:3)-gModel(1:3,1:3), 'fro') < 0.05, ...
        'Measured tool0 pose disagrees with the selected robot model.');
    end
    
    function q = waitForPose(ur, goal, duration)
    % Do not issue another motion until tracking and stability are verified.
    timer = tic;
    last = ur.get_current_joints();
    while toc(timer) < max(3,4*duration)
        pause(0.1);
        q = ur.get_current_joints();
        if norm(q-goal, inf) < 0.015 && norm(q-last, inf) < 0.003
            return
        end
        last = q;
    end
    error('The commanded waypoint did not settle. No further waypoint was sent.');
end
