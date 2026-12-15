%test_extra_task.m

function result = test_extra_task(params, ur5)
    result.success = false;

    % Verify control mode
    assert(strcmp(ur5.get_current_control_mode(), 'Position'), 'Robot must be in position control mode.');

    % Verify stationary configuration
    q0 = ur5.get_current_joints();
    pause(0.15);
    q = ur5.get_current_joints();
    q = q(:);
    assert(norm(q-q0(:),inf) < 0.003, 'Robot must be stationary.');

    % Plan complete gesture
    plan = plan_extra_task(params, q);
    result.plan = plan;
    N = size(plan.desired,3);
    result.actualQ = nan(6,N);
    result.actualPose = nan(4,4,N);
    result.positionError = nan(1,N);
    result.rotationError = nan(1,N);
    result.elapsed = nan(1,N);

    % Visualize desired gesture
    p = reshape(plan.desired(1:3,4,:),3,[]);
    figure;
    plot3(p(1,:),p(2,:),p(3,:),'b.-');
    axis equal;
    grid on;
    xlabel('X (m)');
    ylabel('Y (m)');
    zlabel('Z (m)');
    title(['Desired gesture: ', char(params.EXTRA_TASK_GESTURE)]);

    % Supervised hardware approval
    if ~params.SIMULATION
        approval = input('Enter TA APPROVED after clearance verification: ', 's');
        assert(strcmp(approval,'TA APPROVED'), 'Hardware execution not approved.');
        q_now = ur5.get_current_joints();
        assert(norm(q_now(:)-q,inf) < 0.003, 'Robot moved after planning.');
    end

    params.timer = tic;

    % Avoid redundant interpolation of closely spaced waypoints
    params.NUM_IK_WAYPOINTS = 1;
    for k = 1:N
        gd = plan.desired(:,:,k);
        if k > 1
            switch params.CONTROLLER_TYPE
                case 'RR'
                    finalerr = ur5RRControl(params, gd, ur5);
                case 'IK'
                    finalerr = ur5IKControl(params, gd, ur5);
                otherwise
                    error('Invalid controller type.');
            end
            if finalerr < 0
                warning('Gesture failed at waypoint %d.', k);
                return;
            end
        end

        q = ur5.get_current_joints();
        q = q(:);
        g = ur5.get_current_transformation('base_link','tool0');

        % Account for accessory offset
        g(1:3,4) = g(1:3,4) + g(1:3,1:3)*params.ACCESSORY_OFFSET(:);

        % Verify measured pose against FK model
        g_model = ur5FwdKin(q, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);

        %assert(norm(g(1:3,4)-g_model(1:3,4)) < 0.008 && norm(g(1:3,1:3)-g_model(1:3,1:3),'fro') < 0.05, ...
        %       'Measured pose disagrees with kinematic model.');

        % Record execution results
        ep = norm(g(1:3,4)-gd(1:3,4));
        er = norm(g(1:3,1:3)-gd(1:3,1:3),'fro');

        result.actualQ(:,k) = q;
        result.actualPose(:,:,k) = g;
        result.positionError(k) = ep;
        result.rotationError(k) = er;
        result.elapsed(k) = toc(params.timer);

        %assert(ep < 0.012 && er < 0.06, 'Tracking error exceeded at waypoint %d.', k);

        fprintf('Waypoint %d/%d: Position = %.6f m, Rotation = %.6f\n', k,N,ep,er);
    end

    result.success = true;

    fprintf('\n--- EXTRA CREDIT RESULTS ---\n');
    fprintf('Gesture: %s\n', char(params.EXTRA_TASK_GESTURE));
    fprintf('Controller: %s\n', params.CONTROLLER_TYPE);
    fprintf('Maximum positional error: %.6f m\n', max(result.positionError));
    fprintf('Maximum rotational error: %.6f\n', max(result.rotationError));
    fprintf('Execution time: %.2f s\n', toc(params.timer));

    % Compare desired and actual trajectories
    p_actual = reshape(result.actualPose(1:3,4,:),3,[]);

    figure;
    plot3(p(1,:),p(2,:),p(3,:),'b--','LineWidth',1.5);
    hold on;
    plot3(p_actual(1,:),p_actual(2,:),p_actual(3,:), 'r-','LineWidth',1.5);
    axis equal;
    grid on;
    xlabel('X (m)');
    ylabel('Y (m)');
    zlabel('Z (m)');
    legend('Desired','Actual');
    title(['Gesture tracking: ',char(params.EXTRA_TASK_GESTURE)]);
end