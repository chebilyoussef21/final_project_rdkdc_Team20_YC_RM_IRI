function [g, Jb, jointOrigins] = extra_credit_kinematics(params, q)
    % Nominal base_link to tool0 FK and linear-first body Jacobian.
    q = q(:);
    assert(numel(q) == 6 && isreal(q) && all(isfinite(q)), ...
        'Expected six finite joint angles in radians.');
    
    switch lower(char(params.ROBOT_TYPE))
        case 'ur5e'
            a = [0 -0.425 -0.3922 0 0 0];
            d = [0.1625 0 0 0.1333 0.0997 0.0996];
        case 'ur5'
            a = [0 -0.425 -0.39225 0 0 0];
            d = [0.089159 0 0 0.10915 0.09465 0.0823];
        otherwise
            error('Select ur5 or ur5e explicitly.');
    end
    alpha = [pi/2 0 0 pi/2 -pi/2 0];
    
    % Standard UR DH frame is rotated 180 degrees about ROS base_link z.
    g = diag([-1 -1 1 1]);
    jointOrigins = zeros(3,7);
    axes = zeros(3,6);
    for i = 1:6
        jointOrigins(:,i) = g(1:3,4);
        axes(:,i) = g(1:3,3);
        c = cos(q(i));
        s = sin(q(i));
        ca = cos(alpha(i));
        sa = sin(alpha(i));
        A = [c -s*ca s*sa a(i)*c;
            s c*ca -c*sa a(i)*s;
            0 sa ca d(i);
            0 0 0 1];
        g = g*A;
    end
    jointOrigins(:,7) = g(1:3,4);
    
    % Express Cartesian velocity and angular velocity in the tool0 frame.
    R = g(1:3,1:3);
    Jb = zeros(6,6);
    for i = 1:6
        Jb(:,i) = [R'*cross(axes(:,i),g(1:3,4)-jointOrigins(:,i)); R'*axes(:,i)];
    end
end
