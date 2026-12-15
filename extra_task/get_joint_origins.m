function jointOrigins = get_joint_origins(params, q)
    q = q(:);
    
    switch lower(char(params.ROBOT_TYPE))
        case 'ur5e'
            a = [0 -0.425 -0.3922 0 0 0];
            d = [0.1625 0 0 0.1333 0.0997 0.0996];
    
        case 'ur5'
            a = [0 -0.425 -0.39225 0 0 0];
            d = [0.089159 0 0 0.10915 0.09465 0.0823];
    
        otherwise
            error('Invalid robot type.');
    end
    
    alpha = [pi/2 0 0 pi/2 -pi/2 0];
    
    g = diag([-1 -1 1 1]);
    jointOrigins = zeros(3,7);
    
    for i = 1:6
        jointOrigins(:,i) = g(1:3,4);
    
        c = cos(q(i));
        s = sin(q(i));
        ca = cos(alpha(i));
        sa = sin(alpha(i));
    
        A = [c -s*ca  s*sa a(i)*c;
            s  c*ca -c*sa a(i)*s;
            0  sa    ca   d(i);
            0  0     0    1];
    
        g = g*A;
    end
    
    jointOrigins(:,7) = g(1:3,4);
end