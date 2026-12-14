%trajectory_interpolation.m 
% USED in controllers

function g_next = trajectory_interpolation(s, g_init, g_desired)
    % s needs to be between 0 and 1
    if s > 1 || s < 0 || ~isscalar(s) || ~isreal(s) || ~isfinite(s)
        error('Interpolation parameter must be between 0 and 1.');
    end

    p_init = g_init(1:3, 4);
    R_init = g_init(1:3, 1:3);
    p_goal = g_desired(1:3, 4);
    R_goal = g_desired(1:3, 1:3);
    
    % Translational interpolation
    p_interpolated = p_init + s*(p_goal - p_init);
    % Relative rotation
    R_path = transpose(R_init) * R_goal;  

    % Rotational interpolation (accounting for 180 deg rotation)
    if abs(trace(R_path) + 1) < 1e-12  % Handle 180-degree rotation using axis-angle
        [V,D] = eig(R_path);
        [~,idx] = min(abs(diag(D)-1));
        omega = real(V(:,idx));
        omega = omega / norm(omega);

        skew_vector = [R_path(3,2)-R_path(2,3);
            R_path(1,3)-R_path(3,1);
            R_path(2,1)-R_path(1,2)];

        if dot(omega,skew_vector) < 0
            omega = - omega;
        end

        theta = acos(max(-1,min(1,(trace(R_path)-1)/2)));
        R_interpolated = R_init * EXPCR(s*theta*omega);
    else
        R_interpolated = R_init * expm(s*logm(R_path));
    end

    % full next pose transformation in homogeneous form
    g_next = [R_interpolated, p_interpolated;
              0, 0, 0, 1];
    %g_next = zeros(4,4);
    %g_next(1:3, 1:3) = R_interpolated;
    %g_next(1:3, 4) = p_interpolated;
    %g_next(4,4) = 1;
end
