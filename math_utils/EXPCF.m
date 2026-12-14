%EXPCF.m

function F = EXPCF(xi)
    %extracting w,v elements from xi vector
    w = xi(1:3);
    v = xi(4:6);
    w_hat = SKEW3(w);
    %xi_hat = SKEW6(xi); no need for SKEW6 here

    theta = norm(w); % we do this because instructions mention theta explicitly
    
    %handling edge case where w=0
    if theta < 1e-8
        R = eye(3);
        p = v;
    else
        R = EXPCR(w);
        J = eye(3) + ((1-cos(theta))/theta^2)*w_hat + ((theta-sin(theta))/theta^3)*(w_hat^2);
        p = J * v;
    end
    
    F = [
        R, p;
        0, 0, 0, 1
        ];
end