%EXPCR.m

function R = EXPCR(x)
    %handling edge case where x=0
    if norm(x) < 1e-8
        R = eye(3);
        return;
    end
    
    n = x / norm(x);
    n_hat = SKEW3(n);
    
    R = eye(3) + sin(norm(x))*n_hat + (1-cos(norm(x)))*(n_hat^2);
end