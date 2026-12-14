%getXi.m

function xi = getXi(g)
    xi_hat = logm(g); %SE(3) to se(3) matrix log mapping
    
    v = xi_hat(1:3,4); %linear velocity component of twist
    w_hat = xi_hat(1:3,1:3); %skew symmetric representation of w (omega)
    
    % NORMALIZE Ensure skew-symmetry to reduce numerical errors
    w_hat = (w_hat - transpose(w_hat))/2;    
    w = [w_hat(3,2); w_hat(1,3); w_hat(2,1)]; %angular velocity component of normalized twist 
   
    xi = [v; w]; %final normalized twist
end