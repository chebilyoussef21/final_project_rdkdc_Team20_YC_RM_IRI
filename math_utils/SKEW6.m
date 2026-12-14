%SKEW6.m

function xi_hat = SKEW6(xi)
    v = xi(1:3);
    w = xi(4:6);
    w_hat = SKEW3(w);
    
    xi_hat = [
        w_hat, v;
        0, 0, 0, 0
        ];
end