%SKEW3.m

function x_hat = SKEW3(x)
    x_hat = [
        0,   -x(3),  x(2);
        x(3),   0,   -x(1);
        -x(2),  x(1),   0
        ];
end