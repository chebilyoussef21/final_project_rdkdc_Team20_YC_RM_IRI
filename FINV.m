%FINV.m

function F_inv = FINV(F)
    R = F(1:3, 1:3);
    p = F(1:3, 4);
    F_inv = [
        R', -R'*p;
        0, 0, 0, 1
        ];
end
