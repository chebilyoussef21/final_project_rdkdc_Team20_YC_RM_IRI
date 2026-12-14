%ROTX.m
%Rotation matrix about the x-axis

function Rx = ROTX(roll_angle)
Rx = [
    1, 0,  0;
    0, cos(roll_angle), -sin(roll_angle) ;
    0, sin(roll_angle),  cos(roll_angle) ;
    ];
end