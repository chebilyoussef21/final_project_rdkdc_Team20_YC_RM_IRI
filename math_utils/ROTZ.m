%ROTZ.m
% Rotation matrix about the z-axis`

function Rz = ROTZ(yaw_angle)
Rz = [
    cos(yaw_angle), -sin(yaw_angle), 0;
    sin(yaw_angle),  cos(yaw_angle), 0;
    0, 0, 1;
    ];
end