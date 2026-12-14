%ROTY.m
% Rotation matrix about the y-axis

function Ry = ROTY(pitch_angle)
Ry = [
    cos(pitch_angle), 0, sin(pitch_angle);
    0, 1, 0 ;
    -sin(pitch_angle), 0, cos(pitch_angle);
    ];
end
