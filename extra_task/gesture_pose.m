
%gesture_pose.m

function gd = gesture_pose(g0, gesture, fraction)
    phase = 2*pi*(3*fraction^2-2*fraction^3);
    gd = g0;

    switch gesture
        case 'wave'
            angle = deg2rad(12)*sin(2*phase);
            Rx = EXPCR(angle*[1;0;0]);
            gd(1:3,1:3) = Rx*g0(1:3,1:3);
            gd(2,4) = g0(2,4)+0.03*sin(2*phase);

        case 'heart'
            scale = 0.0035;

            x = 16*sin(phase)^3;
            y = 13*cos(phase)-5*cos(2*phase)-2*cos(3*phase)-cos(4*phase)-5;

            gd(1:3,4) = g0(1:3,4)+scale*[x;y;0];

        otherwise
            error('Invalid gesture.');
    end
end
