%ur5BodyJacobian.m

function Jb = ur5BodyJacobian(q, type, accessory_offset)
    arguments %we initialize type arg to ur5 just so test_ur5InvKin function can work without specifying type (as it was written originally)
        q
        type = 'ur5'
        accessory_offset (1,3) double = [0 0 0] % X,Y,Z LOCAL accessory offsets => not necessarily base frame's X,Y,Z axes
    end

    % robot length variables specified values from Fig 2 (IN METERS)
    if strcmpi(type, 'ur5')
        L0 = 0.089159; %0.0892;
        L1 = 0.425;
        L2 = 0.39225; %0.392;
        L3 = 0.10915; %0.1093;
        L4 = 0.09465; %0.09475;
        L5 = 0.0823; %0.0825;
    elseif strcmpi(type, 'ur5e')
        L0 = 0.1625;
        L1 = 0.425;
        L2 = 0.3922;
        L3 = 0.1333;
        L4 = 0.0997;
        L5 = 0.0996;
    else
        error('Invalid robot type');
    end
   
    % Twists use [v; w]. 
    % Zero-angle joint axes and moments in ROS base_link.
    xi1 = [0; 0; 0; 0; 0; 1];
    xi2 = [-L0; 0; 0; 0; 1; 0];
    xi3 = [-L0; 0; L1; 0; 1; 0];
    xi4 = [-L0; 0; L1+L2; 0; 1; 0];
    xi5 = [-L3; L1+L2; 0; 0; 0; -1];
    xi6 = [L4-L0; 0; L1+L2; 0; 1; 0];
    
    %xi1 = [0; 0; 0; 0; 0; 1];
    %xi2 = [-L0; 0; 0; 0; 1; 0];
    %xi3 = [L0+L1; 0; 0; 0; -1; 0];
    %xi4 = [-(L0+L1+L2); 0; 0; 0; 1; 0];
    %xi5 = [L3; 0; 0; 0; 0; 1];
    %xi6 = [-(L0+L1+L2+L4); 0; 0; 0; 1; 0];

    Xi = [xi1, xi2, xi3, xi4, xi5, xi6];

    % ITERATIVE LOOP => find Js
    Js = zeros(6,6); %spatial Jacobian Js
    G = eye(4); % composed/accumulated transformation
    for i = 1:6
        % we extract rotation and translation of G
        R = G(1:3,1:3);
        p = G(1:3,4);
        % we compute the adjoint operation of preceding transformation
        Ad_g = [
            R, SKEW3(p)*R;
            zeros(3,3), R
            ];
        Js(:,i) = Ad_g * Xi(:,i); % transformed twist xi'
        % then we update accumulated transformation with current exponential
        xi_hat = SKEW6(Xi(:,i));
        gi = expm(xi_hat*q(i));
        G = G*gi;
    end
    
    % BODY JACOBIAN using fwd kins and inv adjoint
    gst = ur5FwdKin(q, type, accessory_offset); %forward kinematics
    Rst = gst(1:3,1:3); 
    pst = gst(1:3,4);
    % we compute inverse adjoint
    Ad_gst_inv = [
        Rst', -Rst'*SKEW3(pst);
        zeros(3,3), Rst'
        ];
    Jb = Ad_gst_inv*Js; % final body jacobian result
end
