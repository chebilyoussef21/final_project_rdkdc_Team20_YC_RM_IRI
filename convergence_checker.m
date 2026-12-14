%convergence_checker.m
%checker to see if controller reached convergence 
%ALSO serves as logger for errors as required by the assignment instructions

function [has_converged, pos_error, rot_error, xi] = convergence_checker(params, ur5, g_desired)
    q_actual = ur5.get_current_joints();
    q_actual = q_actual(:);
    g_actual = ur5FwdKin(q_actual, params.ROBOT_TYPE, params.ACCESSORY_OFFSET);
    g_error = FINV(g_desired)*g_actual;
    xi = getXi(g_error);
    v = xi(1:3);
    omega = xi(4:6);
    %Error metrics for report
    pos_error = norm(g_actual(1:3,4) - g_desired(1:3,4)); %positional error
    rot_error = norm(g_actual(1:3,1:3) - g_desired(1:3,1:3), 'fro'); %translational error
    %Convergence status for controller loop end conditions
    has_converged = isreal(xi) && all(isfinite(xi)) && norm(v) < params.V_TOLERANCE && norm(omega) < params.OMEGA_TOLERANCE;
end