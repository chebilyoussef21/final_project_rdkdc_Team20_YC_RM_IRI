function verify_extra_credit
    %assert(strcmp(getenv('ROS_AUTOMATIC_DISCOVERY_RANGE'),'LOCALHOST') && strcmp(getenv('ROS_DOMAIN_ID'),'71') && isempty(getenv('ROS_STATIC_PEERS')), 'Use isolated simulation.');
    ur=ur5_interface();
    q0=[.15;-1.4;1.6;-1.7;-1.2;0];
    q=ur.get_current_joints();
    duration=max(10,1.875*max(abs(q0-q))/.12);
    ur.move_joints(q0,duration);
    pause(duration+2);
    assert(norm(ur.get_current_joints()-q0,inf)<.015);
    for gesture=["wave","heart"]
        result=extra_credit_run(ur,'ur5e',gesture,true);
        save(char(gesture+"-result.mat"),'result');
    end
    disp('BOTH SIMULATION CHECKS PASSED')
end
