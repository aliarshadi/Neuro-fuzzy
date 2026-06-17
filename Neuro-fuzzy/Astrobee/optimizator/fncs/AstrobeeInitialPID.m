function [Kp_rot, Ki_rot, Kd_rot] = AstrobeeInitialPID(axis)
    
    % PID Gains
    Kp_rot=0.2714;
    Ki_rot=0.01713;
    Kd_rot=0.1212;


    disp(['Initial PID Gains for Astrobee (axis-' num2str(axis) '):']);
    disp(['Kp = ', num2str(Kp_rot)]);
    disp(['Ki = ', num2str(Ki_rot)]);
    disp(['Kd = ', num2str(Kd_rot)]);
    
end