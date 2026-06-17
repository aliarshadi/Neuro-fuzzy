function [Kp_rot, Ki_rot, Kd_rot] = PIDGains(max_torques, I)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% Start Determined Gain of PID %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Allowable error in radians (e.g., 1 degree in radians)
angular_error = deg2rad(1);  % 1 degree allowable error

% Calculate proportional gain (Kp) for each axis
Kp_x = max_torques(1) / angular_error;  % Proportional gain for X-axis
Kp_y = max_torques(2) / angular_error;  % Proportional gain for Y-axis
Kp_z = max_torques(3) / angular_error;  % Proportional gain for Z-axis

% Calculate critical damping coefficient for each axis
damping_x = 2 * sqrt(I(1,1) * Kp_x);  % Critical damping for X-axis
damping_y = 2 * sqrt(I(2,2) * Kp_y);  % Critical damping for Y-axis
damping_z = 2 * sqrt(I(3,3) * Kp_z);  % Critical damping for Z-axis

% % Assume small damping coefficients for estimation (could be refined)
% damping_x = 0.01; % Damping in X (rotational)
% damping_y = 0.01; % Damping in Y (rotational)
% damping_z = 0.01; % Damping in Z (rotational)

% Define the transfer functions for each rotational axis (simplified second-order systems)
sys_x = tf([1], [I(1,1), damping_x, 0]);
sys_y = tf([1], [I(2,2), damping_y, 0]);
sys_z = tf([1], [I(3,3), damping_z, 0]);

% Automatically tune the PID controllers for each axis
[pid_x, info_x] = pidtune(sys_x, 'PID');
[pid_y, info_y] = pidtune(sys_y, 'PID');
[pid_z, info_z] = pidtune(sys_z, 'PID');

% Updated PID gains for each axis
Kp_rot = [pid_x.Kp, pid_y.Kp, pid_z.Kp];  % Proportional gains for X, Y, Z
Ki_rot = [pid_x.Ki, pid_y.Ki, pid_z.Ki];  % Integral gains for X, Y, Z
Kd_rot = [pid_x.Kd, pid_y.Kd, pid_z.Kd];  % Derivative gains for X, Y, Z
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% End Determined Gain of PID %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Kp_rot = [num2str(pid_x.Kp), num2str(pid_y.Kp), num2str(pid_z.Kp)];  % Proportional gains for X, Y, Z
% Ki_rot = [num2str(pid_x.Ki), num2str(pid_y.Ki), num2str(pid_z.Ki)];  % Integral gains for X, Y, Z
% Kd_rot = [num2str(pid_x.Kd), num2str(pid_y.Kd), num2str(pid_z.Kd)];  % Derivative gains for X, Y, Z
end
