function X_plots = plotTorquesEvolution (CONST)
% Plotting the evolution in time of the torques applied by fuzzy controller
% Interpolate torques_fuzzyX to match the length of t_fuzzy1
% time = linspace(t(1), t(end), length(c_p));  % Create a time vector for torques
% c_p = interp1(time, c_p, t); % Interpolate X torque
t =  CONST.Time.Total;
c_p =   CONST.CurrentState.c_p;
control_name = CONST.Control.Config;

figure();
subplot(3,1,1);
plot(t, c_p(:,1), 'b', 'LineWidth', 1.5);
% hold on; plot(time, c_pp(:,1), 'LineWidth', 1.5);
title(['Control Torque in X-Axis for ' control_name ' Controller']);
xlabel('Time (s)');
ylabel('Torque (Nm)');
grid on;

subplot(3,1,2);
plot(t, c_p(:,2), 'b', 'LineWidth', 1.5);
% hold on; plot(time, c_pp(:,2), 'LineWidth', 1.5);
title(['Control Torque in Y-Axis for ' control_name ' Controller']);
xlabel('Time (s)');
ylabel('Torque (Nm)');
grid on;

subplot(3,1,3);
plot(t, c_p(:,3), 'b', 'LineWidth', 1.5);
% hold on; plot(time, c_pp(:,3), 'LineWidth', 1.5);
title(['Control Torque in Z-Axis for ' control_name ' Controller']);
xlabel('Time (s)');
ylabel('Torque (Nm)');
grid on;
end
