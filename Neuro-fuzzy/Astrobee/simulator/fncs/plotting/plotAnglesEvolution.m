function X_plots = plotAnglesEvolution (CONST)

% Plotting the comparison of the evolution in angles between PID and Fuzzy
% controllers
t =  CONST.Time.Total;
q_p =   CONST.CurrentState.q_p;
r_p0 = quat2eul(q_p, 'ZYX');
r_p = r_p0 * 180 / pi;
control_name = CONST.Control.Config;

% % Unwrap angles to ensure continuity (remove jumps)
% r_p(:,1) = unwrap(r_p(:,1) * pi/180) * 180/pi; % Roll
% r_p(:,2) = unwrap(r_p(:,2) * pi/180) * 180/pi; % Pitch
% r_p(:,3) = unwrap(r_p(:,3) * pi/180) * 180/pi; % Yaw
% 
% % Shift angles to start at 0
% r_p(:,1) = r_p(:,1) - r_p(1,1); % Roll starts at 0
% r_p(:,2) = r_p(:,2) - r_p(1,2); % Pitch starts at 0
% r_p(:,3) = r_p(:,3) - r_p(1,3); % Yaw starts at 0

% Normalize to [0, 360] range
% r_p = mod(r_p, 360);

% Plot Yaw (ψ) over time for Fuzzy Control
X_plots = figure();
subplot(3,1,1);
plot(t, r_p(:,3), 'r', 'LineWidth', 1.5);
% hold on; plot(time, r_pp(:,1), 'LineWidth', 1.5);
% plot(t, euler_angles(:,1), 'b', 'LineWidth', 1.5);  % Plot PID for comparison
title(['Angle position in X-Axis for ' control_name ' Controller']);

xlabel('Time (s)');
ylabel('r_T (degrees)');
% legend('Fuzzy', 'PID');
grid on;

% Plot Pitch (θ) over time for Fuzzy Control
subplot(3,1,2);
plot(t, r_p(:,2), 'r', 'LineWidth', 1.5);
% hold on; plot(time, r_pp(:,2), 'LineWidth', 1.5);
% plot(t, euler_angles(:,2), 'b', 'LineWidth', 1.5);  % Plot PID for comparison
title(['Angle position in Y-Axis for ' control_name ' Controller']);
xlabel('Time (s)');
ylabel('r_T (degrees)');
% legend('Fuzzy', 'PID');
grid on;

% Plot Roll (φ) over time for Fuzzy Control
subplot(3,1,3);
plot(t, r_p(:,1), 'r', 'LineWidth', 1.5);
% hold on; plot(time, r_pp(:,3), 'LineWidth', 1.5);
% plot(t, euler_angles(:,3), 'b', 'LineWidth', 1.5);  % Plot PID for comparison
title(['Angle position in Z-Axis for ' control_name ' Controller']);
xlabel('Time (s)');
ylabel('r_T (degrees)');
% legend('Fuzzy', 'PID');
grid on;
end