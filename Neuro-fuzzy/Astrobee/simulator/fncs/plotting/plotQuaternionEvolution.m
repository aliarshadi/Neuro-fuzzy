function X_plots = plotQuaternionEvolution(CONST)

% Plotting the comparison of the evolution in angles between PID and Fuzzy
% controllers
t =             CONST.Time.Total;
q_p =           CONST.CurrentState.q_p;
control_name =  CONST.Control.Config;

% Plot all 4 quarternion 
X_plots = figure();

plot(t, q_p, 'LineWidth', 1.5);
% hold on; plot(time, r_pp(:,1), 'LineWidth', 1.5);
% plot(t, euler_angles(:,1), 'b', 'LineWidth', 1.5);  % Plot PID for comparison
title(['Quaternion evolution for ' control_name ' Controller']);

xlabel('Time (s)');
ylabel('q_r (-)');
legend('q_0', 'q_1', 'q_2', 'q_3');
grid on;

end