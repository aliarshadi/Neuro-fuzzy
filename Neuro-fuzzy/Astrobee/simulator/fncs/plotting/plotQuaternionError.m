function X_plots = plotQuaternionError(CONST)

% Plotting the comparison of the evolution in angles between PID and Fuzzy
% controllers
t =             CONST.Time.Total;
q_p =           CONST.CurrentState.q_err;
control_name =  CONST.Control.Config;

% Plot all 4 quarternion 
X_plots = figure();

plot(t, q_p, 'LineWidth', 1.5);
title(['Quaternion error evolution for ' control_name ' Controller']);

xlabel('Time (s)');
ylabel('q_{error} (-)');
legend('q_0', 'q_1', 'q_2', 'q_3');
grid on;
hold off

end