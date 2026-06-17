function X_plots = plotAngularVelocity (CONST)
% Plotting the evolution in time of the angular velocity for each axis

t =  CONST.Time.Total;
a_p =   CONST.CurrentState.a_p;
control_name = CONST.Control.Config;

figure()
subplot(3,1,1);
plot(t, a_p(:,1),'LineWidth', 1.5);
% hold on; plot(time, a_pp(:,1), 'LineWidth', 1.5);

title(['Angular velocity in X-Axis for ' control_name ' Controller']);
xlabel('Time (s)');
ylabel('\omega (rad/s)');
grid on;

subplot(3,1,2);
plot(t, a_p(:,2),'LineWidth', 1.5);
% hold on; plot(time, a_pp(:,2), 'LineWidth', 1.5);
title(['Angular velocity in Y-Axis for ' control_name ' Controller']);
xlabel('Time (s)');
ylabel('\omega (rad/s)');
grid on;

subplot(3,1,3);
plot(t, a_p(:,3),'LineWidth', 1.5);
% hold on; plot(time, a_pp(:,3), 'LineWidth', 1.5);
title(['Angular velocity in Z-Axis for ' control_name ' Controller']);
xlabel('Time (s)');
ylabel('\omega (rad/s)');
grid on;
end