function plotAxisSummary(CONST, axis)
% PLOTAXISSUMMARY  -  Versión mejorada con tipografía grande y grid potente
%   plotAxisSummary(CONST, axis)  → axis: 1=X(Roll), 2=Y(Pitch), 3=Z(Yaw)

    axisNames = {'X (Roll)', 'Y (Pitch)', 'Z (Yaw)'};
    axisName = axisNames{axis};
    
    t = CONST.Time.Total;
    
    % Euler angles
    euler_rad = quat2eul(CONST.CurrentState.q_p, 'ZYX');  % [yaw, pitch, roll]
    euler_deg = rad2deg(euler_rad);
    euler_deg_axis = [euler_deg(:,3), euler_deg(:,2), euler_deg(:,1)]; % [roll, pitch, yaw]
    
    % Datos del eje seleccionado
    angle_deg   = euler_deg_axis(:, axis);
    omega_axis  = CONST.CurrentState.a_p(:, axis);
    torque_axis = CONST.CurrentState.c_p(:, axis);
    
    control_name = CONST.Control.Config;
    control_name = [upper(control_name(1)) control_name(2:end)];

    % Figura
    figure('Name', ['Axis ' axisName ' - ' control_name], ...
           'NumberTitle', 'off', ...
           'Color', 'w', ...
           'DefaultAxesFontSize', 14, ...
           'DefaultTextFontSize', 14, ...
           'DefaultAxesFontWeight', 'bold');

    % Subplot 1 - Ángulo
    subplot(3,1,1);
    plot(t, angle_deg, 'Color', [0.85 0.00 0.00], 'LineWidth', 2.2);
    title(['Euler Angle - ' axisName], 'FontSize', 18, 'FontWeight', 'bold');
    ylabel('Angle (deg)', 'FontSize', 16, 'FontWeight', 'bold');
    grid on;
    set(gca, 'GridLineStyle', '-', 'LineWidth', 1.1, 'GridAlpha', 0.7);
    set(gca, 'MinorGridLineStyle', ':', 'MinorGridAlpha', 0.5);
    grid minor;
    % xlim([0 15])

    % Subplot 2 - Velocidad angular
    subplot(3,1,2);
    plot(t, omega_axis, 'Color', [0.00 0.35 0.85], 'LineWidth', 2.2);
    title(['Angular Velocity - ' axisName], 'FontSize', 18, 'FontWeight', 'bold');
    ylabel('\omega (rad/s)', 'FontSize', 16, 'FontWeight', 'bold');
    grid on;
    set(gca, 'GridLineStyle', '-', 'LineWidth', 1.1, 'GridAlpha', 0.7);
    set(gca, 'MinorGridLineStyle', ':', 'MinorGridAlpha', 0.5);
    grid minor;
    % xlim([0 15])

    % Subplot 3 - Torque
    subplot(3,1,3);
    plot(t, torque_axis, 'Color', [0.00 0.65 0.00], 'LineWidth', 2.2);
    title(['Control Torque - ' axisName], 'FontSize', 18, 'FontWeight', 'bold');
    xlabel('Time (s)', 'FontSize', 16, 'FontWeight', 'bold');
    ylabel('Torque (Nm)', 'FontSize', 16, 'FontWeight', 'bold');
    grid on;
    set(gca, 'GridLineStyle', '-', 'LineWidth', 1.1, 'GridAlpha', 0.7);
    set(gca, 'MinorGridLineStyle', ':', 'MinorGridAlpha', 0.5);
    grid minor;
    % xlim([0 15])

    % Mejor espaciado entre subplots
    % Si no tienes tightfig, usa esto:
    set(gcf, 'Position', [100 100 800 700]);
    subaxis = get(gcf,'Children');
    for i = 1:length(subaxis)
        if strcmp(get(subaxis(i),'Type'),'axes')
            pos = get(subaxis(i),'Position');
            pos(4) = pos(4) * 1.05;  % un pelín más de altura
            set(subaxis(i),'Position',pos);
        end
    end

    % Opcional: mismo eje X en todos
    linkaxes(get(gcf,'Children'), 'x');
end