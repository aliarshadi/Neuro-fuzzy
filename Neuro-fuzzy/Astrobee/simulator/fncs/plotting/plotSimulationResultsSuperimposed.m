function plotSimulationResultsSuperimposed(results_cell)
    % plotSimulationResultsSuperimposed 
    % Extrae la respuesta primaria de cada simulación independiente y 
    % las superpone en el mismo espacio temporal [0 - 30s].

    % --- Extraer Datos de la Simulación 1 (Eje X - Roll) ---
    time = results_cell{1}.Time.Total;
    
    q_p1 = results_cell{1}.CurrentState.q_p;
    eul_rad1 = quat2eul(q_p1, 'ZYX');
    roll_1 = rad2deg(eul_rad1(:, 3)); % Extraemos solo el Roll
    w_x1 = results_cell{1}.CurrentState.a_p(:, 1);
    tau_x1 = results_cell{1}.CurrentState.c_p(:, 1);

    % --- Extraer Datos de la Simulación 2 (Eje Y - Pitch) ---
    q_p2 = results_cell{2}.CurrentState.q_p;
    eul_rad2 = quat2eul(q_p2, 'ZYX');
    pitch_2 = rad2deg(eul_rad2(:, 2)); % Extraemos solo el Pitch
    w_y2 = results_cell{2}.CurrentState.a_p(:, 2);
    tau_y2 = results_cell{2}.CurrentState.c_p(:, 2);

    % --- Extraer Datos de la Simulación 3 (Eje Z - Yaw) ---
    q_p3 = results_cell{3}.CurrentState.q_p;
    eul_rad3 = quat2eul(q_p3, 'ZYX');
    yaw_3 = rad2deg(eul_rad3(:, 1)); % Extraemos solo el Yaw
    w_z3 = results_cell{3}.CurrentState.a_p(:, 3);
    tau_z3 = results_cell{3}.CurrentState.c_p(:, 3);

    % --- Configuración de Estilo ---
    colors = ['blue', 'red', 'black']; % Azul, Naranja, Verde estándar de MATLAB
    lineWidth = 1.5;
    fontSize  = 11;
    labelSize = 12;

    % =========================================================================
    % FIGURA 1: ÁNGULOS DE EULER SUPERPUESTOS
    % =========================================================================
    figure('Name', 'Attitude Evolution', 'Color', 'w', 'Position', [100, 100, 600, 400]);
    hold on; box on; grid on;

    % Línea de referencia del Target (20 grados)
    % plot([time(1) time(end)], [20 20], '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1, 'HandleVisibility', 'off');

    plot(time, roll_1,  'Color', 'blue', 'LineWidth', lineWidth, 'DisplayName', 'Roll (X)', 'LineStyle','-');
    plot(time, pitch_2, 'Color', 'red', 'LineWidth', lineWidth, 'DisplayName', 'Pitch (Y)', 'LineStyle','--');
    plot(time, yaw_3,   'Color', 'black', 'LineWidth', lineWidth, 'DisplayName', 'Yaw (Z)', 'LineStyle','-.');

    xlabel('Time [s]', 'FontSize', labelSize, 'FontWeight', 'bold');
    ylabel('Attitude angle [deg]', 'FontSize', labelSize, 'FontWeight', 'bold');
    set(gca, 'FontSize', fontSize, 'LineWidth', 1, 'FontWeight', 'bold');
    legend('show', 'Location', 'best'); % La leyenda sale con cajón por defecto

    % =========================================================================
    % FIGURA 2: VELOCIDAD ANGULAR SUPERPUESTA
    % =========================================================================
    figure('Name', 'Angular Velocity Superimposed', 'Color', 'w', 'Position', [150, 150, 600, 400]);
    hold on; box on; grid on;

    plot(time, w_x1, 'Color', colors(1,:), 'LineWidth', lineWidth, 'DisplayName', '\omega_x');
    plot(time, w_y2, 'Color', colors(2,:), 'LineWidth', lineWidth, 'DisplayName', '\omega_y');
    plot(time, w_z3, 'Color', colors(3,:), 'LineWidth', lineWidth, 'DisplayName', '\omega_z');

    xlabel('Time [s]', 'FontSize', labelSize, 'FontWeight', 'bold');
    ylabel('Angular velocity [rad/s]', 'FontSize', labelSize, 'FontWeight', 'bold');
    set(gca, 'FontSize', fontSize, 'LineWidth', 1, 'FontWeight', 'bold');
    legend('show', 'Location', 'northeast');

    % =========================================================================
    % FIGURA 3: TORQUES SUPERPUESTOS
    % =========================================================================
    figure('Name', 'Control Torques Superimposed', 'Color', 'w', 'Position', [200, 200, 600, 400]);
    hold on; box on; grid on;

    plot(time, tau_x1, 'Color', colors(1,:), 'LineWidth', lineWidth, 'DisplayName', '\tau_x');
    plot(time, tau_y2, 'Color', colors(2,:), 'LineWidth', lineWidth, 'DisplayName', '\tau_y');
    plot(time, tau_z3, 'Color', colors(3,:), 'LineWidth', lineWidth, 'DisplayName', '\tau_z');

    xlabel('Time [s]', 'FontSize', labelSize, 'FontWeight', 'bold');
    ylabel('Torque [N\cdotm]', 'FontSize', labelSize, 'FontWeight', 'bold');
    set(gca, 'FontSize', fontSize, 'LineWidth', 1, 'FontWeight', 'bold');
    legend('show', 'Location', 'northeast');

end