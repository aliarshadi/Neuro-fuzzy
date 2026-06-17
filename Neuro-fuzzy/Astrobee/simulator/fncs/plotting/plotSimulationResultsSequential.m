function plotSimulationResultsSequential(CONST)
    % plotSimulationResultsSequential Generates unified plots for the sequential analysis.
    % 1: Global Attitude Eigenangle Error (rad) - from q_err
    % 2: Global Control Torque Norm (Nm) - from c_p
    % Match styles of image_0.png and image_1.png (boxed legends, native colors).
    
    % --- Extract Data ---
    time = CONST.Time.Total;
    
    % 1. Global Attitude Error (Eigenangle) from q_err cuaternions
    q_err = CONST.CurrentState.q_err; % [qw, qx, qy, qz]
    % Calculate global eigenangle error: 2 * atan2(norm(vec), abs(qw))
    eigenangle_rad = zeros(size(q_err, 1), 1);
    for i = 1:size(q_err, 1)
        qw = q_err(i,1);
        vec = q_err(i,2:4);
        eigenangle_rad(i) = 2 * atan2(norm(vec), abs(qw));
    end
    
    % 2. Global Control Torque Norm
    tau = CONST.CurrentState.c_p; % [tau_x, tau_y, tau_z]
    tau_norm = sqrt(sum(tau.^2, 2)); % Euclidean norm (magnitude)

    % --- Styling Configuration (Matching image_0.png exactly) ---
    colors = lines(3); % Match standard colors from image
    lineWidth = 1.5;
    fontSize  = 11;
    labelSize = 12;
    
    % =========================================================================
    % FIGURE 1: ATTITUDE EIGENANGLE ERROR [rad]
    % =========================================================================
    figure('Name', 'Eigenangle Error Sequential', 'Color', 'w', 'Position', [100, 100, 600, 400]);
    hold on; box on; grid on;
    
    plot(time, eigenangle_rad, 'Color', colors(1,:), 'LineWidth', lineWidth, 'DisplayName', 'Global Error');
    
    % Label Axes with large, bold text
    xlabel('Time [s]', 'FontSize', labelSize, 'FontWeight', 'bold');
    ylabel('Attitude Eigenangle Error [rad]', 'FontSize', labelSize, 'FontWeight', 'bold');
    
    % Axis numbers large and bold
    set(gca, 'FontSize', fontSize, 'LineWidth', 1, 'FontWeight', 'bold');
    
    % Legend has a box
    lgd1 = legend('show', 'Location', 'best');
    % set(lgd1, 'Box', 'off'); % Removed to keep the box.
    
    % =========================================================================
    % FIGURE 2: CONTROL TORQUE NORM ||\tau|| [N·m]
    % =========================================================================
    figure('Name', 'Control Torque Norm Sequential', 'Color', 'w', 'Position', [150, 150, 600, 400]);
    hold on; box on; grid on;
    
    plot(time, tau_norm, 'Color', colors(1,:), 'LineWidth', lineWidth, 'DisplayName', 'Global Effort ||\tau||');
    
    xlabel('Time [s]', 'FontSize', labelSize, 'FontWeight', 'bold');
    ylabel('Control Torque Norm ||\tau|| [N\cdotm]', 'FontSize', labelSize, 'FontWeight', 'bold');
    
    set(gca, 'FontSize', fontSize, 'LineWidth', 1, 'FontWeight', 'bold');
    
    % Legend has a box
    lgd2 = legend('show', 'Location', 'best');
    % set(lgd2, 'Box', 'off');

end