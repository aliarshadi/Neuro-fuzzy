function plotSimulationResults(CONST)
    % plotSimulationResults Generates 3 independent clean figures for a simulation run.
    % Style is an exact match for image_0.png, with native colormap and boxed legends.
    
    % --- Extract Data ---
    time = CONST.Time.Total;
    
    % 1. Attitude (Quaternions to Euler Angles in ZYX sequence)
    q_p = CONST.CurrentState.q_p; % [qw, qx, qy, qz]
    eul_rad = quat2eul(q_p, 'ZYX'); % Returns [Yaw, Pitch, Roll]
    % We want standard [Roll(X), Pitch(Y), Yaw(Z)] format for plotting
    roll  = rad2deg(eul_rad(:, 3));
    pitch = rad2deg(eul_rad(:, 2));
    yaw   = rad2deg(eul_rad(:, 1));
    
    % Extract Target Angles for plotting references
    r_T = rad2deg(CONST.State.r_T); % [Roll_target, Pitch_target, Yaw_target]
    
    % 2. Angular Velocity
    w_x = CONST.CurrentState.a_p(:, 1);
    w_y = CONST.CurrentState.a_p(:, 2);
    w_z = CONST.CurrentState.a_p(:, 3);
    
    % 3. Control Torques
    tau_x = CONST.CurrentState.c_p(:, 1);
    tau_y = CONST.CurrentState.c_p(:, 2);
    tau_z = CONST.CurrentState.c_p(:, 3);

    % --- Styling Configuration (Matching image_0.png exactly) ---
    % Use native MATLAB lines colormap (Blue, Orange, Green/Yellow, Purple...)
    colors = lines(3); % Match standard colors from image
    lineWidth = 1.5;
    fontSize  = 11;
    
    % =========================================================================
    % FIGURE 1: ATTITUDE EVOLUTION (EULER ANGLES [deg])
    % =========================================================================
    figure('Name', 'Attitude Evolution', 'Color', 'w', 'Position', [100, 100, 600, 400]);
    hold on; box on; grid on;
    
    % Plot Trajectories (colors based onLines map, order Blue, Orange, Green)
    plot(time, roll,  'Color', colors(1,:), 'LineWidth', lineWidth, 'DisplayName', 'Roll (\phi)');
    plot(time, pitch, 'Color', colors(2,:), 'LineWidth', lineWidth, 'DisplayName', 'Pitch (\theta)');
    plot(time, yaw,   'Color', colors(3,:), 'LineWidth', lineWidth, 'DisplayName', 'Yaw (\psi)');
    
    % Plot Targets (Dashed lines, matching colors, thinnner)
    plot([time(1) time(end)], [r_T(1) r_T(1)], '--', 'Color', colors(1,:), 'LineWidth', 1, 'HandleVisibility', 'off');
    plot([time(1) time(end)], [r_T(2) r_T(2)], '--', 'Color', colors(2,:), 'LineWidth', 1, 'HandleVisibility', 'off');
    plot([time(1) time(end)], [r_T(3) r_T(3)], '--', 'Color', colors(3,:), 'LineWidth', 1, 'HandleVisibility', 'off');
    
    xlabel('Time [s]', 'FontSize', fontSize);
    ylabel('Attitude angle [deg]', 'FontSize', fontSize);
    set(gca, 'FontSize', fontSize, 'LineWidth', 1);
    lgd1 = legend('show', 'Location', 'best');
    % set(lgd1, 'Box', 'off'); % REMOVED: Legend now has a box.
    
    % =========================================================================
    % FIGURE 2: ANGULAR VELOCITY [rad/s]
    % =========================================================================
    figure('Name', 'Angular Velocity', 'Color', 'w', 'Position', [150, 150, 600, 400]);
    hold on; box on; grid on;
    
    plot(time, w_x, 'Color', colors(1,:), 'LineWidth', lineWidth, 'DisplayName', '\omega_x');
    plot(time, w_y, 'Color', colors(2,:), 'LineWidth', lineWidth, 'DisplayName', '\omega_y');
    plot(time, w_z, 'Color', colors(3,:), 'LineWidth', lineWidth, 'DisplayName', '\omega_z');
    
    xlabel('Time [s]', 'FontSize', fontSize);
    ylabel('Angular velocity [rad/s]', 'FontSize', fontSize);
    set(gca, 'FontSize', fontSize, 'LineWidth', 1);
    lgd2 = legend('show', 'Location', 'northeast');
    % set(lgd2, 'Box', 'off'); % REMOVED: Legend now has a box.
    
    % =========================================================================
    % FIGURE 3: CONTROL TORQUES [N·m]
    % =========================================================================
    figure('Name', 'Control Torques', 'Color', 'w', 'Position', [200, 200, 600, 400]);
    hold on; box on; grid on;
    
    plot(time, tau_x, 'Color', colors(1,:), 'LineWidth', lineWidth, 'DisplayName', '\tau_x');
    plot(time, tau_y, 'Color', colors(2,:), 'LineWidth', lineWidth, 'DisplayName', '\tau_y');
    plot(time, tau_z, 'Color', colors(3,:), 'LineWidth', lineWidth, 'DisplayName', '\tau_z');
    
    xlabel('Time [s]', 'FontSize', fontSize);
    ylabel('Torque [N\cdotm]', 'FontSize', fontSize);
    set(gca, 'FontSize', fontSize, 'LineWidth', 1);
    lgd3 = legend('show', 'Location', 'northeast');
    % set(lgd3, 'Box', 'off'); % REMOVED: Legend now has a box.

end