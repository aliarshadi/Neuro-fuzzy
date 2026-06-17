function GetMetricResponse(optimProblem1,optimProblem2)

% GetMetricResponse plots the response for a single maneuver of different
% optimized controller points (Lower error and Cost and Central point).
% This function also perform some metrics of the response: Maximum
% overshopot (Mp) and setting time (tp)

% Author: Cristian Flores Rodriguez (2025)

global compareProblem
if ~isfield(compareProblem, 'fuzzy')
    compareProblem.fuzzy = struct();
    compareProblem.PID = struct();
end
axis = optimProblem1.axis;
output1 = optimProblem1.output;
output2 = optimProblem2.output;
optimName1 = optimProblem1.name;optimName2 = optimProblem2.name;
v1 = optimName1(end-1:end); v2 = optimName2(end-1:end); vers = [num2str(v1), num2str(v2)];
controller = {optimProblem1.problem.controller, optimProblem2.problem.controller}; %, 'hinf'
cases = {'MinError', 'MinCost', 'Central'};

%% Simulate and Plot Key Solutions
t0 = 0; % s
t1 = 5; % s
t2 = 30; % s
rt = 20; % deg
for k = 1:length(controller)

    if strcmp(controller(k), 'fuzzy')

        % Fuzzy controller
        [~, minErrorIdx1] = min(output1.fval(:, 1));
        [~, minCostIdx1] = min(output1.fval(:, 2));
        [~, ~, ~, centralIdx1] = findParetoCentralPoint(output1.x, output1.fval);

        indices = [minErrorIdx1, minCostIdx1, centralIdx1];
        output = output1;

    elseif strcmp(controller(k), 'pid')

        % PID controller
        [~, minErrorIdx2] = min(output2.fval(:, 1));
        [~, minCostIdx2] = min(output2.fval(:, 2));
        [~, ~, ~, centralIdx2] = findParetoCentralPoint(output2.x, output2.fval);

        indices = [minErrorIdx2, minCostIdx2, centralIdx2];
        output = output2;

    elseif strcmp(controller(k), 'hinf')
        % H_inf controller
        return; % Placeholder
    else
        return; % Not know controller
    end

    for i = 1:3
        X = output.x(indices(i), :);
        if strcmp(controller(k), 'fuzzy')

            % Fuzzy Config
            CONST = fncInit();
            CONST.Control.Config = 'fuzzy';
            fisX = CONST.Control.Fuzzy.fis.fisX;
            fisY = CONST.Control.Fuzzy.fis.fisY;
            fisZ = CONST.Control.Fuzzy.fis.fisZ;
            fis = [fisX, fisY, fisZ];

            % Adjust the MF for the fuzzy controller to be optimized
            fis_op = fis(axis);
            fis_op = fisChangeValues(fis_op, X);
            fis(axis) = fis_op;
            CONST.Control.Fuzzy.fis.fisX = fis(1);
            CONST.Control.Fuzzy.fis.fisY = fis(2);
            CONST.Control.Fuzzy.fis.fisZ = fis(3);

        elseif strcmp(controller(k), 'pid')

            % PID Config
            CONST = fncInit();
            CONST.Control.Config = 'pid';
            CONST.Control.PID.values.Kp_rot(axis) = X(1);
            CONST.Control.PID.values.Ki_rot(axis) = X(2);
            CONST.Control.PID.values.Kd_rot(axis) = X(3);

        elseif strcmp(controller(k), 'hinf')
            % H_inf Config
            return; % Placeholder
        else
            return; % Not know controller
        end

        %%% Perform the attitude simulation.
        % Execute sim with maneuver at t=5s
        CONST = runSimulation(CONST, axis, rt, t0, t1, t2);

        r_p = CONST.CurrentState.r_p;
        a_p = CONST.CurrentState.a_p;
        c_p = CONST.CurrentState.c_p;
        t = CONST.Time.Total;

        currentCase = cases{i};

        global compareProblem

        if strcmp(controller(k), 'fuzzy')
            compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).angle = r_p(:, axis);
            compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).angularVelocity = a_p(:, axis);
            compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).torque = c_p(:, axis);
            compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).time = t;

            metrics = calculateMetrics(t, r_p(:, axis), axis, 20); % 20 grados es el valor final
            compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).metrics = metrics;


        elseif strcmp(controller(k), 'pid')
            compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).angle = r_p(:, axis);
            compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).angularVelocity = a_p(:, axis);
            compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).torque = c_p(:, axis);
            compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).time = t;

            metrics = calculateMetrics(t, r_p(:, axis), axis, 20); % 20 grados es el valor final
            compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).metrics = metrics;


        elseif strcmp(controller(k), 'hinf')
            compareProblem.Hinf.(currentCase).errorSignal = errorSignal;
            compareProblem.Hinf.(currentCase).costSignal = costSignal;
        else
            return; % Not know controller
        end

    end

end

% Configuración
points01 = {['MinError_{' controller{1} '}'], 'MinCost_{' controller{1} '}', 'Central_{' controller{1} '}'};
points02 = {'MinError_{' controller{2} '}', 'MinCost_{' controller{2} '}', 'Central_{' controller{2} '}'};
colors = {[0.85 0.33 0.1], [0.93 0.69 0.13], [0.47 0.67 0.19]};
figPathFile = ['outputs/controllersCompare/MetricResponse/' 'AstroBee-Comp-Ax' num2str(axis) '_v' vers];

% Figura 1: Ángulo
figAngle = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Angle Evolution', ...
    'Units', 'centimeters', 'Position', [0 0 18 12]);
sgtitle(sprintf('Angle Evolution: Axis %d', axis), 'FontSize', 14, 'FontWeight', 'bold');

for i = 1:3
    currentCase = cases{i};
    subplotAngle = subplot(3, 1, i);
    hold(subplotAngle, 'on');

    % Plotear Fuzzy
    t = compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).time;
    angle = compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).angle;
    plot(subplotAngle, t, angle, 'Color', colors{i}, ...
        'DisplayName', points01{i}, 'LineWidth', 1);

    % Plotear PID
    t = compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).time;
    angle = compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).angle;
    plot(subplotAngle, t, angle, '--', 'Color', colors{i}, ...
        'DisplayName', points02{i}, 'LineWidth', 1);

    % Sobreimprimir métricas
    metricsFuzzy = compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).metrics;
    metricsPID = compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).metrics;
    text_str = sprintf(['Fuzzy: td=%.2fs, Mp=%.2f%%, ts_2=%.2fs, ts_5=%.2fs\n' ...
        'PID: td=%.2fs, Mp=%.2f%%, ts_2=%.2fs, ts_5=%.2fs'], ...
        metricsFuzzy.td, metricsFuzzy.Mp, metricsFuzzy.ts_2, metricsFuzzy.ts_5, ...
        metricsPID.td, metricsPID.Mp, metricsPID.ts_2, metricsPID.ts_5);
    text(subplotAngle, 0.02, 0.98, text_str, 'Units', 'normalized', ...
        'VerticalAlignment', 'top', 'FontSize', 8, 'BackgroundColor', [1 1 1 0.8]);

    % Formato
    title(subplotAngle, currentCase);
    xlabel(subplotAngle, 'Time [s]');
    ylabel(subplotAngle, 'Angle [º]');
    legend(subplotAngle, 'show', 'FontSize', 8, 'Location', 'northeast');
    subplotAngle.FontSize = 10;
    subplotAngle.Box = 'on';
    subplotAngle.LineWidth = 1;
end

% Figura 2: Velocidad Angular
figAngularVelocity = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Angular Velocity', ...
    'Units', 'centimeters', 'Position', [0 0 18 12]);
sgtitle(sprintf('Angular Velocity: Axis %d', axis), 'FontSize', 14, 'FontWeight', 'bold');

for i = 1:3
    currentCase = cases{i};
    subplotAngularVelocity = subplot(3, 1, i);
    hold(subplotAngularVelocity, 'on');

    % Plotear Fuzzy
    t = compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).time;
    angularVelocity = compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).angularVelocity;
    plot(subplotAngularVelocity, t, angularVelocity, 'Color', colors{i}, ...
        'DisplayName', points01{i}, 'LineWidth', 1);

    % Plotear PID
    t = compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).time;
    angularVelocity = compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).angularVelocity;
    plot(subplotAngularVelocity, t, angularVelocity, '--', 'Color', colors{i}, ...
        'DisplayName', points02{i}, 'LineWidth', 1);

    % Formato
    title(subplotAngularVelocity, currentCase);
    xlabel(subplotAngularVelocity, 'Time [s]');
    ylabel(subplotAngularVelocity, '\omega [rad/s]');
    legend(subplotAngularVelocity, 'show', 'FontSize', 8, 'Location', 'northeast');
    subplotAngularVelocity.FontSize = 10;
    subplotAngularVelocity.Box = 'on';
    subplotAngularVelocity.LineWidth = 1;
end

% Figura 3: Par Aplicado
figTorque = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Applied Torque', ...
    'Units', 'centimeters', 'Position', [0 0 18 12]);
sgtitle(sprintf('Applied Torque: Axis %d', axis), 'FontSize', 14, 'FontWeight', 'bold');

for i = 1:3
    currentCase = cases{i};
    subplotTorque = subplot(3, 1, i);
    hold(subplotTorque, 'on');

    % Plotear Fuzzy
    t = compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).time;
    torque = compareProblem.fuzzy.(sprintf('Axis%d', axis)).(currentCase).torque;
    plot(subplotTorque, t, torque, 'Color', colors{i}, ...
        'DisplayName', points01{i}, 'LineWidth', 1);

    % Plotear PID
    t = compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).time;
    torque = compareProblem.PID.(sprintf('Axis%d', axis)).(currentCase).torque;
    plot(subplotTorque, t, torque, '--', 'Color', colors{i}, ...
        'DisplayName', points02{i}, 'LineWidth', 1);

    % Formato
    title(subplotTorque, currentCase);
    xlabel(subplotTorque, 'Time [s]');
    ylabel(subplotTorque, 'Torque [N·m]');
    legend(subplotTorque, 'show', 'FontSize', 8, 'Location', 'northeast');
    subplotTorque.FontSize = 10;
    subplotTorque.Box = 'on';
    subplotTorque.LineWidth = 1;
end

% Guardar figuras
% saveas(figAngle, [figPathFile, sprintf('Angle_Axis%d', axis)], 'svg');
saveas(figAngle, [figPathFile, '_Angle'], 'fig');
% saveas(figAngularVelocity, [figPathFile, sprintf('AngularVelocity_Axis%d', axis)], 'svg');
saveas(figAngularVelocity, [figPathFile, '_AngVelocity'], 'fig');
% saveas(figTorque, [figPathFile, sprintf('Torque_Axis%d', axis)], 'svg');
saveas(figTorque, [figPathFile, '_Torque'], 'fig');

% Guardar compareProblem
compareProblemName = sprintf('AstroBee-Comp-Ax%d-Metric', axis);
save(['outputs/controllersCompare/', compareProblemName], 'compareProblem');

end

