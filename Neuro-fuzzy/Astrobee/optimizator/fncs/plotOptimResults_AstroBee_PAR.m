function plotOptimResults_AstroBee_PAR(optimProblem)
% Plots optimization results for Astrobee fuzzy controller.
%
% INPUT:
%   optimProblem - Structure with optimization results

%% Setup
currentProblem = optimProblem;
axis = currentProblem.axis;
output = currentProblem.output;
optimName = currentProblem.name;
MopsoHistory = currentProblem.output.MopsoHistory;
figPathFile = ['outputs/results/', optimName, '-'];

lastUnderscore = strfind(optimName, '_');
lastUnderscore = lastUnderscore(end);
version = optimName(lastUnderscore:end);

controller = currentProblem.problem.controller;
t0 = 0; % s
t1 = 5; % s
t2 = 30; % s
rt = currentProblem.rt; % deg

%% Pareto Front Plot
figPareto = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Pareto Front', ...
    'Units', 'centimeters', 'Position', [0 0 12 12]);
subplotPareto = subplot(1, 1, 1);
scatter(subplotPareto, output.fval(:, 1), output.fval(:, 2), 30, 'o', ...
    'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.67 0.67 0.94], 'DisplayName', 'Pareto Points');
hold on;

[~, minErrorIdx] = min(output.fval(:, 1));
[~, minCostIdx] = min(output.fval(:, 2));
[~, ~, ~, centralIdx] = findParetoCentralPoint(output.x, output.fval);

scatter(subplotPareto, output.fval(minErrorIdx, 1), output.fval(minErrorIdx, 2), 30, ...
    'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.85 0.33 0.1], 'DisplayName', 'Min Error');
scatter(subplotPareto, output.fval(minCostIdx, 1), output.fval(minCostIdx, 2), 30, ...
    'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.93 0.69 0.13], 'DisplayName', 'Min Cost');
scatter(subplotPareto, output.fval(centralIdx, 1), output.fval(centralIdx, 2), 30, ...
    'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.47 0.67 0.19], 'DisplayName', 'Central');

title(subplotPareto, ['Pareto Front: Axis ', num2str(axis)]);
xlabel(subplotPareto, 'Error Objective');
ylabel(subplotPareto, 'Cost Objective');
legend(subplotPareto, 'show');


%% Simulate and Plot Key Solutions
% timeSignal = mainVar.Propagator.Time;
points = {'MinError', 'MinCost', 'Central'};
indices = [minErrorIdx, minCostIdx, centralIdx];
colors = {[0.85 0.33 0.1], [0.93 0.69 0.13], [0.47 0.67 0.19]};

figError = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Error', ...
    'Units', 'centimeters', 'Position', [0 0 12 12]);
subplotError = subplot(1, 1, 1);

figCost = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Cost', ...
    'Units', 'centimeters', 'Position', [0 0 12 12]);
subplotCost = subplot(1, 1, 1);

for i = 1:3
    X = output.x(indices(i), :);
    if strcmp(controller, 'fuzzy')
        % Fuzzy Config

        CONST = fncInitOP();
        torques = CONST.Satellite.MaxTorques;

        CONST.Control.Config = 'fuzzy';
        nvars       = optimProblem.problem.nvars;

        switch nvars
            case 6
                X_error = sort(X(1:3));      % Input 1 limits must be strictly increasing
                X_dev   = sort(X(4:6));      % Input 2 limits must be strictly increasing
            case 12
                X_error = sort(X(1:6));       % Input 1 limits must be strictly increasing
                X_dev   = sort(X(7:12));      % Input 2 limits must be strictly increasing
        end
        X_safe  = [X_error, X_dev];   % Rebuild the safe chromosome

        fisX = CONST.Control.Fuzzy.fis.fisX;
        fisY = CONST.Control.Fuzzy.fis.fisY;
        fisZ = CONST.Control.Fuzzy.fis.fisZ;
        fis = [fisX, fisY, fisZ];

        % Adjust the MF for the fuzzy controller to be optimized
        fis_op = fis(axis);
        switch nvars
            case 6
                fis_op = fisChangeValues_v0(fis_op, X_safe);    %  6 inputs
            case 12
                fis_op = fisChangeValues(fis_op, X_safe);     % 12 inputs
        end
        
        fis(axis) = fis_op;
        CONST.Control.Fuzzy.fis.fisX = fis(1);
        CONST.Control.Fuzzy.fis.fisY = fis(2);
        CONST.Control.Fuzzy.fis.fisZ = fis(3);

        fileName = "outputs/fis/Ax" + axis + "_" + points(i) + version + ".fis";
        writeFIS(fis_op, fileName);
    elseif strcmp(controller, 'pid')
        % PID Config
        CONST = fncInitOP();
        torques = CONST.Satellite.MaxTorques;
        CONST.Control.Config = 'pid';
        CONST.Control.PID.values.Kp_rot(axis) = X(1);
        CONST.Control.PID.values.Ki_rot(axis) = X(2);
        CONST.Control.PID.values.Kd_rot(axis) = X(3);
        PID.Kp_rot   = X(1);
        PID.Ki_rot   = X(2);
        PID.Kd_rot   = X(3);
        fileName = "outputs/pid/Ax" + axis + "_" + points(i) + version;
        save(fileName,"PID")

    elseif strcmp(controller, 'hinf')
        % H_inf Config
        CONST = fncInitOP();
        torques = CONST.Satellite.MaxTorques;
        CONST.Control.Config = 'hinf';
        I_values = diag(CONST.Satellite.Inertia); % [Ixx, Iyy, Izz]
        Tmax_values = CONST.Satellite.MaxTorques; % [0.089, 0.040, 0.048]
        K_temp = Kcalc_Hinf_Comb(X(1), X(2), X(3), X(4), X(5), X(6), X(7), X(8), ...
            I_values, Tmax_values, axis);
        CONST.Control.Hinf.K{axis} = K_temp;

        Hinf.Wu1            = X(1);
        Hinf.w_point        = X(2);
        Hinf.weight_we      = X(3);
        Hinf.weight_wcmd    = X(4);
        Hinf.eps            = X(5);
        Hinf.delta          = X(6);
        Hinf.chi            = X(7);
        Hinf.K_cmd          = X(8);

        fileName = "outputs/hinf/Ax" + axis + "_" + points(i) + version;
        save(fileName,"Hinf")

    else
        return; % Not know controller
    end

    %%% Perform the attitude simulation.
    % Execute sim with maneuver at t=5s
    CONST = runSimulation(CONST, axis, rt, t0, t1, t2);
    c_p = CONST.CurrentState.c_p;
    t = CONST.Time.Total;
    q_error = CONST.CurrentState.q_err;

    errorSignal = abs(q_error(:, axis+1));
    costSignal = abs(c_p(1:end, axis)) / torques(axis);

    plot(subplotError, t, errorSignal, 'Color', colors{i}, 'DisplayName', points{i});
    hold(subplotError, 'on');
    plot(subplotCost, t, costSignal, 'Color', colors{i}, 'DisplayName', points{i});
    hold(subplotCost, 'on');
end

title(subplotError, ['Error Signal: Axis ', num2str(axis)]);
xlabel(subplotError, 'Time [s]');
ylabel(subplotError, '|Error|');
legend(subplotError, 'show');


title(subplotCost, ['Cost Signal: Axis ', num2str(axis)]);
xlabel(subplotCost, 'Time [s]');
ylabel(subplotCost, 'Torque / MaxTorque');
legend(subplotCost, 'show');

%% Pareto Front History Plot
HistoricPoints = MopsoHistory.rep_objectives;

figHisPareto = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Historic Pareto Front', ...
    'Units', 'centimeters', 'Position', [0 0 12 12]);
subplotHisPareto = subplot(1, 1, 1);
markers = {'o', 's', 'd', '^', 'v', 'p', 'h', '*', '+', 'x'};
colors  = [0.00 0.45 0.74;  % Azul oscuro
    0.85 0.33 0.10;  % Naranja
    0.93 0.69 0.13;  % Amarillo
    0.49 0.18 0.56;  % Púrpura
    0.47 0.67 0.19;  % Verde
    0.30 0.75 0.93;  % Cyan
    0.64 0.08 0.18;  % Rojo oscuro
    0.00 0.00 0.00;  % Negro
    0.50 0.50 0.50;  % Gris
    1.00 0.41 0.71]; % Rosa

for jj = 1:10
    points = HistoricPoints(:,:,end+1-jj);

    scatter(subplotHisPareto, points(:, 1), points(:, 2), 30, ...
        'Marker', markers{jj}, ...
        'MarkerEdgeColor', 'k', 'MarkerFaceColor', ...
        colors(jj, :), 'DisplayName', 'Pareto Points');
    hold on;

end

% Saving
saveas(figPareto, [figPathFile, 'Pareto'], 'fig');
saveas(figError, [figPathFile, 'Error'], 'fig');
saveas(figCost, [figPathFile, 'Cost'], 'fig');
saveas(figHisPareto, [figPathFile, 'ParetoHistoric'], 'fig');

end