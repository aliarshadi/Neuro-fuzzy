function GetMultipleParetoPlot(optimProblem1, optimProblem2, optimProblem3)

% GetMultipleParetoPlot plots Pareto Fronts in a single graphic
% Author: Ramon Albareda Montenegro (2023)

if nargin < 3
    optimProblem3 = [];
end

axis = optimProblem1.axis;
output1 = optimProblem1.output;
output2 = optimProblem2.output;
outputs = {output1, output2};
PF1 = output1.fval;
PF2 = output2.fval;
PFs = {PF1, PF2};
optimNames = {optimProblem1.name, optimProblem2.name};
controllers = {optimProblem1.problem.controller, optimProblem2.problem.controller};
if ~isempty(optimProblem3)
    output3 = optimProblem3.output;
    outputs{3} = output3;
    PFs{3} = output3.fval;
    optimNames{3} = optimProblem3.name;
    controllers{3} = optimProblem3.problem.controller;
end

optimName = optimNames{1};
lastUnderscore = strfind(optimName, '_');
lastUnderscore = lastUnderscore(end); 
vers = optimName(lastUnderscore:end);

% Generate controller initials
initials = '';
for i = 1:length(controllers)
    if strcmp(controllers{i}, 'fuzzy')
        initials = [initials 'F'];
    elseif strcmp(controllers{i}, 'pid')
        initials = [initials 'P'];
    elseif strcmp(controllers{i}, 'hinf')
        initials = [initials 'H'];
    end
end

%% ALGORITHM
%%% PARETO PLOT
figPathFile = ['outputs/controllersCompare/figs/' 'AstroBee-Comp-Ax' num2str(axis) '-MOPSO_' vers initials];
dataPathFile = ['outputs/controllersCompare/' 'AstroBee-Comp-Ax' num2str(axis) '-MOPSO_' vers initials];
% Init figure.
figPareto = figure('Color',[0.8,0.8,0.8],'Name','Pareto Fronts Comparison',...
    'Units','centimeters','Position',[0 0 12.0 12.0],'PaperUnits',...
    'centimeters','PaperPosition',[0 0 12.0 12.0],'PaperPositionMode',...
    'manual','Renderer','painters');
figParetoFile = [figPathFile '_Pareto'];
plotPareto = subplot(1,1,1);
% Format figure.
plotPareto.FontSize = 12;
plotPareto.Title.String = ['\bf Pareto fronts for axis ' num2str(axis)];
plotPareto.Title.FontSize = 14;
plotPareto.Box = 'on';
plotPareto.LineWidth = 1;
plotPareto.XLabel.String = '\bf Error Objective';
plotPareto.XLabel.FontSize = 12;
plotPareto.XLabel.FontWeight = 'bold';
plotPareto.XColor = [0 0 0];
plotPareto.YLabel.String = '\bf Cost Objective';
plotPareto.YLabel.FontSize = 12;
plotPareto.YLabel.FontWeight = 'bold';
plotPareto.YColor = [0 0 0];
hold on
plotParetoLgn = legend('show');
plotParetoLgn.FontSize = 10;
plotParetoLgn.FontWeight = 'normal';
plotParetoLgn.FontName = 'Courant';
plotParetoLgn.FontNameMode = 'manual';
plotParetoLgn.Color = [0.9 0.9 0.9];
plotParetoLgn.EdgeColor = [0 0 0];

% Plot pareto points.
faceColors = {"#FFC300 ", "#789BFF", "#00CC66"};
for k = 1:length(controllers)
    last_ = strfind(optimNames{k}, '_');
    last_ = last_(end);
    id = optimNames{k}(last_:end);
    chartParetoK = scatter(plotPareto, PFs{k}(:,1), PFs{k}(:,2));
    chartParetoK.Marker = 'o';
    chartParetoK.LineWidth = 1;
    chartParetoK.MarkerEdgeColor = [0 0 0];
    chartParetoK.MarkerFaceColor = faceColors{k};
    chartParetoK.SizeData = 30;
    chartParetoK.DisplayName = ['Pareto ' controllers{k} id];
end

%% Simulate and Plot Key Solutions
figError = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Error', ...
    'Units', 'centimeters', 'Position', [0 0 12 12]);
subplotError = subplot(1, 1, 1);

figCost = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Cost', ...
    'Units', 'centimeters', 'Position', [0 0 12 12]);
subplotCost = subplot(1, 1, 1);

cases = {'MinError', 'MinCost', 'Central'};
colors = {[0.85 0.33 0.10], [0.93 0.69 0.13], [0.47 0.67 0.19];
          [0.33 0.10 0.85], [0.69 0.13 0.93], [0.67 0.19 0.47];
          [0.75 0.23 0.3], [0.73 0.59 0.33], [0.37 0.57 0.09]};
simbol = {'-', '--', ':'};

t0 = 0; % s
t1 = 5; % s
t2 = 30; % s
rt = optimProblem1.rt;

for k = 1:length(controllers)
    output = outputs{k};
    last_ = strfind(optimNames{k}, '_');
    last_ = last_(end);
    id = optimNames{k}(last_:end);

    if strcmp(controllers{k}, 'fuzzy')
        % Fuzzy controller
        [~, minErrorIdx] = min(output.fval(:, 1));
        [~, minCostIdx] = min(output.fval(:, 2));
        [~, ~, ~, centralIdx] = findParetoCentralPoint(output.x, output.fval);

        points = {['MinError_{' controllers{k} id '}'], ['MinCost_{' controllers{k} id '}'], ['Central_{' controllers{k} id '}']};
        indices = [minErrorIdx, minCostIdx, centralIdx];
        
        scatter(plotPareto, output.fval(minErrorIdx, 1), output.fval(minErrorIdx, 2), 30, ...
            'MarkerEdgeColor', 'k', 'MarkerFaceColor', colors{k,1}, 'DisplayName', ['Min Error_{' controllers{k} id '}']);
        scatter(plotPareto, output.fval(minCostIdx, 1), output.fval(minCostIdx, 2), 30, ...
            'MarkerEdgeColor', 'k', 'MarkerFaceColor', colors{k,2}, 'DisplayName', ['Min Cost_{' controllers{k} id '}']);
        scatter(plotPareto, output.fval(centralIdx, 1), output.fval(centralIdx, 2), 30, ...
            'MarkerEdgeColor', 'k', 'MarkerFaceColor', colors{k,3}, 'DisplayName', ['Central_{' controllers{k} id '}']);

    elseif strcmp(controllers{k}, 'pid')
        % PID controller
        [~, minErrorIdx] = min(output.fval(:, 1));
        [~, minCostIdx] = min(output.fval(:, 2));
        [~, ~, ~, centralIdx] = findParetoCentralPoint(output.x, output.fval);

        points = {['MinError_{' controllers{k} id '}'], ['MinCost_{' controllers{k} id '}'], ['Central_{' controllers{k} id '}']};
        indices = [minErrorIdx, minCostIdx, centralIdx];

        scatter(plotPareto, output.fval(minErrorIdx, 1), output.fval(minErrorIdx, 2), 30, ...
            'MarkerEdgeColor', 'k', 'MarkerFaceColor', colors{k,1}, 'DisplayName', ['Min Error_{' controllers{k} id '}']);
        scatter(plotPareto, output.fval(minCostIdx, 1), output.fval(minCostIdx, 2), 30, ...
            'MarkerEdgeColor', 'k', 'MarkerFaceColor', colors{k,2}, 'DisplayName', ['Min Cost_{' controllers{k} id '}']);
        scatter(plotPareto, output.fval(centralIdx, 1), output.fval(centralIdx, 2), 30, ...
            'MarkerEdgeColor', 'k', 'MarkerFaceColor', colors{k,3}, 'DisplayName', ['Central_{' controllers{k} id '}']);

    elseif strcmp(controllers{k}, 'hinf')
        % H_inf controller
        [~, minErrorIdx] = min(output.fval(:, 1));
        [~, minCostIdx] = min(output.fval(:, 2));
        [~, ~, ~, centralIdx] = findParetoCentralPoint(output.x, output.fval);

        points = {['MinError_{' controllers{k} id '}'], ['MinCost_{' controllers{k} id '}'], ['Central_{' controllers{k} id '}']};
        indices = [minErrorIdx, minCostIdx, centralIdx];

        scatter(plotPareto, output.fval(minErrorIdx, 1), output.fval(minErrorIdx, 2), 30, ...
            'MarkerEdgeColor', 'k', 'MarkerFaceColor', colors{k,1}, 'DisplayName', ['Min Error_{' controllers{k} id '}']);
        scatter(plotPareto, output.fval(minCostIdx, 1), output.fval(minCostIdx, 2), 30, ...
            'MarkerEdgeColor', 'k', 'MarkerFaceColor', colors{k,2}, 'DisplayName', ['Min Cost_{' controllers{k} id '}']);
        scatter(plotPareto, output.fval(centralIdx, 1), output.fval(centralIdx, 2), 30, ...
            'MarkerEdgeColor', 'k', 'MarkerFaceColor', colors{k,3}, 'DisplayName', ['Central_{' controllers{k} id '}']);
    else
        return; % Not known controller
    end

    for i = 1:3
        X = output.x(indices(i), :);
        currentCase = cases{i};

        if strcmp(controllers{k}, 'fuzzy')
            % Fuzzy Config
            CONST = fncInit();
            torques = CONST.Satellite.MaxTorques;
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

        elseif strcmp(controllers{k}, 'pid')
            % PID Config
            CONST = fncInit();
            torques = CONST.Satellite.MaxTorques;
            CONST.Control.Config = 'pid';
            CONST.Control.PID.values.Kp_rot(axis) = X(1);
            CONST.Control.PID.values.Ki_rot(axis) = X(2);
            CONST.Control.PID.values.Kd_rot(axis) = X(3);

        elseif strcmp(controllers{k}, 'hinf')
            % H_inf Config
            CONST = fncInit();
            torques = CONST.Satellite.MaxTorques;
            CONST.Control.Config = 'hinf';
            I_values = diag(CONST.Satellite.Inertia); % [Ixx, Iyy, Izz]
            Tmax_values = CONST.Satellite.MaxTorques; % [0.089, 0.040, 0.048]
            K_temp = Kcalc_Hinf(X(1), X(2), X(3), X(4), X(5), X(6), I_values, Tmax_values, axis);
            CONST.Control.Hinf.K{axis} = K_temp;
        else
            return; % Not known controller
        end

        %%% Perform the attitude simulation.
        % Execute sim with maneuver at t=5s
        CONST = runSimulation(CONST, axis, rt, t0, t1, t2);

        c_p = CONST.CurrentState.c_p;
        t = CONST.Time.Total;
        q_error = CONST.CurrentState.q_err;

        errorSignal = abs(q_error(:, axis+1));
        costSignal = abs(c_p(1:end, axis)) / torques(axis);

        plot(subplotError, t, errorSignal, simbol{k}, 'Color', colors{1,i}, 'DisplayName', points{i});
        hold(subplotError, 'on');
        plot(subplotCost, t, costSignal, simbol{k}, 'Color', colors{1,i}, 'DisplayName', points{i});
        hold(subplotCost, 'on');

        compareProblem.([controllers{k} id]).(currentCase).errorSignal = errorSignal;
        compareProblem.([controllers{k} id]).(currentCase).costSignal = costSignal;
    end
end

title(subplotError, ['Error Signal: Axis ', num2str(axis)]);
xlabel(subplotError, 'Time [s]');
ylabel(subplotError, '|Error|');
legend(subplotError, 'show');

title(subplotCost, ['Cost Signal: Axis ', num2str(axis)]);
xlabel(subplotCost, 'Time [s]');
ylabel(subplotCost, 'Torque / MaxTorque');
legend(subplotCost, 'show');

%% Outputs
saveas(figPareto,figParetoFile,'fig');
saveas(figError, [figPathFile, '_Error'], 'fig');
saveas(figCost, [figPathFile, '_Cost'], 'fig');

saveas(figPareto,figParetoFile,'png');
saveas(figError, [figPathFile, '_Error'], 'png');
saveas(figCost, [figPathFile, '_Cost'], 'png');

save(dataPathFile, 'compareProblem');
end