function GetMultipleParetoPlotIdx(optimProblem1, optimProblem2, optimProblem3, centralIndices, minErrorIndices, minCostIndices)

% GetMultipleParetoPlot plots Pareto Fronts with DISTINCT SHAPES for key points
% Markers: Square (MinError), Triangle (MinCost), Star (Central)

axis = optimProblem1.axis;
output1 = optimProblem1.output;
output2 = optimProblem2.output;
outputs = {output1, output2};
PF1 = output1.fval;
PF2 = output2.fval;
PFs = {PF1, PF2};
optimNames = {optimProblem1.name, optimProblem2.name};
controllers = {optimProblem1.problem.controller, optimProblem2.problem.controller};
% if ~isempty(optimProblem3)
%     output3 = optimProblem3.output;
%     outputs{3} = output3;
%     PFs{3} = output3.fval;
%     optimNames{3} = optimProblem3.name;
%     controllers{3} = optimProblem3.problem.controller;
% end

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
figParetoFile = [figPathFile '_ParetoIdx'];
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

% Define base colors
hexColors = ["#FFC300", "#789BFF", "#00CC66"]; % Base colors

% Color Strategy: Pastel for background, Vivid for highlights
paretoColors = cell(length(hexColors), 1);
highlightColors = cell(length(hexColors), 1);

for k = 1:length(hexColors)
    rgb = hex2rgb(hexColors(k)); 
    paretoColors{k} = rgb + (1 - rgb) * 0.4; % Pastel
    highlightColors{k} = rgb; % Vivid
end

% Plot pareto points (GENERAL FRONT - CIRCLES)
for k = 1:length(controllers)
    chartParetoK = scatter(plotPareto, PFs{k}(:,1), PFs{k}(:,2));
    chartParetoK.Marker = 'o'; % Círculo para el fondo
    chartParetoK.LineWidth = 0.5;
    chartParetoK.MarkerEdgeColor = [0.2 0.2 0.2];
    chartParetoK.MarkerFaceColor = paretoColors{k};
    chartParetoK.SizeData = 25;
    chartParetoK.DisplayName = ['Pareto ' controllers{k}];
end

%% Simulate and Plot Key Solutions
figError = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Error', ...
    'Units', 'centimeters', 'Position', [0 0 12 12]);
subplotError = subplot(1, 1, 1);

figCost = figure('Color', [0.8, 0.8, 0.8], 'Name', 'Cost', ...
    'Units', 'centimeters', 'Position', [0 0 12 12]);
subplotCost = subplot(1, 1, 1);

cases = {'MinError', 'MinCost', 'Central'};
colorsP = {[0.85 0.33 0.10], [0.93 0.69 0.13], [0.47 0.67 0.19];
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

    % Define indices
    minCostIdx = minCostIndices{k};
    centralIdx = centralIndices{k}; 
    minErrorIdx = minErrorIndices{k}; 
    indices = [minErrorIdx, minCostIdx, centralIdx];

    points = {['MinError_{' controllers{k} '}'], ['MinCost_{' controllers{k} '}'], ['Central_{' controllers{k} '}']};

    % Plot Special Points with DISTINCT SHAPES (Markers)
    % MinError -> 's' (Square / Cuadrado)
    scatter(plotPareto, output.fval(minErrorIdx, 1), output.fval(minErrorIdx, 2), 70, ...
        'Marker', 's', ... % CUADRADO
        'MarkerEdgeColor', 'k', 'LineWidth', 1.2, 'MarkerFaceColor', highlightColors{k}, ...
        'DisplayName', ['Min Error_{' controllers{k} '}']);
    
    % MinCost -> '^' (Triangle / Triángulo)
    scatter(plotPareto, output.fval(minCostIdx, 1), output.fval(minCostIdx, 2), 70, ...
        'Marker', '^', ... % TRIÁNGULO
        'MarkerEdgeColor', 'k', 'LineWidth', 1.2, 'MarkerFaceColor', highlightColors{k}, ...
        'DisplayName', ['Min Cost_{' controllers{k} '}']);
    
    % Central -> 'p' (Pentagram/Star / Estrella)
    scatter(plotPareto, output.fval(centralIdx, 1), output.fval(centralIdx, 2), 80, ... % Un poco más grande para la estrella
        'Marker', 'p', ... % ESTRELLA
        'MarkerEdgeColor', 'k', 'LineWidth', 1.2, 'MarkerFaceColor', highlightColors{k}, ...
        'DisplayName', ['Central_{' controllers{k} '}']);

    for i = 1:3
        X = output.x(indices(i), :);
        currentCase = cases{i};
        currentIdx = indices(i); 

        if strcmp(controllers{k}, 'fuzzy')
            % Fuzzy Config
            CONST = fncInit();
            torques = CONST.Satellite.MaxTorques;
            CONST.Control.Config = 'fuzzy';
            fisX = CONST.Control.Fuzzy.fis.fisX;
            fisY = CONST.Control.Fuzzy.fis.fisY;
            fisZ = CONST.Control.Fuzzy.fis.fisZ;
            fis = [fisX, fisY, fisZ];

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

            fileName = "outputs/fis/Ax" + axis + "_" + points(i) + "_idx" + currentIdx + ".fis";
            writeFIS(fis_op, fileName);

        elseif strcmp(controllers{k}, 'pid')
            % PID Config
            CONST = fncInit();
            torques = CONST.Satellite.MaxTorques;
            CONST.Control.Config = 'pid';
            CONST.Control.PID.values.Kp_rot(axis) = X(1);
            CONST.Control.PID.values.Ki_rot(axis) = X(2);
            CONST.Control.PID.values.Kd_rot(axis) = X(3);
            PID.Kp_rot   = X(1);
            PID.Ki_rot   = X(2);
            PID.Kd_rot   = X(3);
            fileName = "outputs/pid/Ax" + axis + "_" + points(i) + "_idx" + currentIdx;
            save(fileName,"PID");

        elseif strcmp(controllers{k}, 'hinf')
            % H_inf Config
            CONST = fncInit();
            torques = CONST.Satellite.MaxTorques;
            CONST.Control.Config = 'hinf';
            I_values = diag(CONST.Satellite.Inertia); 
            Tmax_values = CONST.Satellite.MaxTorques; 
            K_temp = Kcalc_Hinf(X(1), X(2), X(3), X(4), X(5), X(6), I_values, Tmax_values, axis);
            CONST.Control.Hinf.K{axis} = K_temp;

            Hinf.weight_we      = X(1);
            Hinf.weight_wcmd    = X(2);
            Hinf.eps            = X(3);
            Hinf.delta          = X(4);
            Hinf.chi            = X(5);
            Hinf.K_cmd          = X(6);
            fileName = "outputs/hinf/Ax" + axis + "_" + points(i) + "_idx" + currentIdx;
            save(fileName,"Hinf")
        else
            return; 
        end

        % Simulation
        CONST = runSimulation(CONST, axis, rt, t0, t1, t2);

        c_p = CONST.CurrentState.c_p;
        t = CONST.Time.Total;
        q_error = CONST.CurrentState.q_err;
        errorSignal = abs(q_error(:, axis+1));
        costSignal = abs(c_p(1:end, axis)) / torques(axis);

        plot(subplotError, t, errorSignal, simbol{k}, 'Color', colorsP{1,i}, 'DisplayName', points{i});
        hold(subplotError, 'on');
        plot(subplotCost, t, costSignal, simbol{k}, 'Color', colorsP{1,i}, 'DisplayName', points{i});
        hold(subplotCost, 'on');

        compareProblem.([controllers{k} id]).(currentCase).errorSignal = errorSignal;
        compareProblem.([controllers{k} id]).(currentCase).costSignal = costSignal;
    end
end

title(subplotError, ['Error Signal Idx: Axis ', num2str(axis)]);
xlabel(subplotError, 'Time [s]');
ylabel(subplotError, '|Error|');
legend(subplotError, 'show');

title(subplotCost, ['Cost Signal Idx: Axis ', num2str(axis)]);
xlabel(subplotCost, 'Time [s]');
ylabel(subplotCost, 'Torque / MaxTorque');
legend(subplotCost, 'show');

%% Outputs
% Guardado original (en carpeta figs/)
saveas(figPareto, figParetoFile, 'fig');
saveas(figError, [figPathFile, '_ErrorIdx'], 'fig');
saveas(figCost, [figPathFile, '_CostIdx'], 'fig');

saveas(figPareto, figParetoFile, 'png');
saveas(figError, [figPathFile, '_ErrorIdx'], 'png');
saveas(figCost, [figPathFile, '_CostIdx'], 'png');

% Guardado ADICIONAL en el directorio de DATOS (Mismo directorio que .mat)
% Esto asegura que tengas los PNG junto con el archivo compareProblem.mat
saveas(figPareto, [dataPathFile '_ParetoIdx.png']);
saveas(figError, [dataPathFile '_ErrorIdx.png']);
saveas(figCost, [dataPathFile '_CostIdx.png']);

save(dataPathFile, 'compareProblem');
end