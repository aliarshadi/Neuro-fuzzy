% Comparación de regresiones Monte Carlo para controladores de satélite
% Este script carga los archivos .mat de resultados de diferentes controladores,
% calcula líneas de regresión lineal para cada nube de puntos (parámetros vs. cost/error),
% y genera una figura con 12 subplots comparando las 4 regresiones (2 Fuzzy, PD, PID)
% en cada subplot.

clc; clear; %close all;
addpath(genpath('fnc'));

files = {
    %'outputs/FuzzyResultsNoB.mat', 'fuzzyResults', 'FuzzyNoB';
      'outputs/FuzzyResults_Cental_idx39_[20,0,0].mat', 'fuzzyResults', 'Fuzzy';
        'outputs/PIDResults_CentalM2_[20,0,0].mat', 'pidResults', 'PID';
       'outputs/HinfResults_CentalM5_[20,0,0].mat', 'hinfResults', 'Hinf'
    };
controllers = {'Fuzzy', 'PID', 'Hinf'};
colors = {'r-', 'b-', 'g-'}; % Colores para cada controlador
r_T0 = 20;
r_T = [r_T0, 0, 0];
r_T_str = sprintf('[%.0f,%.0f,%.0f]', r_T(1), r_T(2), r_T(3));
range = 'M4_p100';

% Cargar datos de cada controlador
resultsData = struct();
for k = 1:size(files, 1)
    fileName = files{k, 1};
    varName = files{k, 2};
    ctrlName = files{k, 3};
    if exist(fileName, 'file')
        tempData = load(fileName, varName);
        resultsData.(ctrlName) = tempData.(varName);
    else
        error(['Archivo no encontrado: ' fileName]);
    end
end

% Parámetros y outputs
params = {'Ixx', 'Iyy', 'Izz', 'TmaxX', 'TmaxY', 'TmaxZ'};
outputs = {'cost', 'error'};

% Calcular fits para todos los controladores y combinaciones
lineFits = struct();
for i = 1:length(controllers)
    ctrlName = controllers{i};
    res = resultsData.(ctrlName);
    lineFits.(ctrlName) = struct();
    for pIdx = 1:length(params)
        param = params{pIdx};
        xData = [res.(param)];
        for oIdx = 1:length(outputs)
            out = outputs{oIdx};
            yData = [res.(out)];

            [y_fit, delta_75, delta_95] = fit_lines(xData, yData);
            lineFits.(ctrlName).(param).(out) = struct(...
                'xval', xData, ...
                'mean', y_fit, ...
                'p75', delta_75, ...
                'p95', delta_95 ...
                );
        end
    end
end

% Generar figura de comparación (2 filas x 6 columnas = 12 subplots, similar a montecarlo_compare)
figure('Name', 'Monte Carlo Controllers Comparison');
sgtitle(['Controllers Comparison: Parameters vs. Cost/Error for ' r_T_str 'º']);

subplotIdx = 1;
for oIdx = 1:length(outputs)
    out = outputs{oIdx};
    yLabel = [upper(out(1)) out(2:end)]; % e.g., 'Cost', 'Error'
    for pIdx = 1:length(params)
        param = params{pIdx};
        subplot(2, 6, subplotIdx);
        hold on; grid on;
        xlabel(param);
        ylabel(yLabel);

        legendEntries = {};
        for i = 1:length(controllers)
            ctrlName = controllers{i};
            fitData = lineFits.(ctrlName).(param).(out);
            [x_plot, idx] = sort(fitData.xval);
            y_plot = fitData.mean(idx);
            plot(x_plot, y_plot, colors{i}, 'LineWidth', 1.5);
            legendEntries{end+1} = ctrlName;

        end

        % Leyenda solo en el primer subplot
        if subplotIdx == 1
            legend(legendEntries, 'Location', 'best', 'FontSize', 10);
        end

        subplotIdx = subplotIdx + 1;
    end
end

%% Guardar figura y fits (similar a los archivos)
filename = ['outputs/ControllersCompare/MC_comparison_controllers' r_T_str range];
savefig([filename '.fig']);
saveas(gcf, [filename '.png']);
save([filename '.mat'], 'lineFits');
