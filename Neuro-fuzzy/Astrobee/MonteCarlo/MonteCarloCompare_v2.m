% Monte Carlo Averaged Results Comparison for Satellite Controllers
% This script loads the .mat files of averaged results (red points) from different controllers,
% and generates a figure with 12 subplots comparing the averaged points (moving averages)
% for each parameter vs. cost/error across controllers (Fuzzy, PID, Hinf).
clc; clear; close all;
addpath(genpath('fnc'));

% 1. DEFINICIÓN DE ARCHIVOS
range = 'MinCost';
vers = ['5ksims_30s_' range];
% range = 'CentalT';
% vers = [range '_5ksims'];

name = '02';

r_T0 = 20;
r_T = [r_T0, 0, 0];
r_T_str = sprintf('[%.0f,%.0f,%.0f]', r_T(1), r_T(2), r_T(3));

files = {
    ['outputs/data/Averaged_PIDResults_' vers '_' r_T_str '_FIXED_RECALC_NOM.mat'], 'averagedResults', 'PID';
    ['outputs/data/Averaged_FuzzyResults_' vers '_' r_T_str '_FIXED_RECALC_NOM.mat'],   'averagedResults', 'Fuzzy';
    ['outputs/data/Averaged_HinfResults_' vers '_' r_T_str '_FIXED_RECALC_NOM.mat'], 'averagedResults', 'Hinf'; 
    % ['outputs/AveragedFuzzy_' vers '_CentralM_v2090.mat'],  'averagedResults', 'FuzzyHybrid';
    };

% files = {
%     ['outputs/AveragedPIDResults_PIDResults_Cental_5ksims_[20,0,0]_RecomputedCost.mat'], 'averagedResults', 'PID';
%     ['outputs/AveragedFuzzyResults_FuzzyResults_Cental_5ksims_[20,0,0]_RecomputedCost.mat'],   'averagedResults', 'Fuzzy';
%     ['outputs/AveragedHinfResults_HinfResults_Cental_5ksims_[20,0,0]_RecomputedCost.mat'], 'averagedResults', 'Hinf'; 
%     ['outputs/AveragedFuzzy_' vers '_CentralM_v2090.mat'],  'averagedResults', 'FuzzyHybrid';
%     };

controllers = files(:, 3); % Extrae nombres automáticamente de la lista anterior

% Load averaged data for each controller
averagedData = struct();
for k = 1:size(files, 1)
    fileName = files{k, 1};
    varName = files{k, 2};
    ctrlName = files{k, 3};
    tempData = load(fileName, varName);
    averagedData.(ctrlName) = tempData.(varName);

end
% Parameters and outputs (adapted for averaged fields)
params = {'Ixx', 'Iyy', 'Izz', 'TmaxX', 'TmaxY', 'TmaxZ'};
outputs = {'_meanCost', '_meanError'}; % Suffixes for averaged fields
% Generate comparison figure (2 rows x 6 columns = 12 subplots)
figure('Name', 'Monte Carlo Averaged Controllers Comparison');
sgtitle(['Controllers Averaged Comparison: Parameters vs. Cost/Error for ' r_T_str 'º version: ' range]);
% Fix layout for consistent viewing on reopen (wide for 2x6 grid)
set(gcf, 'Position', [100, 100, 1400, 700]);  % [left, bottom, width, height] - Adjust as needed
subplotIdx = 1;
for oIdx = 1:length(outputs)
    out_suffix = outputs{oIdx};
    yLabel = out_suffix(2:end);
    for pIdx = 1:length(params)
        param = params{pIdx};
        subplot(2, 6, subplotIdx);
        hold on; grid on;
        xlabel(param);
        ylabel(yLabel);
        legendEntries = {};
        for i = 1:length(controllers)
            ctrlName = controllers{i};
            avgData = averagedData.(ctrlName);
            % Load red points: matrix [param_mean, metric_mean]
            red_data = avgData.([param out_suffix]);
            scatter(red_data(:,1), red_data(:,2), 10, 'filled', 'LineWidth', 1.5);
            legendEntries{end+1} = ctrlName;

        end
        % Legend only in the first subplot
        if subplotIdx == 1
            legend(legendEntries, 'Location', 'best', 'FontSize', 10);
        end
        subplotIdx = subplotIdx + 1;
    end
end

%% Save figure and data (similar to original)
filename = ['outputs/ControllersCompare/MC_averaged_comparison_controllers' r_T_str range name];
savefig([filename '.fig']);
saveas(gcf, [filename '.png']);
save([filename '.mat'], 'averagedData');