% Unificated Script: Statistical Time Evolution & Integral Analysis (IAE)
% Analyzes Monte Carlo results, generates bands, cumulative IAE, and segment IAE.
% Saves all figures automatically in .fig and .png formats.

clc; clear; close all;

% =========================================================================
% 0. MAIN CONFIGURATION (Inputs, Outputs, and Suffixes)
% =========================================================================
% RAW Files (Change according to the optimization being compared)
file_PID   = 'outputs/data/PIDResults_3Axis50Angle_Comb01B.mat'; 
file_Fuzzy = 'outputs/data/FuzzyResults_3Axis50Angle_Comb01B.mat';

% Controller names for the legends
name_PID   = 'PIDComb01B';
name_Fuzzy = 'FuzzyComb01B';

% Save directory and Suffix for file names
save_dir   = 'outputs/Integrals';
suffix     = 'Comb01B'; % <-- CHANGE THIS FOR EACH ANALYSIS

% =========================================================================
% 1. DATA LOADING AND TIME DEFINITION
% =========================================================================
% Create the directory if it does not exist
if ~exist(save_dir, 'dir')
    mkdir(save_dir);
    fprintf('Directory created: %s\n', save_dir);
end

fprintf('Loading RAW data for PID...\n');
dataPID = load(file_PID); res_PID = dataPID.pidResults; 

fprintf('Loading RAW data for Fuzzy...\n');
dataFuzzy = load(file_Fuzzy); res_Fuzzy = dataFuzzy.fuzzyResults; 

numSims = length(res_PID);

% EXTRACT EXACT TIME VECTOR FROM DATA TO PREVENT INTERPOLATION ERRORS
if isfield(res_PID, 'time')
    time_raw = res_PID(1).time; % Extract exact time vector used in simulation
else
    % Fallback if 'time' field was not saved (assumes fixed rk4 step)
    time_raw = linspace(0, 60, length(res_PID(1).errorSignal))';
end

% Define evaluation time (From 5 seconds onwards)
idx_eval = time_raw >= 5.0;
t_eval = time_raw(idx_eval);
numPoints = length(t_eval);

% =========================================================================
% 2. MATHEMATICAL AND STATISTICAL CALCULATIONS
% =========================================================================
fprintf('Processing matrices and statistics...\n');

% Matrices for temporal profiles and areas
errMat_PID   = zeros(numSims, numPoints);
errMat_Fuzzy = zeros(numSims, numPoints);

cumArea_PID   = zeros(numSims, numPoints);
cumArea_Fuzzy = zeros(numSims, numPoints);

% Definition of time segments for the bar chart
intervals = [5 10; 10 20; 20 30; 30 60];
numIntervals = size(intervals, 1);
barArea_PID   = zeros(numSims, numIntervals);
barArea_Fuzzy = zeros(numSims, numIntervals);
intervalLabels = cell(1, numIntervals);
for j = 1:numIntervals
    intervalLabels{j} = sprintf('%d-%ds', intervals(j,1), intervals(j,2));
end

for i = 1:numSims
    % Extract full signals
    eP_full = res_PID(i).errorSignal; 
    eF_full = res_Fuzzy(i).errorSignal;
    
    % Extract only the evaluation window (t >= 5s) without interpolating
    eP = eP_full(idx_eval);
    eF = eF_full(idx_eval);
    
    % Ensure column vector orientation for cumtrapz
    eP = eP(:);
    eF = eF(:);
    t_eval_col = t_eval(:);
    
    errMat_PID(i, :)   = eP';
    errMat_Fuzzy(i, :) = eF';
    
    % Cumulative Integral (Continuous IAE)
    cumArea_PID(i,:)   = cumtrapz(t_eval_col, eP)';
    cumArea_Fuzzy(i,:) = cumtrapz(t_eval_col, eF)';
    
    % Segmented Integral (IAE per segment)
    for j = 1:numIntervals
        idx_int = (t_eval_col >= intervals(j,1)) & (t_eval_col <= intervals(j,2));
        barArea_PID(i, j)   = trapz(t_eval_col(idx_int), eP(idx_int));
        barArea_Fuzzy(i, j) = trapz(t_eval_col(idx_int), eF(idx_int));
    end
end

% Global Statistics (Mean and Standard Deviation)
mean_PID   = mean(errMat_PID, 1);
std_PID    = std(errMat_PID, 0, 1);
mean_Fuzzy = mean(errMat_Fuzzy, 1);
std_Fuzzy  = std(errMat_Fuzzy, 0, 1);

meanCum_PID   = mean(cumArea_PID, 1);
meanCum_Fuzzy = mean(cumArea_Fuzzy, 1);

meanBar_PID   = mean(barArea_PID, 1);
meanBar_Fuzzy = mean(barArea_Fuzzy, 1);

% =========================================================================
% 3. FIGURE GENERATION
% =========================================================================
fprintf('Generating figures...\n');

% --- FIGURE 1: STATISTICAL TIME EVOLUTION ---
fig1 = figure('Name', 'Statistical Time Evolution', 'Color', 'w', 'Position', [100, 100, 900, 500]);
hold on; grid on; box on;

% PID Shadows (Light Blue)
curve1_P = mean_PID + std_PID;
curve2_P = max(0, mean_PID - std_PID); 
fill([t_eval', fliplr(t_eval')], [curve1_P, fliplr(curve2_P)], [0.2 0.4 0.8], 'FaceAlpha', 0.2, 'EdgeColor', 'none', 'HandleVisibility', 'off');

% Fuzzy Shadows (Light Red)
curve1_F = mean_Fuzzy + std_Fuzzy;
curve2_F = max(0, mean_Fuzzy - std_Fuzzy);
fill([t_eval', fliplr(t_eval')], [curve1_F, fliplr(curve2_F)], [0.8 0.2 0.2], 'FaceAlpha', 0.2, 'EdgeColor', 'none', 'HandleVisibility', 'off');

% Mean Lines
plot(t_eval, mean_PID, 'b', 'LineWidth', 2.5, 'DisplayName', ['Mean ', name_PID]);
plot(t_eval, mean_Fuzzy, 'r', 'LineWidth', 2.5, 'DisplayName', ['Mean ', name_Fuzzy]);

xlabel('Time (s)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Global Attitude Error (rad)', 'FontSize', 12, 'FontWeight', 'bold');
set(gca, 'FontSize', 12, 'LineWidth', 1, 'FontWeight', 'bold');
legend('show', 'Location', 'northeast', 'FontSize', 12, 'FontWeight', 'bold');

% --- FIGURE 2: CUMULATIVE AVERAGE ERROR (IAE) ---
fig2 = figure('Name', 'Cumulative Average Error', 'Color', 'w', 'Position', [150, 150, 700, 500]);
hold on; grid on; box on;

plot(t_eval, meanCum_PID, 'b', 'LineWidth', 3, 'DisplayName', name_PID);
plot(t_eval, meanCum_Fuzzy, 'r', 'LineWidth', 3, 'DisplayName', name_Fuzzy);

xlabel('Time (s)', 'FontSize', 12, 'FontWeight', 'bold'); 
ylabel('Cumulative IAE \int |e| dt (rad\cdots)', 'FontSize', 12, 'FontWeight', 'bold');
set(gca, 'FontSize', 12, 'LineWidth', 1, 'FontWeight', 'bold');
legend('show', 'Location', 'northwest', 'FontSize', 12, 'FontWeight', 'bold');

% --- FIGURE 3: ERROR PER SEGMENT (BAR CHART) ---
fig3 = figure('Name', 'Error per Segment', 'Color', 'w', 'Position', [200, 200, 700, 500]);
hold on; grid on; box on;

b_data = [meanBar_PID; meanBar_Fuzzy]'; 
b = bar(b_data, 'grouped');
b(1).FaceColor = [0.2 0.4 0.8]; % PID Blue
b(2).FaceColor = [0.8 0.2 0.2]; % Fuzzy Red

set(gca, 'XTickLabel', intervalLabels, 'FontSize', 12, 'LineWidth', 1, 'FontWeight', 'bold');
xlabel('Time Segment', 'FontSize', 12, 'FontWeight', 'bold'); 
ylabel('Mean IAE per Segment (rad\cdots)', 'FontSize', 12, 'FontWeight', 'bold');
legend(name_PID, name_Fuzzy, 'Location', 'northwest', 'FontSize', 12, 'FontWeight', 'bold');

% =========================================================================
% 4. AUTOMATIC FIGURE SAVING
% =========================================================================
fprintf('Saving figures to %s...\n', save_dir);

% Define base names
name_f1 = fullfile(save_dir, ['Statistical_Evolution', suffix]);
name_f2 = fullfile(save_dir, ['Cumulative_IAE', suffix]);
name_f3 = fullfile(save_dir, ['Segment_IAE', suffix]);

% Save Figure 1
savefig(fig1, [name_f1, '.fig']);
exportgraphics(fig1, [name_f1, '.png'], 'Resolution', 300); % High resolution for papers

% Save Figure 2
savefig(fig2, [name_f2, '.fig']);
exportgraphics(fig2, [name_f2, '.png'], 'Resolution', 300);

% Save Figure 3
savefig(fig3, [name_f3, '.fig']);
exportgraphics(fig3, [name_f3, '.png'], 'Resolution', 300);

fprintf('Process completed successfully!\n');