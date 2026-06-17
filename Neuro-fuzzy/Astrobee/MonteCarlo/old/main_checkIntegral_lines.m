% Script to plot Statistical Time Evolution (Mean +/- 1 Standard Deviation)
% Overcomes the "Outlier Shadow Effect" of 5000-line spaghetti plots
clc; clear; close all;

% =========================================================================
% 1. ARCHIVOS RAW DE MONTE CARLO Y VARIABLES
% =========================================================================
% vers = '3Axis50deg_5ksims_60s_Central_Comb'; 
% file_PID   = ['outputs/data/PIDResults_' vers '.mat']; 
% file_Fuzzy = ['outputs/data/FuzzyResults_' vers '.mat'];
file_PID   = 'outputs/data/PIDResults_3Axis50Angle_Comb01B.mat'; 
file_Fuzzy = 'outputs/data/FuzzyResults_3Axis50Angle_Comb01B.mat';

time = unique([0:0.01:5 5:0.01:60]); 
idx_eval = time >= 5;
t_eval = time(idx_eval); % Evaluamos solo desde los 5s para el zoom

fprintf('Cargando datos RAW...\n');
dataPID = load(file_PID); res_PID = dataPID.pidResults; 
dataFuzzy = load(file_Fuzzy); res_Fuzzy = dataFuzzy.fuzzyResults; 

numSims = length(res_PID);
numPoints = length(t_eval);

% Matrices para almacenar todos los perfiles temporales
errMat_PID = zeros(numSims, numPoints);
errMat_Fuzzy = zeros(numSims, numPoints);

fprintf('Extrayendo señales temporales...\n');
for i = 1:numSims
    errMat_PID(i,:) = res_PID(i).errorSignal(idx_eval);
    errMat_Fuzzy(i,:) = res_Fuzzy(i).errorSignal(idx_eval);
end

% =========================================================================
% 2. CÁLCULOS ESTADÍSTICOS (MEDIA Y DESVIACIÓN ESTÁNDAR)
% =========================================================================
% Media en cada instante de tiempo
mean_PID = mean(errMat_PID, 1);
mean_Fuzzy = mean(errMat_Fuzzy, 1);

% Desviación estándar en cada instante de tiempo (1 sigma = 68% de los casos)
std_PID = std(errMat_PID, 0, 1);
std_Fuzzy = std(errMat_Fuzzy, 0, 1);

%% =========================================================================
% 3. GRÁFICA ESTADÍSTICA (BANDS PLOT)
% =========================================================================
figure('Name', 'Statistical Time Evolution', 'Color', 'w', 'Position', [100, 100, 900, 500]);
hold on; grid on; box on;

% --- Sombras (Área de dispersión +/- 1 Sigma) ---
% Rellenar PID (Azul claro)
curve1_P = mean_PID + std_PID;
curve2_P = max(0, mean_PID - std_PID); % El error no puede ser negativo
fill([t_eval, fliplr(t_eval)], [curve1_P, fliplr(curve2_P)], [0.2 0.4 0.8], 'FaceAlpha', 0.2, 'EdgeColor', 'none', 'HandleVisibility', 'off');

% Rellenar Fuzzy (Rojo claro)
curve1_F = mean_Fuzzy + std_Fuzzy;
curve2_F = max(0, mean_Fuzzy - std_Fuzzy);
fill([t_eval, fliplr(t_eval)], [curve1_F, fliplr(curve2_F)], [0.8 0.2 0.2], 'FaceAlpha', 0.2, 'EdgeColor', 'none', 'HandleVisibility', 'off');

% --- Líneas de Media (Gruesas) ---
plot(t_eval, mean_PID, 'b', 'LineWidth', 2.5, 'DisplayName', 'PIDComb Mean');
plot(t_eval, mean_Fuzzy, 'r', 'LineWidth', 2.5, 'DisplayName', 'FuzzyComb01 Mean');

% Detalles de la gráfica
xlabel('Time (s)', 'FontSize', 12);
ylabel('Global Attitude Error (rad)', 'FontSize', 12);
title('Statistical Time Evolution: True Mean and \pm1\sigma Dispersion', 'FontSize', 14);
legend('Location', 'northeast', 'FontSize', 12);
set(gca, 'FontSize', 11);

% Opcional: Eje Y en logarítmico para ver el estacionario brutalmente claro
% set(gca, 'YScale', 'log');