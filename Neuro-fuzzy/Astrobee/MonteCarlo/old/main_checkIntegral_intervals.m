% Script to analyze error in short time segments and plot Cumulative Error
clc; clear; %close all;

% =========================================================================
% 1. ARCHIVOS RAW DE MONTE CARLO Y VARIABLES GENERALES
% =========================================================================
% vers = '3Axis50deg_5ksims_60s_Central_Comb'; 
% file_PID   = ['outputs/data/PIDResults_' vers '.mat']; 
% file_Fuzzy = ['outputs/data/FuzzyResults_' vers '.mat'];
file_PID   = 'outputs/data/PIDResults_3Axis50Angle_Comb01B.mat'; 
file_Fuzzy = 'outputs/data/FuzzyResults_3Axis50Angle_Comb01B.mat';

time = unique([0:0.01:5 5:0.01:60]); 
idx_eval = time >= 5;
t_eval = time(idx_eval); % Tiempo solo desde los 5 segundos

fprintf('Cargando datos RAW del PID...\n');
dataPID = load(file_PID); res_PID = dataPID.pidResults; 

fprintf('Cargando datos RAW del FuzzyComb...\n');
dataFuzzy = load(file_Fuzzy); res_Fuzzy = dataFuzzy.fuzzyResults; 

numSims = length(res_PID);

% =========================================================================
% 2. MATRICES PARA EL CÁLCULO
% =========================================================================
% Arrays para guardar la curva continua de área de cada simulación
cumArea_PID   = zeros(numSims, length(t_eval));
cumArea_Fuzzy = zeros(numSims, length(t_eval));

% Definimos los límites de los tramos cortos (Buckets)
buckets = [5, 10, 15, 20, 30, 60];
numBuckets = length(buckets) - 1;

bar_PID   = zeros(numSims, numBuckets);
bar_Fuzzy = zeros(numSims, numBuckets);

% =========================================================================
% 3. CÁLCULO DE INTEGRALES CONTINUAS Y POR TRAMOS
% =========================================================================
fprintf('Calculando áreas acumuladas y por tramos cortos...\n');
for i = 1:numSims
    % Señales de error
    e_P = res_PID(i).errorSignal(idx_eval);
    e_F = res_Fuzzy(i).errorSignal(idx_eval);
    
    % Área acumulada continua (cumtrapz)
    cumArea_PID(i, :)   = cumtrapz(t_eval, e_P);
    cumArea_Fuzzy(i, :) = cumtrapz(t_eval, e_F);
    
    % Integrales en tramos cortos
    for b = 1:numBuckets
        % Extraer índices correspondientes a este tramo
        idx_b = t_eval >= buckets(b) & t_eval <= buckets(b+1);
        t_b = t_eval(idx_b);
        
        bar_PID(i, b)   = trapz(t_b, e_P(idx_b));
        bar_Fuzzy(i, b) = trapz(t_b, e_F(idx_b));
    end
end

% Extraer medias globales
meanCum_PID   = mean(cumArea_PID, 1);
meanCum_Fuzzy = mean(cumArea_Fuzzy, 1);

meanBar_PID   = mean(bar_PID, 1);
meanBar_Fuzzy = mean(bar_Fuzzy, 1);

%% =========================================================================
% 4. GRÁFICA 1: LA INTEGRAL ACUMULADA (LA PRUEBA REINA PARA EL TRIBUNAL)
% =========================================================================
figure('Name', 'Cumulative Average Error', 'Color', 'w', 'Position', [100, 100, 700, 500]);
plot(t_eval, meanCum_PID, 'b', 'LineWidth', 3); hold on;
plot(t_eval, meanCum_Fuzzy, 'r', 'LineWidth', 3);
grid on;
xlabel('Time (s)', 'FontSize', 12); 
ylabel('Cumulative Area \int |e| dt', 'FontSize', 12);
title('Averaged Cumulative Tracking Error (5000 Simulations)', 'FontSize', 14);
legend('PIDComb', 'FuzzyComb01', 'Location', 'northwest', 'FontSize', 11);

% =========================================================================
% 5. GRÁFICA 2: BARRAS POR TRAMOS CORTOS
% =========================================================================
figure('Name', 'Error per Segment', 'Color', 'w', 'Position', [850, 100, 700, 500]);
% Agrupamos datos: las filas son los tramos, las columnas (PID, Fuzzy)
b_data = [meanBar_PID; meanBar_Fuzzy]'; 
b = bar(b_data, 'grouped');
b(1).FaceColor = [0.2 0.4 0.8]; % Azul PID
b(2).FaceColor = [0.8 0.2 0.2]; % Rojo Fuzzy

% Nombres de los tramos en el eje X
xticklabels({'5-10s', '10-15s', '15-20s', '20-30s', '30-60s'});
ylabel('Mean Area of Absolute Error (\int |e| dt)', 'FontSize', 12);
title('Tracking Error Distribution in Short Time Segments', 'FontSize', 14);
legend('PIDComb', 'FuzzyComb01', 'FontSize', 11);
grid on;