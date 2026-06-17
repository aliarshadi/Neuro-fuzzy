% Script to recalculate error splitting into Transient and Steady-State
% and plot the movmean comparisons + Bar Chart justification
clc; clear; close all;

% =========================================================================
% 1. ARCHIVOS RAW DE MONTE CARLO
% =========================================================================
% vers = '3Axis50deg_5ksims_60s_Central_Comb'; 
% file_PID   = ['outputs/data/PIDResults_' vers '.mat']; 
% file_Fuzzy = ['outputs/data/FuzzyResults_' vers '.mat'];
file_PID   = 'outputs/data/PIDResults_3AxisAngle_5ksims_60s.mat'; 
file_Fuzzy = 'outputs/data/FuzzyResults_3AxisAngle_5ksims_60s_CentralM_v2090.mat';
time = unique([0:0.01:5 5:0.01:60]); % unique evita el 5 duplicado

fprintf('Cargando datos RAW del PID...\n');
dataPID = load(file_PID);
res_PID = dataPID.pidResults; 

fprintf('Cargando datos RAW del FuzzyComb...\n');
dataFuzzy = load(file_Fuzzy);
res_Fuzzy = dataFuzzy.fuzzyResults; 

numSims = length(res_PID);
window_size = round(0.2 * numSims);
params = {'Ixx', 'Iyy', 'Izz', 'TmaxX', 'TmaxY', 'TmaxZ', 'AngleRoll', 'AnglePitch', 'AngleYaw'};

% =========================================================================
% 2. RECALCULAR INTEGRALES (TOTAL, TRANSITORIO Y ESTACIONARIO)
% =========================================================================
fprintf('Recalculando integrales (Transitorio 5-20s, Estacionario 20-60s)...\n');
for i = 1:numSims
    % --- PID ---
    t_p = time(:);
    q_e_p = res_PID(i).errorSignal(:);
    
    idx_total   = t_p >= 5;
    idx_trans   = t_p >= 5 & t_p <= 15;
    idx_steady  = t_p > 15;
    
    res_PID(i).newError       = trapz(t_p(idx_total), q_e_p(idx_total));
    res_PID(i).transientError = trapz(t_p(idx_trans), q_e_p(idx_trans));
    res_PID(i).steadyError    = trapz(t_p(idx_steady), q_e_p(idx_steady));
    
    % --- FUZZY ---
    t_f = time(:);
    q_e_f = res_Fuzzy(i).errorSignal(:);
    
    res_Fuzzy(i).newError       = trapz(t_f(idx_total), q_e_f(idx_total));
    res_Fuzzy(i).transientError = trapz(t_f(idx_trans), q_e_f(idx_trans));
    res_Fuzzy(i).steadyError    = trapz(t_f(idx_steady), q_e_f(idx_steady));
end

meanTotal_P   = mean([res_PID.newError]);
meanTrans_P   = mean([res_PID.transientError]);
meanSteady_P  = mean([res_PID.steadyError]);

meanTotal_F   = mean([res_Fuzzy.newError]);
meanTrans_F   = mean([res_Fuzzy.transientError]);
meanSteady_F  = mean([res_Fuzzy.steadyError]);

fprintf('\n=== PID ORIGINAL ===\n');
fprintf('  Total (5-60s):        %.4f\n', meanTotal_P);
fprintf('  Transitorio (5-20s):  %.4f\n', meanTrans_P);
fprintf('  Estacionario (20-60s):%.4f\n', meanSteady_P);

fprintf('\n=== FUZZY COMB ===\n');
fprintf('  Total (5-60s):        %.4f\n', meanTotal_F);
fprintf('  Transitorio (5-20s):  %.4f\n', meanTrans_F);
fprintf('  Estacionario (20-60s):%.4f\n', meanSteady_F);

% =========================================================================
% 3. GRÁFICA DE BARRAS DE JUSTIFICACIÓN (IDEAL PARA PRESENTACIÓN)
% =========================================================================
figure('Name', 'Justificación del Error Estacionario', 'Color', 'w', 'Position', [100, 100, 800, 500]);
barData = [meanTrans_P, meanSteady_P; meanTrans_F, meanSteady_F];
b = bar(barData, 'stacked');
b(1).FaceColor = [0.2 0.6 0.8]; % Azul claro para Transitorio
b(2).FaceColor = [0.8 0.2 0.2]; % Rojo apagado para Estacionario
set(gca, 'xticklabel', {'PID Original', 'Fuzzy Comb'}, 'FontSize', 12);
ylabel('Integral of Absolute Error (\int |q_e| dt)');
title('Tracking Error Composition: Transient vs Steady-State');
legend('Transient Error (5s - 20s)', 'Steady-State Error (20s - 60s)', 'Location', 'northeast');
grid on;

% =========================================================================
% 4. CALCULAR MOVMEAN Y GRAFICAR COMPARATIVA POR PARÁMETROS (Como lo tenías)
% =========================================================================
figure('Name', 'Global Error Signal (MovMean)', 'Position', [50, 50, 1600, 800], 'Color', 'w');
sgtitle('Integral of Global Error Signal (movmean) vs Parameters: PID vs FuzzyComb', 'FontSize', 14, 'FontWeight', 'bold');
for k = 1:length(params)
    param = params{k};
    
    vals_p = [res_PID.(param)];
    err_p  = [res_PID.newError];
    [sval_p, sortIdx_p] = sort(vals_p);
    serr_p = err_p(sortIdx_p);
    me_p = movmean(serr_p, window_size);
    
    vals_f = [res_Fuzzy.(param)];
    err_f  = [res_Fuzzy.newError];
    [sval_f, sortIdx_f] = sort(vals_f);
    serr_f = err_f(sortIdx_f);
    me_f = movmean(serr_f, window_size);
    
    subplot(3, 3, k);
    plot(sval_p, me_p, 'b', 'LineWidth', 2.5, 'DisplayName', 'PID Original'); hold on;
    plot(sval_f, me_f, 'r', 'LineWidth', 2.5, 'DisplayName', 'FuzzyComb');
    title(param, 'Interpreter', 'none'); grid on; box on;
    
    if mod(k,3)==1, ylabel('Integral Error (\int|q_e|dt)'); end
    if k > 6, xlabel('Parameter Value'); end
    if k == 1, legend('Location', 'best'); end
end


%% Asumiendo que tienes un vector de tiempo 't' y las señales 'error_PID' y 'error_Fuzzy'
% Filtrar a partir del segundo 5
t = time;
idx = t >= 5;
t_eval = t(idx);
err_P_eval = abs(error_PID(idx));
err_F_eval = abs(error_Fuzzy(idx));

% Calcular la integral acumulada
area_acumulada_PID = cumtrapz(t_eval, err_P_eval);
area_acumulada_Fuzzy = cumtrapz(t_eval, err_F_eval);

figure('Color', 'w');
plot(t_eval, area_acumulada_PID, 'b', 'LineWidth', 2); hold on;
plot(t_eval, area_acumulada_Fuzzy, 'r', 'LineWidth', 2);
grid on;
title('Acumulación de Error (Cumulative IAE)');
xlabel('Tiempo (s)'); ylabel('\int |e(t)| dt (Área acumulada)');
legend('PID (Sigue sumando)', 'FuzzyComb (Se estabiliza a 0)');