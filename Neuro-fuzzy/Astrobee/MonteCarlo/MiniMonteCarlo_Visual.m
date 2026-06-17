% Mini Monte Carlo - Extended Metrics Comparison
% Compara Scores (Normalizados) vs Integrales Brutas (Raw)
% Language: English for plots/text.

clc; clear all; close all;

addpath(genpath('../simulator'));
addpath(genpath('fnc'));

% -------------------------- CONFIGURATION --------------------------
numSims      = 15;               
t0 = 0; t1 = 5; t2 = 60;         

% Uncertainty Ranges
inertiaRange = [0.5, 1.5];       
torqueRange  = [0.5, 1.1];       
angleRange   = [-50, 50];        

% Nominal Astrobee Parameters
Ixx0 = 0.1534; Iyy0 = 0.1427; Izz0 = 0.1623;
Tmax0 = [0.089, 0.040, 0.048];

% Storage structure
template = struct('time',{}, 'errorSig',{}, 'costSig',{}, ...
                  'valScoreErr',[], 'valScoreCost',[], ...
                  'valRawErr',[], 'valRawCost',[]);
dataPID   = repmat(template, numSims, 1);
dataFuzzy = repmat(template, numSims, 1);

%% -------------------------- HEADER --------------------------
fprintf('Starting Extended Monte Carlo (%d simulations)...\n', numSims);
fprintf('\nLEYENDA:\n');
fprintf('  Score: Métrica normalizada (rateFcnMC)\n');
fprintf('  Raw:   Integral directa del área bajo la curva (trapz)\n\n');

% Encabezado de la tabla (Ancho ajustado)
fprintf('%-3s | %-12s | %-12s || %-12s | %-12s\n', ...
        'Sim', 'PID Err(Scr)', 'Fuz Err(Scr)', 'PID Err(Raw)', 'Fuz Err(Raw)');
fprintf('%-3s | %-12s | %-12s || %-12s | %-12s\n', ...
        '...', 'PID Cost(Scr)', 'Fuz Cost(Scr)', 'PID Cost(Raw)', 'Fuz Cost(Raw)');
fprintf('%s\n', repmat('-', 1, 85));

%% -------------------------- SIMULATION LOOP --------------------------
for sim = 1:numSims
    
    % --- 1. Common Random Parameters (Fixed Seed) ---
    rng(sim, 'twister'); 
    scaleI = inertiaRange(1) + rand()*(inertiaRange(2)-inertiaRange(1));
    scaleT = torqueRange(1) + rand()*(torqueRange(2)-torqueRange(1));
    r_T_deg = [-50, -50, -50] + rand(1,3)*100; % [Yaw, Pitch, Roll]
    
    % Prepare Simulation Structs
    CONST_common = fncInit();
    CONST_common.Satellite.Inertia = diag([scaleI*Ixx0, scaleI*Iyy0, scaleI*Izz0]);
    CONST_common.Satellite.MaxTorques = scaleT * Tmax0;
    CONST_common.State.r_T = deg2rad(r_T_deg);
    CONST_common.State.q_T = eul2quat(deg2rad([r_T_deg(3), r_T_deg(2), r_T_deg(1)]), 'ZYX');

    % ================= RUN PID =================
    CONST = CONST_common;
    CONST.Control.Config = 'pid';
    CONST = runSimulationMC(CONST, r_T_deg, t0, t1, t2);
    
    % Process Signals
    q_e = CONST.CurrentState.q_err;
    c_p = CONST.CurrentState.c_p;
    time = CONST.Time.Total;
    
    % 1. Señales Escalares
    errSig = zeros(size(q_e,1),1);
    for k=1:size(q_e,1), errSig(k) = 2*atan2(norm(q_e(k,2:4)), abs(q_e(k,1))); end
    costSig = sqrt(sum(c_p.^2, 2));
    
    % 2. Métrica SCORE (La original)
    Score = zeros(3,2);
    for ax=1:3, Score(ax,:) = rateFcnMC_Astrobee(CONST, ax); end
    scoreErr = sqrt(sum(Score(:,1).^2));
    scoreCost = sqrt(sum(Score(:,2).^2));
    
    % 3. Métrica RAW INTEGRAL (La nueva)
    rawErr  = trapz(time, errSig);
    rawCost = trapz(time, costSig);
    
    % Store
    dataPID(sim).time = time;
    dataPID(sim).errorSig = errSig;
    dataPID(sim).costSig = costSig;
    dataPID(sim).valScoreErr = scoreErr;
    dataPID(sim).valScoreCost = scoreCost;
    dataPID(sim).valRawErr = rawErr;
    dataPID(sim).valRawCost = rawCost;

    % ================= RUN FUZZY =================
    CONST = CONST_common;
    CONST.Control.Config = 'fuzzy';
    CONST = runSimulationMC(CONST, r_T_deg, t0, t1, t2);
    
    % Process Signals
    q_e = CONST.CurrentState.q_err;
    c_p = CONST.CurrentState.c_p;
    time = CONST.Time.Total;
    
    errSig = zeros(size(q_e,1),1);
    for k=1:size(q_e,1), errSig(k) = 2*atan2(norm(q_e(k,2:4)), abs(q_e(k,1))); end
    costSig = sqrt(sum(c_p.^2, 2));
    
    Score = zeros(3,2);
    for ax=1:3, Score(ax,:) = rateFcnMC_Astrobee(CONST, ax); end
    scoreErr = sqrt(sum(Score(:,1).^2));
    scoreCost = sqrt(sum(Score(:,2).^2));
    
    rawErr  = trapz(time, errSig);
    rawCost = trapz(time, costSig);
    
    dataFuzzy(sim).time = time;
    dataFuzzy(sim).errorSig = errSig;
    dataFuzzy(sim).costSig = costSig;
    dataFuzzy(sim).valScoreErr = scoreErr;
    dataFuzzy(sim).valScoreCost = scoreCost;
    dataFuzzy(sim).valRawErr = rawErr;
    dataFuzzy(sim).valRawCost = rawCost;
    
    % ================= PRINT TABLE ROW =================
    % Imprimimos en dos líneas por simulación para legibilidad
    % Linea 1: ERRORES (Score vs Raw)
    fprintf('%02d  | %-12.4f | %-12.4f || %-12.4f | %-12.4f\n', ...
            sim, dataPID(sim).valScoreErr, dataFuzzy(sim).valScoreErr, ...
            dataPID(sim).valRawErr, dataFuzzy(sim).valRawErr);
    % Linea 2: COSTES (Score vs Raw) - Indentada
    fprintf('    | \x1b[32m%-12.4f\x1b[0m | \x1b[32m%-12.4f\x1b[0m || \x1b[32m%-12.4f\x1b[0m | \x1b[32m%-12.4f\x1b[0m\n', ...
            dataPID(sim).valScoreCost, dataFuzzy(sim).valScoreCost, ...
            dataPID(sim).valRawCost, dataFuzzy(sim).valRawCost);
    fprintf('%s\n', repmat('-', 1, 85));
end

%% -------------------------- PLOTTING --------------------------
colPID   = [0 0.4470 0.7410]; 
colFuzzy = [0.8500 0.3250 0.0980]; 

fig = figure('Name', 'Extended Comparison', 'Position', [100, 100, 1000, 800]);
sgtitle(['Visual Comparison: PID (Blue) vs Fuzzy (Red) - ' num2str(numSims) ' Runs'], 'FontSize', 12);

% --- SUBPLOT 1: ATTITUDE ERROR ---
ax1 = subplot(2,1,1); hold on; grid on; box on;
title('Attitude Error Evolution', 'FontSize', 10);
ylabel('Error (rad)'); xlabel('Time (s)');
xlim([0 60]); 

for i = 1:numSims
    plot(dataPID(i).time, dataPID(i).errorSig, 'Color', [colPID 0.4], 'LineWidth', 1);
    plot(dataFuzzy(i).time, dataFuzzy(i).errorSig, 'Color', [colFuzzy 0.4], 'LineWidth', 1);
end

% Stats Box - ERROR
meanScorePID = mean([dataPID.valScoreErr]);
meanScoreFuz = mean([dataFuzzy.valScoreErr]);
meanRawPID   = mean([dataPID.valRawErr]);
meanRawFuz   = mean([dataFuzzy.valRawErr]);

strError = { ...
    ['\bf Mean Error Metrics \rm'], ...
    ['\color[rgb]{0, 0.447, 0.741}PID:   Score=' num2str(meanScorePID,'%.3f') ' | Raw=' num2str(meanRawPID,'%.3f')], ...
    ['\color[rgb]{0.85, 0.325, 0.098}Fuz:   Score=' num2str(meanScoreFuz,'%.3f') ' | Raw=' num2str(meanRawFuz,'%.3f')] ...
};
text(0.65, 0.75, strError, 'Units', 'normalized', 'FontSize', 9, ...
    'BackgroundColor', 'white', 'EdgeColor', 'black', 'Margin', 5);

% --- SUBPLOT 2: CONTROL EFFORT ---
ax2 = subplot(2,1,2); hold on; grid on; box on;
title('Control Effort (Torque Norm)', 'FontSize', 10);
ylabel('Torque (Nm)'); xlabel('Time (s)');
xlim([0 60]); 

for i = 1:numSims
    plot(dataPID(i).time, dataPID(i).costSig, 'Color', [colPID 0.4], 'LineWidth', 1);
    plot(dataFuzzy(i).time, dataFuzzy(i).costSig, 'Color', [colFuzzy 0.4], 'LineWidth', 1);
end

% Stats Box - COST
meanCostScorePID = mean([dataPID.valScoreCost]);
meanCostScoreFuz = mean([dataFuzzy.valScoreCost]);
meanCostRawPID   = mean([dataPID.valRawCost]);
meanCostRawFuz   = mean([dataFuzzy.valRawCost]);

strCost = { ...
    ['\bf Mean Cost Metrics \rm'], ...
    ['\color[rgb]{0, 0.447, 0.741}PID:   Score=' num2str(meanCostScorePID,'%.3f') ' | Raw=' num2str(meanCostRawPID,'%.3f')], ...
    ['\color[rgb]{0.85, 0.325, 0.098}Fuz:   Score=' num2str(meanCostScoreFuz,'%.3f') ' | Raw=' num2str(meanCostRawFuz,'%.3f')] ...
};
text(0.65, 0.75, strCost, 'Units', 'normalized', 'FontSize', 9, ...
    'BackgroundColor', 'white', 'EdgeColor', 'black', 'Margin', 5);

% Invisible legend
L1 = plot(nan, nan, 'Color', colPID, 'LineWidth', 2);
L2 = plot(nan, nan, 'Color', colFuzzy, 'LineWidth', 2);
legend([L1, L2], {'PID', 'Fuzzy'}, 'Location', 'northeast');

%% -------------------------- FINAL SUMMARY --------------------------
fprintf('\n====================================================================================\n');
fprintf('FINAL AVERAGED COMPARISON (Mean of %d runs)\n', numSims);
fprintf('====================================================================================\n');
fprintf('%-10s | %-12s | %-12s || %-12s | %-12s\n', ...
        'Metric', 'PID (Score)', 'Fuzzy (Score)', 'PID (Raw)', 'Fuzzy (Raw)');
fprintf('------------------------------------------------------------------------------------\n');
fprintf('%-10s | %-12.4f | %-12.4f || %-12.4f | %-12.4f\n', ...
        'ERROR', meanScorePID, meanScoreFuz, meanRawPID, meanRawFuz);
fprintf('%-10s | %-12.4f | %-12.4f || %-12.4f | %-12.4f\n', ...
        'COST', meanCostScorePID, meanCostScoreFuz, meanCostRawPID, meanCostRawFuz);
fprintf('------------------------------------------------------------------------------------\n');