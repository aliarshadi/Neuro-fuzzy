% Monte Carlo Robustness Analysis for Astrobee Attitude Controllers
% Now with fully random 3-axis maneuver angles (±50 deg)
clc; clear all; close all;

addpath(genpath('../simulator'));
addpath(genpath('fnc'));

% -------------------------- MAIN PARAMETERS --------------------------
numSims      = 5000;
window_size  = round(0.2 * numSims);
controllers  = {'fuzzy'};            % 'fuzzy' 'pid', 'hinf'
vers_original = 'FuzzyResults_Cental_5ksims_[20,0,0]';
vers_new = [vers_original '_RecomputedCost'];  % nuevo nombre

% Ruta donde guardaste los resultados originales
path_results = 'outputs/data/';
name = [controllers{1} 'Results'];
load([path_results vers_original '.mat'], name);
results = name;
titleCtrl = controllers{1};
time = (0:0.01:60.01)';
ctrlName = controllers{1};

params = {'Ixx','Iyy','Izz', ...
    'TmaxX','TmaxY','TmaxZ', ...
    'AngleRoll','AnglePitch','AngleYaw'};

%% -------------------------- MONTE CARLO LOOP --------------------------

for sim = 1:numSims

    c_p   = results(sim).torque;
    minTimeManeuver     = 5; % [s]
    totalCostRef      = minTimeManeuver;

    Score = zeros(3,1);
    for axis = 1:3

        costSignal  = abs(c_p(:,axis));
        maneuver_idx = time > 4.99;
        firstManeuverCost  = trapz(time(maneuver_idx), costSignal(maneuver_idx));
        totalCost  = firstManeuverCost/totalCostRef;
        Score(axis,:) = totalCost;
    end
    totalCost  = sqrt(sum(Score(:,1).^2));
    costSignal = sqrt(sum(c_p.^2, 2));

    % --- Store results
    switch ctrlName
        case 'fuzzy',  res = fuzzyResults;
        case 'pid',    res = pidResults;
        case 'hinf',   res = hinfResults;
    end

    res(sim).costSignal  = costSignal;
    res(sim).cost  = totalCost;

    switch ctrlName
        case 'fuzzy',  fuzzyResults = res;
        case 'pid',    pidResults   = res;
        case 'hinf',   hinfResults  = res;
    end


end


%% -------------------------- PLOTTING & SAVING --------------------------
for ctrl = controllers
    ctrlName = ctrl{1};
    switch ctrlName
        case 'fuzzy',  results = fuzzyResults;  titleCtrl = 'Fuzzy';
        case 'pid',    results = pidResults;    titleCtrl = 'PID';
        case 'hinf',   results = hinfResults;   titleCtrl = 'H∞';
    end

    averagedResults = struct();

    % ====== FIGURE 1: INERTIA PARAMETERS ======
    figure('Name',[titleCtrl ' - Inertia vs Metrics'],'Position',[50,50,1200,600]);
    sgtitle([titleCtrl ' Controller – Inertia Uncertainty']);
    for i = 1:3
        param = params{i};
        vals  = [results.(param)];
        cost  = [results.cost];
        err   = [results.error];

        [sval, idx] = sort(vals);
        scost = cost(idx);
        serr  = err(idx);

        mc = movmean(scost, window_size);
        me = movmean(serr,  window_size);

        averagedResults.([param '_meanCost'])  = [sval; mc]';
        averagedResults.([param '_meanError']) = [sval; me]';

        subplot(2,3,i);   scatter(vals,[results.cost],10,'b','filled'); hold on;
        scatter(sval,mc, 10, 'r', 'filled');
        ylabel('Cost'); title(param); grid on;

        subplot(2,3,i+3); scatter(vals,[results.error],10,'b','filled'); hold on;
        scatter(sval,me, 10, 'r', 'filled');
        ylabel('Error'); xlabel(param); grid on;
    end
    savefig(['outputs/' titleCtrl '_InertiaVsMetrics_' vers_new '.fig']);

    % ====== FIGURE 2: MAX TORQUE PARAMETERS ======
    figure('Name',[titleCtrl ' - Torque vs Metrics'],'Position',[50,50,1200,600]);
    sgtitle([titleCtrl ' Controller – Actuator Torque Uncertainty']);
    for i = 4:6
        param = params{i};
        vals  = [results.(param)];
        cost  = [results.cost];
        err   = [results.error];

        [sval, idx] = sort(vals);
        scost = cost(idx);
        serr  = err(idx);

        mc = movmean(scost, window_size);
        me = movmean(serr,  window_size);

        averagedResults.([param '_meanCost'])  = [sval; mc]';
        averagedResults.([param '_meanError']) = [sval; me]';

        subplot(2,3,i-3);   scatter(vals,[results.cost],10,'b','filled'); hold on;
        scatter(sval,mc, 10, 'r', 'filled');
        ylabel('Cost'); title(param); grid on;

        subplot(2,3,i); scatter(vals,[results.error],10,'b','filled'); hold on;
        scatter(sval,me, 10, 'r', 'filled');
        ylabel('Error'); xlabel(param); grid on;
    end
    savefig(['outputs/' titleCtrl '_TorqueVsMetrics_' vers_new '.fig']);

    % ====== FIGURE 3: 3-AXIS MANEUVER ANGLES ======
    figure('Name',[titleCtrl ' - Maneuver Angles vs Metrics'],'Position',[100,100,1300,600]);
    sgtitle([titleCtrl ' Controller – Robustness vs Maneuver Angle (±50°)']);
    angleNames = {'AngleRoll','AnglePitch','AngleYaw'};
    angleTitles = {'Roll Angle (deg)','Pitch Angle (deg)','Yaw Angle (deg)'};

    for i = 1:3
        param = angleNames{i};
        vals = [results.(param)];
        cost  = [results.cost];
        err   = [results.error];

        [sval, idx] = sort(vals);
        scost = cost(idx);
        serr  = err(idx);

        mc = movmean(scost, window_size);
        me = movmean(serr,  window_size);

        averagedResults.([param '_meanCost'])  = [sval; mc]';
        averagedResults.([param '_meanError']) = [sval; me]';

        subplot(2,3,i);
        scatter(vals,[results.cost],10,'b','filled'); hold on;
        scatter(sval,mc, 10, 'r', 'filled');
        ylabel('Cost'); title(angleTitles{i}); grid on;
        subplot(2,3,i+3); scatter(vals,[results.error],10,'b','filled'); hold on;
        scatter(sval,me, 10, 'r', 'filled');
        ylabel('Error'); xlabel(angleTitles{i}); grid on;
    end
    savefig(['outputs/' titleCtrl '_ManeuverAnglesVsMetrics_' vers_new '.fig']);

    % ====== FIGURE 4: Time evolution of error and control effort (all simulations) ======
    figure('Name',[titleCtrl ' - Time Evolution Error & Cost'],'Position',[100,100,1100,700]);
    sgtitle([titleCtrl ' Controller – Time Evolution (5000 Monte Carlo runs)']);

    subplot(2,1,1);
    for i = 1:numSims
        plot(time, results(i).errorSignal); hold on;
    end
    ylabel('Attitude Error'); xlabel('Time (s)');
    title('Error Evolution');
    grid on; box on;

    subplot(2,1,2);
    for i = 1:numSims
        plot(time, results(i).costSignal); hold on;
    end
    ylabel('Control Effort'); xlabel('Time (s)');
    title('Control Torque Norm Evolution');
    grid on; box on;

    savefig(['outputs/' titleCtrl '_TimeEvolution_ErrorCost_' vers_new '.fig']);

    % ====== FIGURE 5: Euler angles and torque trajectories (10% of runs for clarity) ======
    figure('Name',[titleCtrl ' - Euler Angles & Torque'],'Position',[150,150,1200,750]);
    sgtitle([titleCtrl ' Controller – Attitude and Torque Trajectories (10% of runs)']);

    nPlot = max(1, round(0.1 * numSims));  % Show only 10% of simulations

    subplot(2,1,1);
    for i = 1:nPlot
        q = results(i).quat;
        eul_deg = rad2deg(quat2eul(q, 'ZYX'));   % ZYX order → [yaw, pitch, roll]
        plot(time, eul_deg(:,1), 'LineWidth', 0.8); hold on;
        plot(time, eul_deg(:,2), 'LineWidth', 0.8);
        plot(time, eul_deg(:,3), 'LineWidth', 0.8);
    end
    ylabel('Euler Angles (deg)'); xlabel('Time (s)');
    title('Attitude Evolution');
    grid on;

    subplot(2,1,2);
    for i = 1:nPlot
        torque = results(i).torque;
        plot(time, torque(:,1), 'LineWidth', 0.8); hold on;
        plot(time, torque(:,2), 'LineWidth', 0.8);
        plot(time, torque(:,3), 'LineWidth', 0.8);
    end
    ylabel('Torque (N·m)'); xlabel('Time (s)');
    title('Control Torque');
    grid on;

    savefig(['outputs/' titleCtrl '_TimeEvolution_AnglesTorque_' vers_new '.fig']);

    % ====== SAVE DATA ======
    switch ctrlName
        case 'fuzzy'
            save(['outputs/FuzzyResults_' vers_new '.mat'], 'fuzzyResults', '-v7.3');
            save(['outputs/AveragedFuzzy_' vers_new '.mat'], 'averagedResults');
        case 'pid'
            save(['outputs/PIDResults_' vers_new '.mat'], 'pidResults', '-v7.3');
            save(['outputs/AveragedPID_' vers_new '.mat'], 'averagedResults');
        case 'hinf'
            save(['outputs/HinfResults_' vers_new '.mat'], 'hinfResults', '-v7.3');
            save(['outputs/AveragedHinf_' vers_new '.mat'], 'averagedResults');
    end

    fprintf('%s controller → All figures and data saved successfully.\n', upper(titleCtrl));
end

disp('Monte Carlo analysis with 3-axis random maneuvers completed!');