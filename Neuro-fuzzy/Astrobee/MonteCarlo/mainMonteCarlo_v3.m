% Monte Carlo Robustness Analysis for Astrobee Attitude Controllers
% Now with fully random 3-axis maneuver angles (±50 deg)
% clc; clear all; close all;

addpath(genpath('../simulator'));
addpath(genpath('fnc'));

% -------------------------- MAIN PARAMETERS --------------------------
numSims      = 5000;
window_size  = round(0.2 * numSims);
controllers  = {'fuzzy'};            % 'fuzzy' 'pid', 'hinf'
vers         = '3Axis50deg_test';
t0 = 0;   % [s]
t1 = 5;   % [s] - possible slew phase
t2 = 60;  % [s] - total simulation time

% -------------------------- PARAMETER RANGES --------------------------
inertiaRange = [0.5, 1.5];           % Scaling factor over nominal inertia
torqueRange  = [0.5, 1.1];           % 50% to 110% of nominal max torque
angleRange   = [-50, 50];            % Maneuver angle range [deg] for each axis

% Nominal Astrobee values
Ixx0 = 0.15342798829078674;
Iyy0 = 0.14271405339241028;
Izz0 = 0.16230276226997375;
Tmax0 = [0.089, 0.040, 0.048];        % [X, Y, Z] body axes

rng('default');                      % For perfect reproducibility

% List of all varying parameters (now 9 parameters)
params = {'Ixx','Iyy','Izz', ...
    'TmaxX','TmaxY','TmaxZ', ...
    'AngleRoll','AnglePitch','AngleYaw'};

% -------------------------- RESULTS STRUCTURES --------------------------
template = struct('Ixx',[],'Iyy',[],'Izz',[], ...
    'TmaxX',[],'TmaxY',[],'TmaxZ',[], ...
    'AngleRoll',[],'AnglePitch',[],'AngleYaw',[], ...
    'errorSignal',[],'costSignal',[], ...
    'error',[],'cost',[],'torque',[],'quat',[]);

fuzzyResults = template;
pidResults   = template;
hinfResults  = template;

time = [];

%% -------------------------- MONTE CARLO LOOP --------------------------
for ctrl = controllers
    ctrlName = ctrl{1};
    fprintf('Starting Monte Carlo for controller: %s\n', upper(ctrlName));

    for sim = 1:numSims

        CONST = fncInitMC();
        CONST.Control.Config = ctrlName;

        % --- Random inertia (same scaling factor for all axes - realistic uncertainty)
        scaleI = inertiaRange(1) + rand()*(inertiaRange(2)-inertiaRange(1));
        Ixx = scaleI * Ixx0;
        Iyy = scaleI * Iyy0;
        Izz = scaleI * Izz0;
        CONST.Satellite.Inertia = diag([Ixx, Iyy, Izz]);

        % --- Random max torque (same scaling for all actuators)
        scaleT = torqueRange(1) + rand()*(torqueRange(2)-torqueRange(1));
        CONST.Satellite.MaxTorques = scaleT * Tmax0;

        % --- Random 3-axis maneuver angles (±50 deg each)
        angleRoll  = angleRange(1) + rand()*(angleRange(2)-angleRange(1));
        anglePitch = angleRange(1) + rand()*(angleRange(2)-angleRange(1));
        angleYaw   = angleRange(1) + rand()*(angleRange(2)-angleRange(1));

        r_T_deg = [angleYaw, anglePitch, angleRoll];     % ZYX Euler order
        r_T_rad = deg2rad(r_T_deg);

        r_T_str = sprintf('[%.1f,%.1f,%.1f]', r_T_deg(1), r_T_deg(2), r_T_deg(3));

        CONST.State.r_T = r_T_rad;
        CONST.State.q_T = eul2quat(deg2rad([r_T_deg(3), r_T_deg(2), r_T_deg(1)]), 'ZYX');

        % --- Run simulation
        CONST = runSimulationMC(CONST, r_T_deg, t0, t1, t2);

        q_p = CONST.CurrentState.q_p;
        c_p = CONST.CurrentState.c_p;
        q_e = CONST.CurrentState.q_err;

        % --- Final performance metrics (per axis + total)
        Score = zeros(3,2);
        for axis = 1:3
            Score(axis,:) = rateFcnMC_Astrobee(CONST, axis);
        end
        totalError = sqrt(sum(Score(:,1).^2));
        totalCost  = sqrt(sum(Score(:,2).^2));

        % --- checking  ---
        fprintf('Sim %d | Ctrl: %s | Error Area: %.4f | Cost: %.4f\n', ...
                sim, ctrlName, totalError, totalCost);
        % -------------------

        % --- Time signals
        errorSignal = zeros(size(q_p,1),1);
        for i = 1:size(q_p,1)
            vec = q_e(i,2:4);
            errorSignal(i) = 2 * atan2(norm(vec), abs(q_e(i,1)));
        end
        costSignal = sqrt(sum(c_p.^2, 2));

        % --- Store results
        switch ctrlName
            case 'fuzzy',  res = fuzzyResults;
            case 'pid',    res = pidResults;
            case 'hinf',   res = hinfResults;
        end

        res(sim).Ixx = Ixx;
        res(sim).Iyy = Iyy;
        res(sim).Izz = Izz;
        res(sim).TmaxX = CONST.Satellite.MaxTorques(1);
        res(sim).TmaxY = CONST.Satellite.MaxTorques(2);
        res(sim).TmaxZ = CONST.Satellite.MaxTorques(3);
        res(sim).AngleRoll  = angleRoll;
        res(sim).AnglePitch = anglePitch;
        res(sim).AngleYaw   = angleYaw;
        res(sim).errorSignal = errorSignal;
        res(sim).costSignal  = costSignal;
        res(sim).error = totalError;
        res(sim).cost  = totalCost;
        res(sim).torque = c_p;
        res(sim).quat   = q_p;

        switch ctrlName
            case 'fuzzy',  fuzzyResults = res;
            case 'pid',    pidResults   = res;
            case 'hinf',   hinfResults  = res;
        end

        if sim == 1
            time = CONST.Time.Total;
        end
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
    % savefig(['outputs/' titleCtrl '_InertiaVsMetrics_' vers '.fig']);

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
    % savefig(['outputs/' titleCtrl '_TorqueVsMetrics_' vers '.fig']);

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
    % savefig(['outputs/' titleCtrl '_ManeuverAnglesVsMetrics_' vers '.fig']);

        % ====== FIGURE 4: Time evolution of error and control effort (all simulations) ======
    figure('Name',[titleCtrl ' - Time Evolution Error & Cost'],'Position',[100,100,1100,700]);
    sgtitle([titleCtrl ' Controller – Time Evolution (5000 Monte Carlo runs)']);
    
    subplot(2,1,1);
    for i = 1:numSims*0.05
        plot(time, results(i).errorSignal); hold on;
    end
    ylabel('Attitude Error'); xlabel('Time (s)');
    title('Error Evolution');
    grid on; box on;
    
    subplot(2,1,2);
    for i = 1:numSims*0.05
        plot(time, results(i).costSignal); hold on;
    end
    ylabel('Control Effort'); xlabel('Time (s)');
    title('Control Torque Evolution');
    grid on; box on;
    
    % savefig(['outputs/' titleCtrl '_TimeEvolution_ErrorCost_' vers '.fig']);

    % ====== FIGURE 5: Euler angles and torque trajectories (10% of runs for clarity) ======
    figure('Name',[titleCtrl ' - Euler Angles & Torque'],'Position',[150,150,1200,750]);
    sgtitle([titleCtrl ' Controller – Attitude and Torque Evolution (10% of runs)']);
    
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
    
    % savefig(['outputs/' titleCtrl '_TimeEvolution_AnglesTorque_' vers '.fig']);

    % ====== SAVE DATA ======
    % switch ctrlName
    %     case 'fuzzy'
    %         save(['outputs/FuzzyResults_' vers '.mat'], 'fuzzyResults', '-v7.3');
    %         save(['outputs/AveragedFuzzy_' vers '.mat'], 'averagedResults');
    %     case 'pid'
    %         save(['outputs/PIDResults_' vers '.mat'], 'pidResults', '-v7.3');
    %         save(['outputs/AveragedPID_' vers '.mat'], 'averagedResults');
    %     case 'hinf'
    %         save(['outputs/HinfResults_' vers '.mat'], 'hinfResults', '-v7.3');
    %         save(['outputs/AveragedHinf_' vers '.mat'], 'averagedResults');
    % end

    fprintf('%s controller → All figures and data saved successfully.\n', upper(titleCtrl));
end

disp('Monte Carlo analysis with 3-axis random maneuvers completed!');