% Monte Carlo Robustness Analysis for Astrobee Attitude Controllers
% Now with fully random 3-axis maneuver angles (±50 deg)
clc; clear all; close all;

addpath(genpath('..\simulator'));
addpath(genpath('fnc'));

% -------------------------- MAIN PARAMETERS --------------------------
numCores     = 12;                    % <-- Number of cores
numSims      = 5;
window_size  = round(0.2 * numSims);
controllers  = {'pid'};            % 'fuzzy' 'pid', 'hinf', MPC
vers         = '3Axis50Angle_test';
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
    'error',[],'cost',[],'torque',[],'quat',[], 'time', []); 

fuzzyResults = [];
pidResults   = [];
hinfResults  = [];
MPCResults   = [];
time = [];

% --- Inicializar el Pool de Cores ---
poolobj = gcp('nocreate'); % Comprueba si ya hay un pool abierto
if isempty(poolobj)
    parpool(numCores); % Abre uno nuevo con los cores indicados
elseif poolobj.NumWorkers ~= numCores
    delete(poolobj);   % Cierra el actual si no tiene los cores correctos
    parpool(numCores); % Abre el nuevo con la cantidad correcta
end

%% -------------------------- MONTE CARLO LOOP --------------------------
for ctrl = controllers
    ctrlName = ctrl{1};
    fprintf('Starting Monte Carlo for controller: %s\n', upper(ctrlName));

    % Preasignar el arreglo de estructuras para que el parfor sea eficiente
    res = repmat(template, numSims, 1);

    parfor sim = 1:numSims
        % Inicialización dentro del worker para evitar dependencias
        CONST = fncInitMC();
        CONST.Control.Config = ctrlName;

        % Generate random inertia values
        Ixx = (inertiaRange(1) + (inertiaRange(2) - inertiaRange(1)) * rand()) * Ixx0;
        Iyy = (inertiaRange(1) + (inertiaRange(2) - inertiaRange(1)) * rand()) * Iyy0;
        Izz = (inertiaRange(1) + (inertiaRange(2) - inertiaRange(1)) * rand()) * Izz0;
        CONST.Satellite.Inertia = [Ixx, 0, 0; 0, Iyy, 0; 0, 0, Izz];

        % Generate random maximum torque values
        TmaxX = (torqueRange(1) + (torqueRange(2) - torqueRange(1)) * rand()) * Tmax0(1);
        TmaxY = (torqueRange(1) + (torqueRange(2) - torqueRange(1)) * rand()) * Tmax0(2);
        TmaxZ = (torqueRange(1) + (torqueRange(2) - torqueRange(1)) * rand()) * Tmax0(3);
        CONST.Satellite.MaxTorques = [TmaxX, TmaxY, TmaxZ];

        % --- Random 3-axis maneuver angles (±50 deg each)
        angleRoll  = angleRange(1) + rand()*(angleRange(2)-angleRange(1));
        anglePitch = angleRange(1) + rand()*(angleRange(2)-angleRange(1));
        angleYaw   = angleRange(1) + rand()*(angleRange(2)-angleRange(1));

        r_T_deg = [angleRoll, anglePitch, angleYaw];     % ZYX Euler order
        r_T_rad = deg2rad(r_T_deg);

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
        % En parfor los fprintf se imprimirán en el command window pero pueden aparecer desordenados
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

        % --- Store results (asignación directa al slice del parfor)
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
        res(sim).time   = CONST.Time.Total; % Guardamos el tiempo aquí
    end

    % EXTRAER el vector de tiempo (tomamos el de la simulación 1)
    time = res(1).time;

    % Asignar resultados a la variable final correspondiente
    switch ctrlName
        case 'fuzzy',  fuzzyResults = res;
        case 'pid',    pidResults   = res;
        case 'hinf',   hinfResults  = res;
        case 'MPC',    MPCResults   = res;
    end
end

%% -------------------------- PLOTTING & SAVING --------------------------
for ctrl = controllers
    ctrlName = ctrl{1};
    switch ctrlName
        case 'fuzzy',  results = fuzzyResults;  titleCtrl = 'Fuzzy';
        case 'pid',    results = pidResults;    titleCtrl = 'PID';
        case 'hinf',   results = hinfResults;   titleCtrl = 'H∞';
        case 'MPC',    results = MPCResults;    titleCtrl = 'MPC';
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
    savefig(['outputs/figures/' titleCtrl '_InertiaVsMetrics_' vers '.fig']);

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
    savefig(['outputs/figures/' titleCtrl '_TorqueVsMetrics_' vers '.fig']);

    % ====== FIGURE 3: 3-AXIS MANEUVER ANGLES ======
    figure('Name',[titleCtrl ' - Maneuver Angles vs Metrics'],'Position',[100,100,1300,600]);
    sgtitle([titleCtrl ' Controller – Robustness vs Maneuver Angle (±90°)']);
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
    savefig(['outputs/figures/' titleCtrl '_ManeuverAnglesVsMetrics_' vers '.fig']);

% ====== FIGURE 4: Time evolution of error and control effort (all simulations) ======
    % 1- Fondo blanco ('Color', 'w')
    figure('Name',[titleCtrl ' - Time Evolution Error & Cost'],'Position',[100,100,1100,700], 'Color', 'w');
    % 3- Títulos eliminados (sin sgtitle ni title)
    
    subplot(2,1,1);
    hold on;
    for i = 1:numSims
        plot(time, results(i).errorSignal); 
    end
    % 2- Etiquetas X e Y en tamaño 12 y negrita
    ylabel('Attitude Eigenangle Error (rad)', 'FontSize', 12, 'FontWeight', 'bold'); 
    xlabel('Time (s)', 'FontSize', 12, 'FontWeight', 'bold');
    grid on; box on;
    % 5- Grosor de la caja a 1px, tamaño de los números a 12, y números en NEGRITA
    set(gca, 'LineWidth', 1, 'FontSize', 12, 'FontWeight', 'bold'); 

    subplot(2,1,2);
    hold on;
    for i = 1:numSims
        plot(time, results(i).costSignal); 
    end
    ylabel('Control Torque Norm ||\tau|| (N·m)', 'FontSize', 12, 'FontWeight', 'bold'); 
    xlabel('Time (s)', 'FontSize', 12, 'FontWeight', 'bold');
    grid on; box on;
    set(gca, 'LineWidth', 1, 'FontSize', 12, 'FontWeight', 'bold');

    savefig(['outputs/figures/' titleCtrl '_TimeEvolution_ErrorCost_' vers '.fig']);

    % ====== FIGURE 5: Euler angles and torque trajectories (10% of runs for clarity) ======
    figure('Name',[titleCtrl ' - Euler Angles & Torque'],'Position',[150,150,1200,750], 'Color', 'w');
    nPlot = max(1, round(0.1 * numSims));  % Mostrar solo el 10%
    
    subplot(2,1,1);
    hold on;
    for i = 1:nPlot
        q = results(i).quat;
        eul_deg = rad2deg(quat2eul(q, 'ZYX'));   % ZYX order → [yaw, pitch, roll]
        
        % Truco para que la leyenda no tenga miles de elementos: solo registramos la primera pasada
        if i == 1
            plot(time, eul_deg(:,1), 'Color', [0.85 0.33 0.10], 'LineWidth', 0.8, 'DisplayName', 'Yaw (Z)'); 
            plot(time, eul_deg(:,2), 'Color', [0.47 0.67 0.19], 'LineWidth', 0.8, 'DisplayName', 'Pitch (Y)');
            plot(time, eul_deg(:,3), 'Color', [0.00 0.45 0.74], 'LineWidth', 0.8, 'DisplayName', 'Roll (X)');
        else
            plot(time, eul_deg(:,1), 'Color', [0.85 0.33 0.10], 'LineWidth', 0.8, 'HandleVisibility', 'off'); 
            plot(time, eul_deg(:,2), 'Color', [0.47 0.67 0.19], 'LineWidth', 0.8, 'HandleVisibility', 'off');
            plot(time, eul_deg(:,3), 'Color', [0.00 0.45 0.74], 'LineWidth', 0.8, 'HandleVisibility', 'off');
        end
    end
    ylabel('Euler Angles (deg)', 'FontSize', 12, 'FontWeight', 'bold'); 
    xlabel('Time (s)', 'FontSize', 12, 'FontWeight', 'bold');
    grid on; box on;
    set(gca, 'LineWidth', 1, 'FontSize', 12, 'FontWeight', 'bold');
    % 4- Leyenda grande
    lgd1 = legend('show', 'Location', 'best');
    set(lgd1, 'FontSize', 14, 'FontWeight', 'bold');

    subplot(2,1,2);
    hold on;
    for i = 1:nPlot
        torque = results(i).torque;
        if i == 1
            plot(time, torque(:,1), 'Color', [0.00 0.45 0.74], 'LineWidth', 0.8, 'DisplayName', '\tau_x'); 
            plot(time, torque(:,2), 'Color', [0.47 0.67 0.19], 'LineWidth', 0.8, 'DisplayName', '\tau_y');
            plot(time, torque(:,3), 'Color', [0.85 0.33 0.10], 'LineWidth', 0.8, 'DisplayName', '\tau_z');
        else
            plot(time, torque(:,1), 'Color', [0.00 0.45 0.74], 'LineWidth', 0.8, 'HandleVisibility', 'off'); 
            plot(time, torque(:,2), 'Color', [0.47 0.67 0.19], 'LineWidth', 0.8, 'HandleVisibility', 'off');
            plot(time, torque(:,3), 'Color', [0.85 0.33 0.10], 'LineWidth', 0.8, 'HandleVisibility', 'off');
        end
    end
    ylabel('Torque (N·m)', 'FontSize', 12, 'FontWeight', 'bold'); 
    xlabel('Time (s)', 'FontSize', 12, 'FontWeight', 'bold');
    grid on; box on;
    set(gca, 'LineWidth', 1, 'FontSize', 12, 'FontWeight', 'bold');
    % 4- Leyenda grande
    lgd2 = legend('show', 'Location', 'best');
    set(lgd2, 'FontSize', 14, 'FontWeight', 'bold');
    
    savefig(['outputs/figures/' titleCtrl '_TimeEvolution_AnglesTorque_' vers '.fig']);

    % ====== SAVE DATA ======
    switch ctrlName
        case 'fuzzy'
            save(['outputs/data/FuzzyResults_' vers '.mat'], 'fuzzyResults', '-v7.3');
            save(['outputs/data/AveragedFuzzy_' vers '.mat'], 'averagedResults');
        case 'pid'
            save(['outputs/data/PIDResults_' vers '.mat'], 'pidResults', '-v7.3');
            save(['outputs/data/AveragedPID_' vers '.mat'], 'averagedResults');
        case 'hinf'
            save(['outputs/data/HinfResults_' vers '.mat'], 'hinfResults', '-v7.3');
            save(['outputs/data/AveragedHinf_' vers '.mat'], 'averagedResults');
        case 'MPC'
            save(['outputs/data/MPCResults_' vers '.mat'], 'MPCResults', '-v7.3');
            save(['outputs/data/AveragedMPC_' vers '.mat'], 'averagedResults');
    end

    fprintf('%s controller → All figures and data saved successfully.\n', upper(titleCtrl));
end

disp('Monte Carlo analysis with 3-axis random maneuvers completed!');