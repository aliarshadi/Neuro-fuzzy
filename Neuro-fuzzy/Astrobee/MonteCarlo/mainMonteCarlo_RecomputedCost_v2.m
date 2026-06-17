% Monte Carlo Robustness Analysis for Astrobee Attitude Controllers
% Now with fully random 3-axis maneuver angles (±50 deg)
clc; clear all; close all;

addpath(genpath('../simulator'));
addpath(genpath('fnc'));

r_T0 = 20;
r_T = [r_T0, 0, 0];
r_T_str = sprintf('[%.0f,%.0f,%.0f]', r_T(1), r_T(2), r_T(3));

% -------------------------- MAIN PARAMETERS --------------------------
numSims      = 5000;
window_size  = round(0.2 * numSims);
controllers  = {'pid'};            % 'fuzzy' 'pid', 'hinf'
vers_original = 'PIDResults_Cental_5ksims_[20,0,0]';
vers_new = [vers_original '_RecomputedCost'];  % nuevo nombre

% Ruta donde guardaste los resultados originales
path_results = 'outputs/data/';
name = [controllers{1} 'Results'];
load([path_results vers_original '.mat'], name);
results = pidResults;

titleCtrl = controllers{1};
time = (0:0.01:30.01)';
ctrlName = controllers{1};

params = {'Ixx','Iyy','Izz', ...
    'TmaxX','TmaxY','TmaxZ'};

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
        totalCost  = firstManeuverCost;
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


%% Plotting

for ctrl = controllers
    if strcmp(ctrl, 'fuzzy')
        results = fuzzyResults;
        figTitle = 'Fuzzy Controller';
    elseif strcmp(ctrl, 'pid')
        results = pidResults;
        figTitle = 'PID Controller';
    elseif strcmp(ctrl, 'hinf')
        results = hinfResults;
        figTitle = 'Hinf Controller';
    else
        return; % Unknown controller
    end

    % Preallocate averagedResults
    averagedResults = struct();
    for p = 1:length(params)
        averagedResults.([params{p} '_meanCost']) = [];
        averagedResults.([params{p} '_meanError']) = [];
    end

    % Figure 1: Subplots of parameters vs. cost and error
    figure('Name', [figTitle ' - Parameters vs Cost/Error - ' r_T_str ' deg']);
    for i = 1:6

        param = params{i};
        param_values = [results.(param)];  % Vector de valores del param para todas sims
        cost_values = [results.cost];
        error_values = [results.error];

        % Ordenar por parámetro
        [sorted_param, sort_idx] = sort(param_values);
        sorted_cost = cost_values(sort_idx);
        sorted_error = error_values(sort_idx);

        % Calcular medias móviles
        mean_cost = movmean(sorted_cost, window_size);
        mean_error = movmean(sorted_error, window_size);

        % Store for saving (2D arrays: row1=mean_param, row2=mean_metric)
        averagedResults.([params{i} '_meanCost']) = [sorted_param; mean_cost]';
        averagedResults.([params{i} '_meanError']) = [sorted_param; mean_error]';

        subplot(2, 6, i);
        scatter([results.(params{i})], [results.cost], 10, 'b', 'filled'); hold on;
        scatter(sorted_param, mean_cost, 10, 'r', 'filled');
        ylabel('Cost');
        grid on; hold off;

        subplot(2, 6, i+6);
        scatter([results.(params{i})], [results.error], 10, 'b', 'filled'); hold on;
        scatter(sorted_param, mean_error, 10, 'r', 'filled');
        xlabel(params{i});
        ylabel('Error');
        grid on; hold off;
    end
    sgtitle([figTitle ' - Parameters vs Cost/Error - ' r_T_str ' deg']);
    % Fix layout for consistent viewing on reopen (wide for 2x6 grid)
    set(gcf, 'Position', [100, 100, 1400, 700]);  % [left, bottom, width, height]

    % Figure 2: Time evolution of error and cost
    figure('Name', [figTitle ' - Time Evolution - ' r_T_str ' deg']);
    for i = 1:length(results)
        subplot(2, 1, 1);
        plot(time, results(i).errorSignal);
        hold on;
        xlabel('Time (s)');
        ylabel('Error');
        title([figTitle ' - Error Evolution - ' r_T_str ' deg']);
        grid on;
        subplot(2, 1, 2);
        plot(time, results(i).costSignal);
        hold on;
        xlabel('Time (s)');
        ylabel('Cost');
        title([figTitle ' - Cost Evolution - ' r_T_str ' deg']);
        grid on;
    end
    hold off;

    % Figure 3: Time evolution of Euler angles and torque
    figure('Name', [figTitle ' - Euler Angles and Torque Evolution - ' r_T_str ' deg']);
    for i = 1:length(results)*0.1
        q_p = results(i).quat;
        r_p0 = quat2eul(q_p, 'ZYX');
        r_p = r_p0 * 180 / pi;
        c_p = results(i).torque;

        subplot(2, 1, 1);
        plot(time, r_p(:, 3)); hold on;
        plot(time, r_p(:, 2)); hold on;
        plot(time, r_p(:, 1)); hold on;
        xlabel('Time (s)');
        ylabel('Euler Angles (deg)');
        title([figTitle ' - Euler Angles Evolution - ' r_T_str ' deg']);
        grid on;

        subplot(2, 1, 2);
        plot(time, c_p(:, 1)); hold on;
        plot(time, c_p(:, 2)); hold on;
        plot(time, c_p(:, 3)); hold on;
        xlabel('Time (s)');
        ylabel('Torque (N·m)');
        title([figTitle ' - Torque Evolution - ' r_T_str ' deg']);
        grid on;
    end
    hold off;

    % Store results
    if strcmp(ctrl, 'fuzzy')
        save(['outputs/FuzzyResults_' vers_new '.mat'], 'fuzzyResults');
        figure(1); savefig(['outputs/Fuzzy_ParametersVsCostError_' vers_new '.fig']);
        figure(2); savefig(['outputs/Fuzzy_TimeEvolution_' vers_new '.fig']);
        figure(3); savefig(['outputs/Fuzzy_TimeEvolution_angle_torque_' vers_new '.fig']);
        save(['outputs/AveragedFuzzyResults_' vers_new '.mat'], 'averagedResults');
    elseif strcmp(ctrl, 'pid')
        save(['outputs/PIDResults_' vers_new '.mat'], 'pidResults');
        figure(1); savefig(['outputs/PID_ParametersVsCostError_' vers_new '.fig']);
        figure(2); savefig(['outputs/PID_TimeEvolution_' vers_new '.fig']);
        figure(3); savefig(['outputs/PID_TimeEvolution_angle_torque_' vers_new '.fig']);
        save(['outputs/AveragedPIDResults_' vers_new '.mat'], 'averagedResults');
    elseif strcmp(ctrl, 'hinf')
        save(['outputs/HinfResults_' vers_new '.mat'], 'hinfResults');
        figure(1); savefig(['outputs/Hinf_ParametersVsCostError_' vers_new '.fig']);
        figure(2); savefig(['outputs/Hinf_TimeEvolution_' vers_new '.fig']);
        figure(3); savefig(['outputs/Hinf_TimeEvolution_angle_torque_' vers_new '.fig']);
        save(['outputs/AveragedHinfResults_' vers_new '.mat'], 'averagedResults');
    else
        return; % Unknown controller
    end

end

disp('Monte Carlo analysis completed!');