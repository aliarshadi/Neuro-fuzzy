% Monte Carlo Analysis main file
clc; clear all; close all;
addpath(genpath('../simulator'));
% addpath(genpath('../optimizator'));

numSims = 8000;
controllers = {'pid'}; % 'fuzzy' 'pid' 'hinf'
vers = '20A2_8k';

% Define ranges for parameters
inertiaRange = [0.5, 1.5];  % Range for Ixx, Iyy, Izz in kg*m^2
angleRange = [5, 180];      % Range for desired Euler angles in degrees
Ixx0 = 0.15342798829078674;
Iyy0 = 0.14271405339241028;
Izz0 = 0.16230276226997375;

% Preallocate error data
time = [];
fuzzyResults = struct('Ixx', [], 'Iyy', [], 'Izz', [], 'r_Tx', [], 'r_Ty', [], 'r_Tz', [], 'errorSignal', [], 'costSignal', [], 'error', [], 'cost', []);
pidResults   = struct('Ixx', [], 'Iyy', [], 'Izz', [], 'r_Tx', [], 'r_Ty', [], 'r_Tz', [], 'errorSignal', [], 'costSignal', [], 'error', [], 'cost', []);
hinfResults  = struct('Ixx', [], 'Iyy', [], 'Izz', [], 'r_Tx', [], 'r_Ty', [], 'r_Tz', [], 'errorSignal', [], 'costSignal', [], 'error', [], 'cost', []);

for ctrl = controllers
    for sim = 1:numSims
        % Initialize CONST
        CONST = fncInit();
        CONST.Control.Config = ctrl{1};
        % Generate random inertia values
        Ixx = (inertiaRange(1) + (inertiaRange(2) - inertiaRange(1)) * rand())*Ixx0;
        Iyy = (inertiaRange(1) + (inertiaRange(2) - inertiaRange(1)) * rand())*Iyy0;
        Izz = (inertiaRange(1) + (inertiaRange(2) - inertiaRange(1)) * rand())*Izz0;
        CONST.Satellite.Inertia = [Ixx, 0, 0; 0, Iyy, 0; 0, 0, Izz];

        % Generate random desired angles
        CONST.State.r_T = [angleRange(1) + (angleRange(2) - angleRange(1)) * rand(), ...
            angleRange(1) + (angleRange(2) - angleRange(1)) * rand(), ...
            angleRange(1) + (angleRange(2) - angleRange(1)) * rand()];
        CONST.State.q_T = eul2quat(deg2rad(CONST.State.r_T), "XYZ");

        % Run simulation
        CONST = fcnDynamicsAstroBee(CONST);

        q_p = CONST.CurrentState.q_p;
        c_p = CONST.CurrentState.c_p;
        q_T = CONST.State.q_T;
        q_e = CONST.CurrentState.q_err;

        t = CONST.Time.Total;

        % Compute error and cost
        % Preallocar el vector de error
        for i = 1:size(q_p, 1)
            q_et = q_e(i,:);
            errorSignal(i) = 2 * atan2(norm(q_et(2:4)), q_et(1));
        end
        costSignal  = sqrt(sum((c_p).^2, 2));
        error = trapz(t, errorSignal);
        cost = trapz(t, costSignal);

        % Store results
        if strcmp(ctrl{1}, 'fuzzy')
            fuzzyResults(sim).Ixx = Ixx;
            fuzzyResults(sim).Iyy = Iyy;
            fuzzyResults(sim).Izz = Izz;
            fuzzyResults(sim).r_Tx = CONST.State.r_T(1);
            fuzzyResults(sim).r_Ty = CONST.State.r_T(2);
            fuzzyResults(sim).r_Tz = CONST.State.r_T(3);
            fuzzyResults(sim).errorSignal = errorSignal;
            fuzzyResults(sim).costSignal = costSignal;
            fuzzyResults(sim).error = error;
            fuzzyResults(sim).cost = cost;
            fuzzyResults(sim).torque = c_p;
            fuzzyResults(sim).quat = q_p;
        elseif strcmp(ctrl{1}, 'pid')
            pidResults(sim).Ixx = Ixx;
            pidResults(sim).Iyy = Iyy;
            pidResults(sim).Izz = Izz;
            pidResults(sim).r_Tx = CONST.State.r_T(1);
            pidResults(sim).r_Ty = CONST.State.r_T(2);
            pidResults(sim).r_Tz = CONST.State.r_T(3);
            pidResults(sim).errorSignal = errorSignal;
            pidResults(sim).costSignal = costSignal;
            pidResults(sim).error = error;
            pidResults(sim).cost = cost;
            pidResults(sim).torque = c_p;
            pidResults(sim).quat = q_p;
        elseif strcmp(ctrl{1}, 'hinf')
            hinfResults(sim).Ixx = Ixx;
            hinfResults(sim).Iyy = Iyy;
            hinfResults(sim).Izz = Izz;
            hinfResults(sim).r_Tx = CONST.State.r_T(1);
            hinfResults(sim).r_Ty = CONST.State.r_T(2);
            hinfResults(sim).r_Tz = CONST.State.r_T(3);
            hinfResults(sim).errorSignal = errorSignal;
            hinfResults(sim).costSignal = costSignal;
            hinfResults(sim).error = error;
            hinfResults(sim).cost = cost;
            hinfResults(sim).torque = c_p;
            hinfResults(sim).quat = q_p;
        else
            return; % Not known controller
        end

        if sim == 1
            time = CONST.Time.Total;
        end
    end
end

% Plotting
%% Figura 1: Subplots de parámetros vs. coste y error
for ctrl = controllers
    if strcmp(ctrl{1}, 'fuzzy')
        results = fuzzyResults;
        figTitle = 'Fuzzy Controller';
    elseif strcmp(ctrl{1}, 'pid')
        results = pidResults;
        figTitle = 'PID Controller';
    elseif strcmp(ctrl{1}, 'hinf')
        results = hinfResults;
        figTitle = 'Hinf Controller';
    else
        return; % Not known controller
    end

    figure('Name', [figTitle ' - Parameters vs Cost/Error']);
    params = {'Ixx', 'Iyy', 'Izz', 'r_Tx', 'r_Ty', 'r_Tz'};
    for i = 1:6
        subplot(2, 6, i);
        scatter([results.(params{i})], [results.cost], 10, 'b', 'filled');
        ylabel('Cost');
        grid on;

        subplot(2, 6, i+6);
        scatter([results.(params{i})], [results.error], 10, 'b', 'filled');
        xlabel(params{i});
        ylabel('Error');
        grid on;

    end
    sgtitle([figTitle ' - Parameters vs Cost/Error']);

    %% Figura 2: Evolución temporal de error y coste
    figure('Name', [figTitle ' - Time Evolution']);
    for i = 1:length(results)
        subplot(2, 1, 1);
        plot(time, results(i).errorSignal);
        hold on;
        xlabel('Time (s)');
        ylabel('Error');
        title([figTitle ' - Error Evolution']);
        grid on;

        subplot(2, 1, 2);
        plot(time, results(i).costSignal);
        hold on;
        xlabel('Time (s)');
        ylabel('Cost');
        title([figTitle ' - Cost Evolution']);
        grid on;
    end
    hold off;

    %% Figura 3: Evolución temporal de ángulos de Euler y par aplicado

    figure('Name', [figTitle ' - Euler Angles and Torque Evolution']);
    for i = 1:length(results)
        % Extraer ángulos de Euler y par aplicado de la simulación
        q_p =   results(i).quat;
        r_p0 = quat2eul(q_p, 'ZYX');
        r_p = r_p0 * 180 / pi;
        c_p = results(i).torque; % Par aplicado

        % Subplot para ángulos de Euler
        subplot(2, 1, 1);

        plot(time, r_p(:, 3)); hold on;
        plot(time, r_p(:, 2)); hold on;
        plot(time, r_p(:, 1)); hold off;
        hold on;

        xlabel('Time (s)');
        ylabel('Euler Angles (deg)');
        title([figTitle ' - Euler Angles Evolution']);
        grid on;

        % Subplot para par aplicado
        subplot(2, 1, 2);
        plot(time, c_p(:, 1)); hold on;
        plot(time, c_p(:, 2)); hold on;
        plot(time, c_p(:, 3)); hold off;
        hold on;
        xlabel('Time (s)');
        ylabel('Torque (N·m)');
        title([figTitle ' - Torque Evolution']);
        grid on;
    end
    hold off;

end

%% Store results

if strcmp(ctrl{1}, 'fuzzy')
    save(['outputs/FuzzyResults' vers '.mat'], 'fuzzyResults');
    % Save the figures to .fig files
    figure(1); % Select Figure 1 (Fuzzy - Parameters vs Cost/Error)
    savefig(['outputs/Fuzzy_ParametersVsCostError' vers '.fig']);

    figure(2); % Select Figure 2 (Fuzzy - Time Evolution Cost/Error)
    savefig(['outputs/Fuzzy_TimeEvolution' vers '.fig']);

    figure(3); % Select Figure 3 (Fuzzy - Time Evolution Angle/Torque)
    savefig(['outputs/Fuzzy_TimeEvolution_angle_torque' vers '.fig']);

elseif strcmp(ctrl{1}, 'pid')
    save(['outputs/PIDResults' vers '.mat'], 'pidResults');
    figure(1); % Select Figure 1 (PID - Parameters vs Cost/Error)
    savefig(['outputs/PID_ParametersVsCostError' vers '.fig']);

    figure(2); % Select Figure 2 (PID - Time Evolution Cost/Error)
    savefig(['outputs/PID_TimeEvolution' vers '.fig']);

    figure(3); % Select Figure 3 (PID - Time Evolution Angle/Torque)
    savefig(['outputs/PID_TimeEvolution_angle_torque' vers '.fig']);

elseif strcmp(ctrl{1}, 'hinf')
    save(['outputs/HinfResults' vers '.mat'], 'hinfResults');
    figure(1); % Select Figure 1 (Hinf - Parameters vs Cost/Error)
    savefig(['outputs/Hinf_ParametersVsCostError' vers '.fig']);

    figure(2); % Select Figure 2 (Hinf - Time Evolution Cost/Error)
    savefig(['outputs/Hinf_TimeEvolution' vers '.fig']);

    figure(3); % Select Figure 3 (Hinf - Time Evolution Angle/Torque)
    savefig(['outputs/Hinf_TimeEvolution_angle_torque' vers '.fig']);

else
    return; % Not known controller
end
