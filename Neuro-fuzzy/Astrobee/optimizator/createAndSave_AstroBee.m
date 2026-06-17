clearvars
close all
clc
addpath(genpath('../../simulator'));
addpath(genpath('../fncs'));

%% Declaration
% Global Optimization Toolbox needs to be installed.
%% OptimProblem generation.
optimController  = 'fuzzy'; % 'fuzzy' 'pid' 'hinf'
optimVersion     = 'Comb01C';
numProcesses     = 12; % Num of Processes

for optimAxis = 1:3
    optimProblemName = ['AstroBee-', optimController, '-Ax', num2str(optimAxis), '-MOPSO_', optimVersion];

    optimProblem.rt = 20; % Nominal angle
    optimProblem.numProcesses = numProcesses;

    % User defined options.
    optimProblem.axis = uint8(optimAxis);
    optimProblem.name = optimProblemName;
    optimProblem.optimFcn = @mopso_modified_par;
    optimProblem.plotFcn  = @plotOptimResults_AstroBee_PAR;
    optimProblem.rateFcn  = @rateFcnOptim_Astrobee_PAR;

    problem.objective = @optimFcnGeneral_Comb_PAR;
    optimProblem.output  = [];

    %% MOPSO Parameters
    % Parámetros principales
    MaxIt  = 80;          % Maximum Number of Iterations
    StallIt= 25;          % MaxStallIterations
    nPop = 60;           % Population Size (SwarmSize)
    nRep = 100;           % Repository Size (RepSize)

    c1 = 1.59;             % PersonalLearningCoefficient
    c2 = 1.39;             % GlobalLearningCoefficient
    w = 0.5;              % Inertia Weight
    wdamp = 0.99;         % Inertia Weight Damping Ratio

    nGrid = 30;            % Number of Grids per Dimension
    alpha = 0.1;          % Inflation Rate
    beta = 2;             % Leader Selection Pressure
    gamma = 2;            % Deletion Selection Pressure

    mu = 0.1;             % Mutation Rate
    tol = 1e-4;           % Function Tolerance

    %% Inicialización de Partículas según el Controlador
    if strcmp(optimController, 'pid')
        problem.nvars      = 3;
        problem.lb         = [0, 0, 0];
        problem.ub         = [10, 5, 5];
        problem.solver     = 'mopso';
        problem.controller = 'pid';

        lhsSample = lhsdesign(nPop, problem.nvars);
        initMatrixPop = problem.lb + lhsSample .* (problem.ub - problem.lb);

    elseif strcmp(optimController, 'fuzzy')
        problem.nvars      = 12;

        switch problem.nvars
            case 6
                problem.lb         = [1e-8*ones(1,3), 1e-8*ones(1,3)];
                problem.ub         = [1.0*ones(1,3), 8.0*ones(1,3)];
            case 12
                problem.lb         = [0*ones(1,6), 0*ones(1,6)];
                problem.ub         = [1.0*ones(1,6), 6.0*ones(1,6)];
        end

        problem.solver     = 'mopso';
        problem.controller = 'fuzzy';

        lhsSample = lhsdesign(nPop, problem.nvars);

        lhsSample(:, 1:6) = sort(lhsSample(:, 1:6), 2);
        lhsSample(:, 7:12) = sort(lhsSample(:, 7:12), 2);
        % lhsSample(:, 1:3) = sort(lhsSample(:, 1:3), 2);
        % lhsSample(:, 4:6) = sort(lhsSample(:, 4:6), 2);

        initMatrixPop = problem.lb + lhsSample .* (problem.ub - problem.lb);

    elseif strcmp(optimController, 'hinf')
        problem.nvars      = 8;
        problem.lb         =       [1e-12,  1e-12,  1e-12,  100,    10, 1,  1,  1];
        problem.ub         = 100*  [0.1,    0.1,    0.1,    100,    10, 1,  10, 10];
        problem.solver     = 'mopso';
        problem.controller = 'hinf';

        lhsSample = lhsdesign(nPop, problem.nvars);
        initMatrixPop = problem.lb + lhsSample .* (problem.ub - problem.lb);

    else
        return
    end

    %% Estructura de Opciones exacta requerida por mopso_modified_par
    problem.Options = struct(...
        'MaxIterations', MaxIt,...
        'MaxStallIterations', StallIt,...
        'MaxTime', Inf,...
        'PersonalLearningCoefficient', c1,...
        'GlobalLearningCoefficient', c2,...
        'SwarmSize', nPop,...
        'RepSize', nRep,...                    % <-- Corregido
        'w', w,...                             % <-- Añadido
        'wdamp', wdamp,...                     % <-- Añadido
        'nGrid', nGrid,...                     % <-- Añadido
        'InflationRate', alpha,...             % <-- Añadido
        'LeaderSelectionPressure', beta,...    % <-- Añadido
        'DeletionSelectionPressure', gamma,... % <-- Añadido
        'MutationRate', mu,...                 % <-- Añadido
        'FunctionTolerance', tol,...           % <-- Añadido
        'InitialPopulationMatrix', initMatrixPop); % <-- Corregido

    optimProblem.problem = problem;
    save(['input/', optimProblemName], 'optimProblem');
    fprintf('Archivo %s generado con éxito y opciones validadas.\n', optimProblemName);
end