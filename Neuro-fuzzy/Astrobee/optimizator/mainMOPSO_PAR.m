clearvars
clear
close all
clc

%% Setup
timeResources.initTime = tic;
addpath(genpath('../simulator'));
addpath(genpath('../optimizator'));

% --- Parámetros de la Optimización ---
optimController = 'fuzzy';   % 'fuzzy', 'pid', 'hinf'
optimVersion    = 'Comb01C'; % Debe coincidir con el createAndSave

%% Setup Parallel Pool (Fuera del bucle)
numCores = 12; % Ajusta esto al número de hilos de tu procesador
poolobj = gcp('nocreate');
if isempty(poolobj)
    parpool(numCores);
elseif poolobj.NumWorkers ~= numCores
    delete(poolobj);
    parpool(numCores);
end

timeResources.initTime = toc(timeResources.initTime);

%% Bucle Principal de Optimización (3 Ejes)
for optimAxis = 1:1
    fprintf('\n=======================================================\n');
    fprintf(' Iniciando MOPSO para el Eje %d (%s) - Versión: %s\n', optimAxis, optimController, optimVersion);
    fprintf('=======================================================\n');
    
    % 1. Construir el nombre y cargar el problema
    optimProblemName = ['AstroBee-', optimController, '-Ax', num2str(optimAxis), '-MOPSO_', optimVersion];
    
    try
        loadedData = load(['input/', optimProblemName]);
        optimProblem = loadedData.optimProblem;
    catch
        warning('No se encontró el archivo input/%s.mat. ¡Asegúrate de correr createAndSave_AstroBee.m primero!', optimProblemName);
        continue; % Salta al siguiente eje si no encuentra el archivo
    end
    
    save(['outputs/optimProblem/', optimProblemName], 'optimProblem');

    % 2. Ejecutar Optimización
    timeResources.optimTime.fullOptim = tic;
    currentProblem = optimProblem;
    
    % Función anónima para pasar los datos al parfor
    ObjFun = @(X) currentProblem.problem.objective(X, currentProblem);

    % Ejecutar MOPSO
    [x, fval, exitFlag, output, MopsoHistory] = currentProblem.optimFcn(...
        ObjFun, ...
        currentProblem.problem.nvars, ...
        currentProblem.problem.lb, ...
        currentProblem.problem.ub, ...
        currentProblem.problem.Options, ...
        currentProblem.axis);

    % 3. Almacenar Resultados
    currentProblem.output.x = x;
    currentProblem.output.fval = fval;
    currentProblem.output.exitFlag = exitFlag;
    currentProblem.output.MopsoHistory = MopsoHistory;
    currentProblem.timeResources = timeResources;
    currentProblem.timeResources.optimTime.fullOptim = toc(timeResources.optimTime.fullOptim);

    %% --- NEW: CHROMOSOME POST-PROCESSING ---
    % Sort the final Pareto solutions so they are mathematically ordered 
    % when saved and reviewed in the output file.
    if strcmp(optimController, 'fuzzy')
        for i = 1:size(x, 1)
            % x(i, 1:6)  = sort(x(i, 1:6));
            % x(i, 7:12) = sort(x(i, 7:12));
            x(i, 1:3) = sort(x(i, 1:3));
            x(i, 4:6) = sort(x(i, 4:6));
        end
        % We also sort the historical repository positions
        if isfield(MopsoHistory, 'rep_positions')
            for i = 1:size(MopsoHistory.rep_positions, 1)
                % MopsoHistory.rep_positions(i, 1:6)  = sort(MopsoHistory.rep_positions(i, 1:6));
                % MopsoHistory.rep_positions(i, 7:12) = sort(MopsoHistory.rep_positions(i, 7:12));
                MopsoHistory.rep_positions(i, 1:3) = sort(MopsoHistory.rep_positions(i, 1:3));
                MopsoHistory.rep_positions(i, 4:6) = sort(MopsoHistory.rep_positions(i, 4:6));
            end
        end
    end
    % ---------------------------------------

    % Store results
    currentProblem.output.x = x;
    currentProblem.output.fval = fval;

    % Guardar archivo final
    save(['outputs/results/', optimProblemName], 'currentProblem');

    % 4. Graficar y limpiar
    fprintf('Eje %d completado en %.2f segundos. Generando gráficas...\n', optimAxis, currentProblem.timeResources.optimTime.fullOptim);
    
    try
        currentProblem.plotFcn(currentProblem);
        drawnow; % Fuerza a MATLAB a mostrar las figuras
    catch ME
        warning('Error al graficar los resultados del Eje %d: %s', optimAxis, ME.message);
    end
end

fprintf('\n¡OPTIMIZACIÓN DE LOS 3 EJES COMPLETADA EXITOSAMENTE!\n');