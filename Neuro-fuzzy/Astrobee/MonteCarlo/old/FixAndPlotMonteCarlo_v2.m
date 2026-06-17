% RECALCULATE AND PLOT MONTE CARLO (Nominal Ref + Custom Title)
% -------------------------------------------------------------------------
% 1. Carga resultados FIXED.
% 2. Recalcula Coste normalizando por Tmax NOMINAL (0.089, 0.040, 0.048).
% 3. Genera gráficas con título: "Fuzzy - Parameters vs Cost/Error - [20,0,0] deg - MinError"
% -------------------------------------------------------------------------

clc; clear; close all;

% --- 1. CONFIGURACIÓN ---
filesToProcess = {
    'outputs/data/HinfResults_5ksims_30s_MinError_[20,0,0]_FIXED.mat';
    'outputs/data/HinfResults_5ksims_30s_MinCost_[20,0,0]_FIXED.mat';
    'outputs/data/HinfResults_CentalT_5ksims_[20,0,0].mat';
    % Añade aquí el resto de archivos...
};

% Valores NOMINALES de Astrobee (Fijos)
Tmax0 = [0.089, 0.040, 0.048]; 

% Parámetros de referencia para métricas
minTimeManeuver = 5; 
maxTimeManeuver = 5.0 * minTimeManeuver;
totalErrorRef = maxTimeManeuver * sin(deg2rad(10.0)) * 0.5;

% Parámetros para gráficas
paramsPlot = {'Ixx','Iyy','Izz', 'TmaxX','TmaxY','TmaxZ'};

% --- 2. BUCLE DE PROCESAMIENTO ---
for k = 1:length(filesToProcess)
    originalFile = filesToProcess{k};
    
    if ~exist(originalFile, 'file')
        warning('Archivo no encontrado: %s', originalFile);
        continue;
    end
    
    [pathstr, name, ext] = fileparts(originalFile);
    fprintf('\n[%d/%d] Procesando: %s ...\n', k, length(filesToProcess), name);
    
    % --- DETECCIÓN DE METADATOS DEL NOMBRE ---
    % 1. Controlador
    if contains(lower(name), 'fuzzy'), figTitle = 'Fuzzy';
    elseif contains(lower(name), 'pid'), figTitle = 'PID';
    elseif contains(lower(name), 'hinf'), figTitle = 'Hinf';
    else, figTitle = 'Controller';
    end
    
    % 2. Ángulos [20,0,0]
    angleMatch = regexp(name, '\[(.*?)\]', 'match');
    if ~isempty(angleMatch)
        r_T_str = angleMatch{1};      % "[20,0,0]"
        r_T_deg = eval(r_T_str);      % Vector numérico
    else
        r_T_str = '[Unknown]';
        r_T_deg = [20, 0, 0]; 
        warning('Ángulo no detectado, usando default.');
    end
    
    % 3. Configuración (MinError, MinCost, Central, etc.)
    if contains(name, 'MinError'), configType = 'MinError';
    elseif contains(name, 'MinCost'), configType = 'MinCost';
    elseif contains(name, 'CentralT'), configType = 'Central';
    else, configType = 'General';
    end
    
    % --- CARGAR DATOS ---
    data = load(originalFile);
    fieldNames = fieldnames(data);
    varName = fieldNames{1}; 
    results = data.(varName);
    
    numSims = length(results);
    window_size = round(0.2 * numSims);
    
    % --- RE-CÁLCULO DE MÉTRICAS (Normalización Nominal) ---
    fprintf('   -> Recalculando Coste (Tmax Nominal) y Error...\n');
    
    % Preparar cuaternión objetivo inverso (fijo para todo el archivo en MC 1-eje)
    q_T = eul2quat(deg2rad([r_T_deg(3), r_T_deg(2), r_T_deg(1)]), 'ZYX');
    q_T_inv = quatconj(q_T);
    
    for i = 1:numSims
        q_p = results(i).quat;   
        c_p = results(i).torque; 
        
        % Tiempo (reconstruido 0 a 30s)
        steps = size(q_p, 1);
        t = linspace(0, 30, steps)'; 
        
        % Error de Actitud
        for ii = 1:steps
        q_err_traj(ii, :) = quatmultiply(q_T_inv, q_p(ii,:))';
        end

        % Integración por eje
        ScoreNew = zeros(3,2); 
        maneuver_idx = t > 4.99;
        
        for ax = 1:3 
            errorSignal = abs(q_err_traj(:, ax+1));
            costSignal  = abs(c_p(:, ax)); % Torque bruto
            
            if sum(maneuver_idx) > 1
                valError = trapz(t(maneuver_idx), errorSignal(maneuver_idx));
                valCost  = trapz(t(maneuver_idx), costSignal(maneuver_idx));
            else
                valError = 0; valCost = 0;
            end
            
            % NORMALIZACIÓN: Usamos Tmax0 (NOMINAL FIXED)
            totalCostRef = minTimeManeuver * Tmax0(ax);
            
            ScoreNew(ax, 1) = valError / totalErrorRef;
            ScoreNew(ax, 2) = valCost  / totalCostRef; 
        end
        
        % Guardar norma
        results(i).error = sqrt(sum(ScoreNew(:,1).^2));
        results(i).cost  = sqrt(sum(ScoreNew(:,2).^2));
    end
    
    % --- PLOTEO Y MEDIAS ---
    fprintf('   -> Generando gráfica...\n');
    averagedResults = struct();
    
    % Título solicitado: "Fuzzy - Parameters vs Cost/Error - [20,0,0] deg - MinError (Nominal)"
    finalTitle = sprintf('%s - Parameters vs Cost/Error - %s deg - %s', ...
                         figTitle, r_T_str, configType);
    
    f = figure('Name', finalTitle, 'Visible', 'on'); % 'on' para que la veas al momento
    
    for j = 1:6
        pName = paramsPlot{j};
        pVal  = [results.(pName)];
        cVal  = [results.cost];
        eVal  = [results.error];
        
        [sP, idx] = sort(pVal);
        sC = cVal(idx);
        sE = eVal(idx);
        
        meanC = movmean(sC, window_size);
        meanE = movmean(sE, window_size);
        
        averagedResults.([pName '_meanCost'])  = [sP; meanC]';
        averagedResults.([pName '_meanError']) = [sP; meanE]';
        
        % Plot Cost (Arriba)
        subplot(2, 6, j);
        scatter(pVal, cVal, 10, 'b', 'filled'); hold on;
        scatter(sP, meanC, 10, 'r', 'filled');
        title(pName, 'Interpreter', 'none');
        if j==1, ylabel('Cost'); end
        grid on;
        
        % Plot Error (Abajo)
        subplot(2, 6, j+6);
        scatter(pVal, eVal, 10, 'b', 'filled'); hold on;
        scatter(sP, meanE, 10, 'r', 'filled');
        xlabel(pName, 'Interpreter', 'none');
        if j==1, ylabel('Error'); end
        grid on;
    end
    
    sgtitle(finalTitle, 'Interpreter', 'none', 'FontSize', 14);
    set(gcf, 'Position', [100, 100, 1500, 750]);
    
    % --- GUARDAR ---
    newNameBase = [name '_RECALC_NOM'];
    newMatFile  = fullfile(pathstr, [newNameBase '.mat']);
    newAvgFile  = fullfile(pathstr, ['Averaged_' newNameBase '.mat']);
    newFigFile  = fullfile(pathstr, [newNameBase '.fig']);
    newPngFile  = fullfile(pathstr, [newNameBase '.png']);
    
    eval([varName ' = results;']);
    save(newMatFile, varName);
    save(newAvgFile, 'averagedResults');
    savefig(f, newFigFile);
    saveas(f, newPngFile);
    
    fprintf('   -> Guardado: %s.fig\n', newNameBase);
    % close(f); % Descomenta si tienes muchos archivos y no quieres llenar la pantalla
end

fprintf('\n--- PROCESO COMPLETADO ---\n');