% FIX, RE-ANALYZE AND PLOT MONTE CARLO DATA (Context Aware)
% 1. Detecta el eje activo desde el nombre del archivo.
% 2. Desacopla (randomiza) solo los parámetros de los ejes inactivos.
% 3. Recalcula medias móviles y guarda estructuras 'Results' y 'Averaged'.
% 4. Replotea la Figura 1 exactamente como en el original.

clc; clear; close all;

% --- CONFIGURACIÓN: LISTA DE ARCHIVOS A PROCESAR ---
filesToProcess = {
    'outputs/PIDResults_5ksims_30s_MinError_[0,20,0].mat';
    'outputs/PIDResults_5ksims_30s_MinError_[0,0,20].mat';
    'outputs/PIDResults_5ksims_30s_MinCost_[0,20,0].mat';
    'outputs/PIDResults_5ksims_30s_MinCost_[0,0,20].mat';
    'outputs/HinfResults_5ksims_30s_MinError_[0,20,0].mat';
    'outputs/HinfResults_5ksims_30s_MinError_[0,0,20].mat';
    'outputs/HinfResults_5ksims_30s_MinCost_[0,20,0].mat';
    'outputs/HinfResults_5ksims_30s_MinCost_[0,0,20].mat';
};

% Parámetros de Simulación (Asegúrate de que coinciden con los originales)
inertiaRange = [0.5, 1.5];
torqueRange  = [0.5, 1.1];

% Valores Nominales Astrobee
Ixx0 = 0.15342798829078674;
Iyy0 = 0.14271405339241028;
Izz0 = 0.16230276226997375;
Tmax0 = [0.089, 0.040, 0.048];

% Lista de parámetros para análisis
params = {'Ixx','Iyy','Izz', 'TmaxX','TmaxY','TmaxZ'};
numSims = 0; % Se actualizará al leer el archivo

% --- BUCLE DE PROCESAMIENTO ---
for k = 1:length(filesToProcess)
    originalFile = filesToProcess{k};
    
    if ~exist(originalFile, 'file')
        warning('Archivo no encontrado: %s', originalFile);
        continue;
    end
    
    [pathstr, name, ext] = fileparts(originalFile);
    fprintf('\n[%d/%d] Procesando: %s ...\n', k, length(filesToProcess), name);
    
    % 1. DETECTAR EJE DE MANIOBRA DEL NOMBRE
    % Buscamos el patrón [x,y,z]
    angleStrMatch = regexp(name, '\[(.*?)\]', 'match');
    
    activeAxis = 'none'; % 'x', 'y', 'z'
    r_T_str = 'Unknown';
    
    if ~isempty(angleStrMatch)
        r_T_str = angleStrMatch{1}; % ej: '[0,20,0]'
        % Convertir string a vector numérico para ver cuál es no-zero
        try
            angles = eval(r_T_str); % [0, 20, 0]
            if angles(1) ~= 0, activeAxis = 'x'; end
            if angles(2) ~= 0, activeAxis = 'y'; end
            if angles(3) ~= 0, activeAxis = 'z'; end
        catch
            warning('No se pudo parsear los ángulos del nombre. Se asume X activo.');
            activeAxis = 'x';
        end
    end
    
    fprintf('   -> Eje Activo Detectado: %s (Maniobra %s)\n', upper(activeAxis), r_T_str);

    % 2. CARGAR DATOS
    data = load(originalFile); 
    fieldNames = fieldnames(data);
    varName = fieldNames{1}; % 'fuzzyResults', etc.
    results = data.(varName);
    
    numSims = length(results);
    window_size = round(0.2 * numSims);
    
    % 3. APLICAR FIX (DESACOPLAMIENTO DE EJES INACTIVOS)
    rng('shuffle'); 
    
    % Preparamos índices para saber qué cambiar
    fixIxx = false; fixIyy = false; fixIzz = false;
    fixTx  = false; fixTy  = false; fixTz  = false;
    
    switch activeAxis
        case 'x'
            % Si movemos X -> Fix Y, Z
            fixIyy = true; fixIzz = true;
            fixTy  = true; fixTz  = true;
        case 'y'
            % Si movemos Y -> Fix X, Z
            fixIxx = true; fixIzz = true;
            fixTx  = true; fixTz  = true;
        case 'z'
            % Si movemos Z -> Fix X, Y
            fixIxx = true; fixIyy = true;
            fixTx  = true; fixTy  = true;
        otherwise
            warning('Ningún eje detectado activo o múltiple. No se aplicarán cambios.');
    end
    
    for i = 1:numSims
        % --- REGENERAR INERCIAS INACTIVAS ---
        if fixIxx
            sc = inertiaRange(1) + rand()*(inertiaRange(2)-inertiaRange(1));
            results(i).Ixx = sc * Ixx0;
        end
        if fixIyy
            sc = inertiaRange(1) + rand()*(inertiaRange(2)-inertiaRange(1));
            results(i).Iyy = sc * Iyy0;
        end
        if fixIzz
            sc = inertiaRange(1) + rand()*(inertiaRange(2)-inertiaRange(1));
            results(i).Izz = sc * Izz0;
        end
        
        % --- REGENERAR TORQUES INACTIVOS ---
        if fixTx
            sc = torqueRange(1) + rand()*(torqueRange(2)-torqueRange(1));
            results(i).TmaxX = sc * Tmax0(1);
        end
        if fixTy
            sc = torqueRange(1) + rand()*(torqueRange(2)-torqueRange(1));
            results(i).TmaxY = sc * Tmax0(2);
        end
        if fixTz
            sc = torqueRange(1) + rand()*(torqueRange(2)-torqueRange(1));
            results(i).TmaxZ = sc * Tmax0(3);
        end
    end
    
    % 4. CALCULAR MEDIAS MÓVILES (RE-ANALYSIS)
    % Creamos la estructura averagedResults desde cero con los datos nuevos
    averagedResults = struct();
    
    % Determinar título figura
    if contains(lower(varName), 'fuzzy'), figTitle = 'Fuzzy Controller';
    elseif contains(lower(varName), 'pid'), figTitle = 'PID Controller';
    elseif contains(lower(varName), 'hinf'), figTitle = 'Hinf Controller';
    else, figTitle = 'Controller';
    end
    
    % --- PLOTEO Y CÁLCULO DE MEDIAS (Tu código solicitado) ---
    fprintf('   -> Generando gráfica y recalcula medias...\n');
    
    f = figure('Name', [figTitle ' - Parameters vs Cost/Error - ' r_T_str ' deg']);
    
    for i = 1:6
        param = params{i};
        param_values = [results.(param)];  % Vector de valores (algunos nuevos, otros orig)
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
        
        % --- SUBPLOT COST ---
        subplot(2, 6, i);
        scatter([results.(params{i})], [results.cost], 10, 'b', 'filled'); hold on;
        scatter(sorted_param, mean_cost, 10, 'r', 'filled');
        ylabel('Cost');
        title(params{i}, 'Interpreter', 'none'); % Titulo param
        grid on; hold off;
        
        % --- SUBPLOT ERROR ---
        subplot(2, 6, i+6);
        scatter([results.(params{i})], [results.error], 10, 'b', 'filled'); hold on;
        scatter(sorted_param, mean_error, 10, 'r', 'filled');
        xlabel(params{i}, 'Interpreter', 'none');
        ylabel('Error');
        grid on; hold off;
    end
    
    sgtitle([figTitle ' - Parameters vs Cost/Error - ' r_T_str ' deg']);
    % Fix layout for consistent viewing on reopen (wide for 2x6 grid)
    set(gcf, 'Position', [100, 100, 1400, 700]);  % [left, bottom, width, height]
    
    
    % 5. GUARDAR DATOS (RAW y AVERAGED)
    
    % Nombres de archivo nuevos
    newResultsFile = fullfile(pathstr, [name '_FIXED' ext]);
    
    % Para el averaged, intentamos mantener la convención del usuario
    % Si el original era 'FuzzyResults...', el averaged suele ser 'AveragedFuzzyResults...'
    if startsWith(name, 'FuzzyResults')
        avgNameBase = strrep(name, 'FuzzyResults', 'AveragedFuzzyResults');
    elseif startsWith(name, 'PIDResults')
        avgNameBase = strrep(name, 'PIDResults', 'AveragedPIDResults');
    elseif startsWith(name, 'HinfResults')
        avgNameBase = strrep(name, 'HinfResults', 'AveragedHinfResults');
    else
        avgNameBase = ['Averaged_' name];
    end
    newAveragedFile = fullfile(pathstr, [avgNameBase '_FIXED' ext]);
    
    % Guardar Results (Brutos)
    eval([varName ' = results;']); % Asignar a variable con nombre original
    save(newResultsFile, varName);
    
    % Guardar Averaged (Medias)
    save(newAveragedFile, 'averagedResults');
    
    fprintf('   -> Datos guardados:\n      1) %s\n      2) %s\n', newResultsFile, newAveragedFile);
    
    % Guardar Figura
    figName = fullfile(pathstr, [name '_FIXED_ScatterParams']);
    savefig([figName '.fig']);
    
    close(f); 
end

fprintf('\n--- PROCESO COMPLETADO ---\n');