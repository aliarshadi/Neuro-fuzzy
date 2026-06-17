% Monte Carlo Averaged Results Comparison for Satellite Controllers
% Compares Inertia, Max Torque, and Maneuver Angles vs Cost/Error
% Layout: 2 Rows (Cost, Error) x 9 Columns (Parameters)
clc; clear; close all;
addpath(genpath('fnc'));

% 1. DEFINICIÓN DE ARCHIVOS 
range = 'Central'; %MinCost MinError Central
% vers = '3AxisAngle_5ksims_60s';
vers = ['3Axis90deg_PC_01' range];

% vers02 = '3Axis50deg_5ksims_60s_MinCost';
% files = {
%     ['outputs/AveragedPID_' vers '.mat'], 'averagedResults', 'PID';
%     ['outputs/AveragedFuzzy_' vers '.mat'],   'averagedResults', 'Fuzzy';
%     ['outputs/AveragedHinf_' vers '.mat'], 'averagedResults', 'Hinf'; 
%     % ['outputs/AveragedFuzzy_' vers '_CentralM_v2090.mat'],  'averagedResults', 'FuzzyHybrid';
%     };

% files = {
%     ['outputs/data/AveragedPID_3Axis90deg_5ksims_60s_Central_02.mat'], 'averagedResults', 'PID';
%     % ['outputs/data/AveragedFuzzy_3Axis90deg_5ksims_60s_Central_02.mat'],   'averagedResults', 'Fuzzy';
%     % ['outputs/data/AveragedHinf_3Axis90deg_5ksims_60s_CentralM.mat'], 'averagedResults', 'Hinf'; 
%     % ['outputs/data/AveragedFuzzy_3AxisAngle_5ksims_60s_CentralM_v2090.mat'],  'averagedResults', 'FuzzyMod2090';
%     % ['outputs/data/AveragedFuzzy_3Axis90deg_5ksims_60s_CentralMod_259.mat'],  'averagedResults', 'FuzzyMod259';
%     ['outputs/data/AveragedFuzzy_3Axis90deg_5ksims_60s_Central_Comb.mat'],  'averagedResults', 'FuzzyComb01';
%     % ['outputs/data/AveragedFuzzy_3Axis50Angle_Comb03.mat'],  'averagedResults', 'FuzzyComb03';
%     };

files = {
    ['outputs/data/AveragedPID_3AxisAngle_5ksims_60s.mat'], 'averagedResults', 'PID';
    % ['outputs/data/AveragedPID_3Axis50deg_5ksims_60s_Central_Comb.mat'], 'averagedResults', 'PIDComb';
    % ['outputs/data/AveragedFuzzy_3AxisAngle_5ksims_60s.mat'],  'averagedResults', 'Fuzzy';
    % ['outputs/data/AveragedHinf_3AxisAngle_5ksims_60s.mat'],  'averagedResults', 'Hinf';
    ['outputs/data/AveragedFuzzy_3AxisAngle_5ksims_60s_CentralM_v2090.mat'],  'averagedResults', 'Fuzzy299';
    % ['outputs/data/AveragedFuzzy_3Axis50deg_5ksims_60s_Central_Mod229.mat'],  'averagedResults', 'Fuzzy229';
    ['outputs/data/AveragedFuzzy_3Axis50deg_5ksims_60s_Central_Comb.mat'],  'averagedResults', 'FuzzyComb01';
    ['outputs/data/AveragedFuzzy_3Axis50Angle_Comb03.mat'],  'averagedResults', 'FuzzyComb03';    
    };
controllers = files(:, 3); % Extrae nombres automáticamente de la lista anterior

% 2. LISTA DE PARÁMETROS
params = { ...
    'Ixx', 'Iyy', 'Izz', ...                  % Inercias
    'TmaxX', 'TmaxY', 'TmaxZ', ...            % Pares Máximos
    'AngleRoll', 'AnglePitch', 'AngleYaw'};   % Ángulos de Maniobra

% Etiquetas para los ejes X
paramLabels = { ...
    'I_{xx}', 'I_{yy}', 'I_{zz}', ...
    'T_{max,X}', 'T_{max,Y}', 'T_{max,Z}', ...
    'Roll (\circ)', 'Pitch (\circ)', 'Yaw (\circ)'};

outputs = {'_meanCost', '_meanError'}; % Sufijos de los campos promediados
outputLabels = {'Mean Cost', 'Mean Error'};

% Cargar datos
averagedData = struct();
for k = 1:size(files, 1)
    fileName = files{k, 1};
    varName = files{k, 2};
    ctrlName = files{k, 3};
    if exist(fileName, 'file')
        tempData = load(fileName, varName);
        averagedData.(ctrlName) = tempData.(varName);
    else
        warning('Archivo no encontrado: %s', fileName);
    end
end

%% GENERAR FIGURA DE COMPARACIÓN
numParams = length(params); 
figure('Name', 'Monte Carlo Averaged Controllers Comparison - All Parameters');
sgtitle(['Controllers Comparison: Inertia, Torque & Angles vs. Cost/Error. Version: ' range]);

% Ajustar tamaño
% [left, bottom, width, height]
set(gcf, 'Position', [50, 100, 1800, 600]); 

subplotIdx = 1;

for oIdx = 1:length(outputs)
    out_suffix = outputs{oIdx};
    yLabelStr = outputLabels{oIdx};
    
    for pIdx = 1:numParams
        param = params{pIdx};
        
        % Crear subplot (2 filas, 9 columnas)
        subplot(2, numParams, subplotIdx);
        hold on; grid on; box on;
        
        % Solo poner label Y en la primera columna para ahorrar espacio
        if pIdx == 1
            ylabel(yLabelStr, 'FontWeight', 'bold');
        end
        
        % Solo poner label X en la fila de abajo (Error)
        if oIdx == 2
            xlabel(paramLabels{pIdx});
        else
            title(paramLabels{pIdx}); % Poner título arriba
        end
        
        legendEntries = {};
        
        % Loop por controladores
        for i = 1:length(controllers)
            ctrlName = controllers{i};
            
            if isfield(averagedData, ctrlName)
                avgData = averagedData.(ctrlName);
                fieldName = [param out_suffix];
                
                if isfield(avgData, fieldName)
                    % Cargar datos rojos: [param_val, metric_mean]
                    red_data = avgData.(fieldName);
                    
                    % Graficar
                    p = scatter(red_data(:,1), red_data(:,2), 3, 'filled', 'MarkerEdgeColor', 'none');
                    % Opcional: añadir línea suave conectando puntos
                    % plot(red_data(:,1), red_data(:,2), 'LineWidth', 1);
                    
                    legendEntries{end+1} = ctrlName;
                end
            end
        end
        
        % Leyenda solo en el primer subplot para no tapar datos
        if subplotIdx == 1
            lgd = legend(legendEntries, 'Orientation', 'vertical', 'Location', 'best');
            lgd.FontSize = 8;
        end
        
        subplotIdx = subplotIdx + 1;
    end
end

% %% GUARDAR RESULTADOS
% filename = ['outputs/ControllersCompare/Compare_AllParams_' vers];
% 
% savefig([filename '.fig']);
% saveas(gcf, [filename '.png']);
% disp(['Comparativa guardada en: ' filename]);
% save([filename '.mat'], 'averagedData');