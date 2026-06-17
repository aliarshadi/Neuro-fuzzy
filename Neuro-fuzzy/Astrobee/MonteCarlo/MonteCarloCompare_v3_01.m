% Monte Carlo Averaged Results Comparison for Satellite Controllers
% Compares Inertia, Max Torque, and Maneuver Angles vs Cost/Error
% Layout: 2 Rows (Cost, Error) x 9 Columns (Parameters)
clc; clear; close all;
addpath(genpath('fnc'));

% 1. DEFINICIÓN DE ARCHIVOS 
range = 'Central'; %MinCost MinError Central
vers = ['3Axis50degPcFcFcFc_03' range];
% 
% files = {
    % ['outputs/data/AveragedPID_3Axis50Angle_Comb01C.mat'], 'averagedResults', 'PIDComb01D';
    % ['outputs/data/AveragedPID_3Axis50deg_5ksims_60s_Central_Comb.mat'], 'averagedResults', 'PIDComb';
    % ['outputs/data/AveragedFuzzy_3AxisAngle_5ksims_60s.mat'],  'averagedResults', 'Fuzzyv0';
    % ['outputs/data/AveragedHinf_3Axis90deg_5ksims_60s_CentralM.mat'],  'averagedResults', 'Hinf';
    % ['outputs/data/AveragedFuzzy_3Axis90deg_5ksims_60s_Central00.mat'],  'averagedResults', 'Fuzzy90';
    % ['outputs/data/AveragedFuzzy_3Axis50deg_5ksims_60s_Central_Mod229.mat'],  'averagedResults', 'Fuzzy229';
    % ['outputs/data/AveragedFuzzy_3Axis50Angle_Comb01B.mat'],  'averagedResults', 'FuzzyComb01B';
    % ['outputs/data/AveragedFuzzy_3Axis50Angle_Comb03.mat'],  'averagedResults', 'FuzzyComb0390';
    % ['outputs/data/AveragedFuzzy_3Axis90Angle_Comb04.mat'],  'averagedResults', 'FuzzyComb0490';

    % };

files = {
    % ['outputs/data/AveragedPID_3AxisAngle_5ksims_60s.mat'], 'averagedResults', 'PID';
    % ['outputs/data/AveragedPID_3Axis50Angle_Comb01_v0.mat'], 'averagedResults', 'PIDComb01v0';
    ['outputs/data/AveragedPID_3Axis50Angle_Comb01_idx62.mat'],  'averagedResults', 'PIDComb01idx62';
    % ['outputs/data/AveragedPID_3Axis50Angle_Comb01_idx86.mat'],  'averagedResults', 'PIDComb01idx86';
%     % ['outputs/data/AveragedFuzzy_3AxisAngle_5ksims_60s.mat'],  'averagedResults', 'Fuzzy';
%     % ['outputs/data/AveragedHinf_3AxisAngle_5ksims_60s.mat'],  'averagedResults', 'Hinf';
%     % ['outputs/data/AveragedFuzzy_3AxisAngle_5ksims_60s_CentralM_v2090.mat'],  'averagedResults', 'Fuzzy299';
%     % % ['outputs/data/AveragedFuzzy_3Axis50deg_5ksims_60s_Central_Mod229.mat'],  'averagedResults', 'Fuzzy229';
    ['outputs/data/AveragedFuzzy_3Axis50Angle_Comb01_v0.mat'],  'averagedResults', 'FuzzyComb01v0';
    ['outputs/data/AveragedFuzzy_3Axis50Angle_Comb03.mat'],  'averagedResults', 'FuzzyComb03';
    ['outputs/data/AveragedFuzzy_3Axis90Angle_Comb04.mat'],  'averagedResults', 'FuzzyComb04';
%     ['outputs/data/AveragedFuzzy_3Axis50Angle_Comb03.mat'],  'averagedResults', 'FuzzyCombNew';
    };


controllers = files(:, 3); 

% 2. LISTA DE PARÁMETROS
params = { ...
    'Ixx', 'Iyy', 'Izz', ...                  
    'TmaxX', 'TmaxY', 'TmaxZ', ...            
    'AngleRoll', 'AnglePitch', 'AngleYaw'};   

paramLabels = { ...
    'I_{xx}', 'I_{yy}', 'I_{zz}', ...
    'T_{max,X}', 'T_{max,Y}', 'T_{max,Z}', ...
    'Roll (\circ)', 'Pitch (\circ)', 'Yaw (\circ)'};

outputs = {'_meanCost', '_meanError'}; 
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
sgtitle(['Controllers Comparison: Expected Operational Zones. Version: ' range]);

set(gcf, 'Position', [50, 100, 1800, 600]); 

subplotIdx = 1;

for oIdx = 1:length(outputs)
    out_suffix = outputs{oIdx};
    yLabelStr = outputLabels{oIdx};
    
    for pIdx = 1:numParams
        param = params{pIdx};
        
        subplot(2, numParams, subplotIdx);
        hold on; grid on; box on;
        
        if pIdx == 1
            ylabel(yLabelStr, 'FontWeight', 'bold');
        end
        
        if oIdx == 2
            xlabel(paramLabels{pIdx});
        else
            title(paramLabels{pIdx});
        end
        
        legendEntries = {};
        
        for i = 1:length(controllers)
            ctrlName = controllers{i};
            if isfield(averagedData, ctrlName)
                avgData = averagedData.(ctrlName);
                fieldName = [param out_suffix];
                
                if isfield(avgData, fieldName)
                    red_data = avgData.(fieldName);
                    scatter(red_data(:,1), red_data(:,2), 3, 'filled', 'MarkerEdgeColor', 'none');
                    legendEntries{end+1} = ctrlName;
                end
            end
        end
        
        % --- ZONAS DE OPERACIÓN ESPERADAS ---
        y_limits = ylim;
        x_limits = xlim;
        
        if contains(param, 'I') 
            center_val = mean(x_limits);
            xline(center_val, '--k', 'Nominal', 'LabelVerticalAlignment', 'bottom', 'LineWidth', 1.5, 'LabelOrientation', 'horizontal', 'FontSize', 8);
            
        elseif contains(param, 'Tmax') 
            nominal_val = x_limits(1) + 0.90 * (x_limits(2) - x_limits(1));
            xline(nominal_val, '--k', 'Nominal', 'LabelVerticalAlignment', 'bottom', 'LineWidth', 1.5, 'LabelOrientation', 'horizontal', 'FontSize', 8);
            
        elseif contains(param, 'Angle') 
            xline(-40, '--k', 'LineWidth', 1.2);
            xline(40, '--k', 'LineWidth', 1.2);
            patch([-40, 40, 40, -40], [y_limits(1), y_limits(1), y_limits(2), y_limits(2)], ...
                  'k', 'FaceAlpha', 0.05, 'EdgeColor', 'none');
            text(0, y_limits(2) - 0.05*(y_limits(2)-y_limits(1)), 'Expected Op. Zone', ...
                'HorizontalAlignment', 'center', 'FontSize', 8, 'FontWeight', 'bold');
        end
        % ------------------------------------
        
        if subplotIdx == 1
            lgd = legend(legendEntries, 'Orientation', 'vertical', 'Location', 'best');
            lgd.FontSize = 8;
        end
        
        subplotIdx = subplotIdx + 1;
    end
end

%% GUARDAR RESULTADOS
filename = ['outputs/ControllersCompare/Compare_AllParams_' vers];
savefig([filename '.fig']);
saveas(gcf, [filename '.png']);
disp(['Comparativa guardada en: ' filename]);