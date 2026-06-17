% Script to plot and compare Membership Functions of the 3 Fuzzy Controllers
clc; clear; close all;

% 1. Cargar los archivos FIS
fis_20deg = readfis('Ax1_Central_v1G.fis');
fis_90deg = readfis('Ax1_Central_v_90C.fis');
fis_hybrid = readfis('Ax1_Central_v229.fis');

% 2. Crear la figura principal
fig = figure('Name', 'Membership Function Hybridization Concept', ...
             'Units', 'centimeters', 'Position', [2, 2, 16, 18], ...
             'Color', 'w');

% Seleccionar qué entrada graficar y forzar ALTA RESOLUCION
input_index = 1; 
num_points = 2000; % Aumentamos drásticamente los puntos de evaluación

% 3. Subplot 1: Controlador Nominal de 20 grados
subplot(3, 1, 1);
plotmf(fis_20deg, 'input', input_index, num_points);
title('20-Degree Nominal FLC', 'FontSize', 12, 'FontWeight', 'bold');
xlabel(''); 
ylabel('Degree of Membership', 'FontSize', 10);
set(gca, 'FontSize', 10);
grid on;
% Aumentar el grosor de las líneas para mejor visibilidad en la presentación
lines1 = findobj(gca, 'Type', 'line');
set(lines1, 'LineWidth', 1.5);

% 4. Subplot 2: Controlador Nominal de 90 grados
subplot(3, 1, 2);
plotmf(fis_90deg, 'input', input_index, num_points);
title('90-Degree Nominal FLC', 'FontSize', 12, 'FontWeight', 'bold');
xlabel('');
ylabel('Degree of Membership', 'FontSize', 10);
set(gca, 'FontSize', 10);
grid on;
lines2 = findobj(gca, 'Type', 'line');
set(lines2, 'LineWidth', 1.5);

% 5. Subplot 3: Controlador Híbrido
subplot(3, 1, 3);
plotmf(fis_hybrid, 'input', input_index, num_points);
title('Hybrid FLC (Inner 20-deg + Outer 90-deg)', 'FontSize', 12, 'FontWeight', 'bold');
xlabel(fis_hybrid.Inputs(input_index).Name, 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Degree of Membership', 'FontSize', 10);
set(gca, 'FontSize', 10);
grid on;
lines3 = findobj(gca, 'Type', 'line');
set(lines3, 'LineWidth', 1.5);

% 6. Título global y ajustes
sgtitle('Membership Function Envelope Expansion', 'FontSize', 14, 'FontWeight', 'bold');

% 7. Guardar resultados
savefig('Fuzzy_MF_Hybridization_Concept.fig');
print('Fuzzy_MF_Hybridization_Concept.png', '-dpng', '-r300');