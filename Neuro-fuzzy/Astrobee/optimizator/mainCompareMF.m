%% Código para comparar límites de MF en archivos .fis
clear; clc; close all;
addpath(genpath('../optimizator'))
addpath(genpath('../simulator'))

fisX_20 = readfis("fis/Ax1_Central_v1G"); % Ax1_Central_vB
fisY_20 = readfis("fis/Ax2_Central_v1G"); % Ax2_Central_vB
fisZ_20 = readfis("fis/Ax3_Central_v2G"); % Ax3_Central_vB

fisX_180 = readfis("fis/Ax1_Central_v3G"); % Ax1_Central_vB
fisY_180 = readfis("fis/Ax2_Central_v3G"); % Ax2_Central_vB
fisZ_180 = readfis("fis/Ax3_Central_v3G"); % Ax3_Central_vB

plotMembershipFunction(fisX_20, fisY_20, fisZ_20)
hold on
plotMembershipFunction(fisX_180, fisY_180, fisZ_180)

