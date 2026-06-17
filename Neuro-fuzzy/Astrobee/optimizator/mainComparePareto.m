%% Comparing Pareto Fronts obtained in a specific optimization problem with different algorithms
%%% Author: Ramon Albareda Montenegro
%%% Change current folder to this script

%% 3 ALGORITHMS COMPARISON (Graphical Representation, Single Problem metrics and Double Problem metrics)
%close all;
clear all; clc;
format long
%%% Libraries paths being used within this main.
addpath(genpath('../optimizator'))
addpath(genpath('../simulator'))

% optimProblem1 = load(['outputs/results/','AstroBee-fuzzy-Ax1-MOPSO_Comb05.mat']);
% optimProblem1 = optimProblem1.currentProblem;
% 
% optimProblem2 = load(['outputs/results/','AstroBee-fuzzy-Ax1-MOPSO_Comb04.mat']);
% optimProblem2 = optimProblem2.currentProblem;

% optimProblem3 = load(['outputs/optimProblem/','AstroBee-hinf-Ax2-MOPSO_20C2.mat']);
% optimProblem3 = optimProblem3.optimProblem;

optimProblem1 = load(['outputs/results/','AstroBee-pid-Ax1-MOPSO_Comb_01.mat']);
optimProblem1 = optimProblem1.optimProblem;
optimProblem2 = load(['outputs/results/','AstroBee-fuzzy-Ax1-MOPSO_Combdeg_par00.mat']);
optimProblem2 = optimProblem2.optimProblem;

centralIndices = {99, 52}; % Ajusta según tus cálculos
minCostIndices = {37, 42};
minErrorIndices= {28, 10};


%% Graphics
% GetMultipleParetoPlotIdx(optimProblem1, optimProblem2, [], ...
%     centralIndices, minErrorIndices, minCostIndices)

GetMultipleParetoPlot(optimProblem1, optimProblem2)




