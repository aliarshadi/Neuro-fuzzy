clearvars
clear
close all
clc

%% Setup
timeResources.initTime = tic;
addpath(genpath('../simulator'));
addpath(genpath('../optimizator'));
global currentProblem 
timeResources.initTime = toc(timeResources.initTime);

% for ii = 1:3
%% Load Optimization Problem
optimProblemName = 'AstroBee-hinf-Ax1-MOPSO_test';
% optimProblemName = ['AstroBee-fuzzy-Ax' num2str(ii) '-MOPSO_90C'];

optimProblem = load(['input/', optimProblemName]);
optimProblem = optimProblem.optimProblem;
save(['outputs/optimProblem/', optimProblemName], 'optimProblem');

%% Execute Optimization
timeResources.optimTime.fullOptim = tic;

singleOptim = tic;
currentProblem = optimProblem; % Single problem for now

% Run MOPSO
[x, fval, exitFlag, output, MopsoHistory] = currentProblem.optimFcn(...
    currentProblem.problem.objective, ...
    currentProblem.problem.nvars, ...
    currentProblem.problem.lb, ...
    currentProblem.problem.ub, ...
    currentProblem.problem.Options, ...
    currentProblem.axis);

% Store results
currentProblem.output.x = x;
currentProblem.output.fval = fval;
currentProblem.output.exitFlag = exitFlag;
currentProblem.output.output = output;
currentProblem.output.MopsoHistory = MopsoHistory;

optimProblem = currentProblem;
save(['outputs/optimProblem/', optimProblemName], 'optimProblem');

% timeResources.optimTime.singleOptim = toc(singleOptim);
% timeResources.optimTime.fullOptim = toc(timeResources.optimTime.fullOptim);

%% Graphics
currentProblem.plotFcn(optimProblem);

% end
