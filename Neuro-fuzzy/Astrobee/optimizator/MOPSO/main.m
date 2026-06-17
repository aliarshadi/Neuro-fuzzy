%
% Copyright (c) 2015, Mostapha Kalami Heris & Yarpiz (www.yarpiz.com)
% All rights reserved. Please read the "LICENSE" file for license terms.
%
% Project Code: YPEA121
% Project Title: Multi-Objective Particle Swarm Optimization (MOPSO)
% Publisher: Yarpiz (www.yarpiz.com)
% 
% Developer: Mostapha Kalami Heris (Member of Yarpiz Team)
% 
% Cite as:
% Mostapha Kalami Heris, Multi-Objective PSO in MATLAB (URL: https://yarpiz.com/59/ypea121-mopso), Yarpiz, 2015.
% 
% Contact Info: sm.kalami@gmail.com, info@yarpiz.com
%
clc;
clear all;
close all;

addpath(genpath('../MOPSO'))
%%

problem.Options = struct('MaxIterations',1000,'MaxStallIterations',10,...
        'MaxStallTime', Inf, 'MaxTime', Inf,...
        'ObjectiveLimit', -Inf,'PersonalLearningCoefficient', 1.59,...
        'GlobalLearningCoefficient', 1.39,'SwarmSize',200,...
        'RepSize',100,'w', 0.5,'wdamp', 0.99, 'nGrid',7,...
        'InflationRate', 0.1, 'LeaderSelectionPressure', 2,...
        'DeletionSelectionPressure', 2, 'MutationRate', 0.1,...
        'FunctionTolerance', 1e-6);

% fun = @TestFcn1;
fun = @(x) ZDT(x);
nvars = 3;
       
lb = zeros(1,nvars);          % Lower Bound of Variables. Defined as a row vector!
ub = zeros(1,nvars);          % Upper Bound of Variables

lb(:) = -5;
ub(:) = 5;

[x,fval,exitFlag,output] = mopso_modified(fun, nvars, lb, ub, problem.Options);

