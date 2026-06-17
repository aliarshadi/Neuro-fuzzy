%% runNeuroFuzzyProject.m
%  ====================================================================
%  ONE-CLICK master script. Press the green RUN button.
%  It runs the whole neuro-fuzzy pipeline in order:
%     1) collect training data (PID teacher)   for axes X, Y, Z
%     2) train one neuro-fuzzy network per axis
%     3) compare PID vs your Fuzzy vs Neuro-Fuzzy
%
%  EDIT ONLY THE SETTINGS BLOCK BELOW. Nothing else.
%  ====================================================================
clc; clear; close all;

%% ----------------------- SETTINGS (edit here) -----------------------
NUM_SIMS   = 100;            % simulations per axis for data collection
                            %   -> use 20 for a quick first test, 150 for final
TARGET_DEG = [20 60 50];    % comparison target [yaw pitch roll] in degrees
DO_COLLECT = true;          % set false to skip data collection (reuse old data)
DO_TRAIN   = true;          % set false to skip training (reuse trained models)
DO_COMPARE = true;          % set false to skip the comparison
% --------------------------------------------------------------------

%% --- make sure MATLAB can find every simulator + neurofuzzy file ---
thisFile = mfilename('fullpath');
thisDir  = fileparts(thisFile);                 % .../simulator/fncs/neurofuzzy
simDir   = fileparts(fileparts(thisDir));       % .../simulator
addpath(genpath(simDir));
cd(simDir);   % so relative paths like inputs/neurofuzzy work
fprintf('Working folder: %s\n', simDir);

%% --- pick the same init function your real pipeline uses ---
if exist('fncInitOP','file') == 2
    initFcn = @fncInitOP;
    fprintf('Using fncInitOP (matches your main script).\n');
else
    initFcn = @fncInit;
    fprintf('Using fncInit.\n');
end

%% --- STEP 1: collect data for all 3 axes ---
if DO_COLLECT
    fprintf('\n===== STEP 1: COLLECTING DATA =====\n');
    for ax = 1:3
        nfCreateDataset(ax, NUM_SIMS, [], initFcn);
    end
end

%% --- STEP 2: train one network per axis ---
if DO_TRAIN
    fprintf('\n===== STEP 2: TRAINING =====\n');
    for ax = 1:3
        nfTrainAxis(ax);
    end
end

%% --- STEP 3: compare the three controllers ---
if DO_COMPARE
    fprintf('\n===== STEP 3: COMPARISON =====\n');
    nfCompareControllers(TARGET_DEG, initFcn);
end

fprintf('\nAll done.\n');
