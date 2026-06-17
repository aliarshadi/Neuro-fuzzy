clc; clear; close all;
% =========================================================================
% File: estimate_inertia_from_data.m   (standalone inertia estimator)
% =========================================================================
% estimate_inertia_from_data.m
load('AstroBee_estimation_results_20deg.mat', 't', 'omega', 'torque');

fprintf('============================================================\n');
fprintf('        Inertia Estimation from Maneuvers Data\n');
fprintf('============================================================\n\n');

%% Test Result
% Example placeholder data — replace with real values
% t      = (0:0.01:30)';
% N      = length(t);
% omega  = zeros(N,3);
% torque = zeros(N,3);
% 
% omega(:,1) = 0.05 * sin(0.4*t) + 0.02 * cos(1.1*t);
% omega(:,2) = 0.04 * sin(0.6*t + 0.5);
% omega(:,3) = 0.03 * cos(0.8*t - 1.2);
% 
% torque(:,1) = 0.002 * sin(0.9*t) + 0.001;
% torque(:,2) = 0.0015 * cos(1.2*t + 0.7);
% torque(:,3) = 0.001 * sin(0.7*t - 0.9);

% Real data example (uncomment and adapt):
% omega  = CONST.CurrentState.a_p;
% torque = CONST.CurrentState.c_p;
% t      = CONST.Time.Total;

%% Preprocessing – numerical differentiation to get angular acceleration α
dt = mean(diff(t));           % average time step
alpha = zeros(size(omega));

% Central difference (most accurate) in the middle
alpha(2:end-1,:) = (omega(3:end,:) - omega(1:end-2,:)) / (2*dt);

% Forward difference at beginning
alpha(1,:)   = (omega(2,:) - omega(1,:)) / dt;

% Backward difference at end
alpha(end,:) = (omega(end,:) - omega(end-1,:)) / dt;

skip = 1300;
N    = size(omega, 1);           % or length(t) if t is a column vector
idx  = (skip + 1) : (N - skip);

% Optional safety check
if N <= 2*skip
    error('Not enough points after skipping edges. Reduce skip or get longer simulation.');
end

t      = t(idx);
omega  = omega(idx, :);
alpha  = alpha(idx, :);
torque = torque(idx, :);

N = size(omega,1);
fprintf('Using %d time points after trimming.\n\n', N);

%% Build regression matrix A and right-hand side b
A = zeros(3*N, 3);
b = zeros(3*N, 1);

for i = 1:N
    wx = omega(i,1); wy = omega(i,2); wz = omega(i,3);
    ax = alpha(i,1); ay = alpha(i,2); az = alpha(i,3);
    Tx = torque(i,1); Ty = torque(i,2); Tz = torque(i,3);
    
    row = (i-1)*3 + 1;
    
    A(row,  :)   = [ax,     wy*wz,  -wy*wz]; 
    b(row)   = Tx;
    A(row+1,:)   = [-wz*wx, ay,      wz*wx];
    b(row+1) = Ty;
    A(row+2,:)   = [wx*wy,  -wx*wy,  az];
    b(row+2) = Tz;
end

%% Solve
I_est = A \ b;

fprintf('Estimated principal moments of inertia:\n');
fprintf('    Ix = %.6f  kg·m²\n', I_est(1));
fprintf('    Iy = %.6f  kg·m²\n', I_est(2));
fprintf('    Iz = %.6f  kg·m²\n\n', I_est(3));
fprintf('============================================================\n');





