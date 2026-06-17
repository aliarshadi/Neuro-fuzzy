clc; clear; close all;

addpath(genpath('../simulator'));
[CONST] = fncInitOP();
CONST.Control.Config = 'fuzzy'; % 'fuzzy' 'pid' 'hinf'
CONST.Integration.Method = 'rk4'; % 'rk4' 'ode45'

%% Desired angles
% r_T = deg2rad([97.379470354263280, 10.612748123497450, 1.497499064963551e+02]);
r_T = deg2rad([20, 60, 50]);
CONST.State.r_T = r_T;
q_T = eul2quat([r_T(3), r_T(2), r_T(1)], 'ZYX')    % Initial quaternion: [qw, qx, qy, qz] , "XYZ"
CONST.State.q_T = q_T;

CONST.Control.Fuzzy.fis.fisX = readfis('Ax1_ISS_NeuroFuzzy.fis');
CONST.Control.Fuzzy.fis.fisY = readfis("fis/Ax2_Central_v_Comb01"); % Ax2_Central_vB
CONST.Control.Fuzzy.fis.fisZ = readfis("fis/Ax3_Central_v_Comb01"); % Ax3_Central_vB

% CONST.Satellite.Inertia = [0.166182912345270,0,0;0,0.171007674862370,0;0,0,0.085912101387869];
%% Simulation
[CONST] = fcnDynamicsAstroBee(CONST);
vers = sprintf('[%.0f,%.0f,%.0f]', rad2deg(r_T(1)), rad2deg(r_T(2)), rad2deg(r_T(3)));

%% Plotting results
% plotAnglesEvolution(CONST);      %Position
% plotAngularVelocity(CONST);      %Velocity
% plotTorquesEvolution(CONST);     %Torques
% plotQuaternionEvolution(CONST);
% plotQuaternionError(CONST);

plotSimulationResults(CONST)

% % Plot para cada eje por separado
% plotAxisSummary(CONST, 1);  % Eje X - Roll
% plotAxisSummary(CONST, 2);  % Eje Y - Pitch  
% plotAxisSummary(CONST, 3);  % Eje Z - Yaw

% %% Mapa de fases
% error = CONST.CurrentState.error;
% deverror = CONST.CurrentState.deverror;
% T_controlF0 = CONST.CurrentState.T_controlF0;
%
% fis_name = {'fisX', 'fisY','fisZ',};
%
% for ii = 1:3
%     obj = fis_name{ii};
% figure()
% opt = gensurfOptions;
% opt.NumGridPoints = [120 1200];
%
% gensurf(CONST.Control.Fuzzy.fis.(obj),opt);
% ylim([-2 2]);
% hold on
% plot3(error(:, ii), deverror(:, ii), T_controlF0(:, ii)+1, 'r', 'LineWidth', 3)
% xlabel('Error');
% ylabel('devError');
% zlabel('Output');
% hold off
%
% end

% %% Calculate Score
% q_p = CONST.CurrentState.q_p;
% c_p = CONST.CurrentState.c_p;
% q_e = CONST.CurrentState.q_err;
% Score = zeros(3,2);
% for jj = 1:3
%     axis = jj;
%     Score(jj,:) = rateFcnMC_Astrobee(CONST, axis);
% end
% error = sqrt(Score(1,1)^2 + Score(2,1)^2 + Score(3,1)^2)
% cost = sqrt(Score(1,2)^2 + Score(2,2)^2 + Score(3,2)^2)
