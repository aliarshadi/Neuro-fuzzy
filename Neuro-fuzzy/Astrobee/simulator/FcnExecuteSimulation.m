function [CONST] = fcnExecuteSimulation(CONST)

addpath(genpath('../simulator'));
[CONST] = fncInit();
[CONST] = fcnDynamicsAstroBee(CONST);

time =  CONST.Time.Total;
a_p =   CONST.CurrentState.a_p;
c_p =   CONST.CurrentState.c_p;
r_p =   CONST.CurrentState.r_p;
% q_p =   CONST.CurrentState.q_p;
% q_T =   CONST.State.q_T;
% maxT =  CONST.Satellite.MaxTorques;

% Plotting results
plotAnglesEvolution(time, r_p)      %Position
plotAngularVelocity(time, a_p)      %Velocity
plotTorquesEvolution(time, c_p)     %Torques
hold off

end




