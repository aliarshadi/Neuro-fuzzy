% AstroBee Dynamics
function [CONST] = fcnDynamicsAstroBee(CONST)
% Main dynamics function to compute the evolution of AstroBee states
% Supports both ODE45 and manual Runge-Kutta 4th order (RK4) integration.

% State variables
tspan = [CONST.Time.Initial CONST.Time.Final];
wtemp = CONST.State.w_0; % Initial angular velocity
qtemp = CONST.State.q_0; % Initial quaternion

% Initial state vector
y0 = [wtemp'; qtemp'];

if strcmp(CONST.Integration.Method, 'ode45')
    % Integrate using ODE45 (variable step)
    options = CONST.Integration.opts;
    ode_fun = @(t, y) fcnDerivativesAstroBee(t, y, CONST);
    [t, y] = ode45(ode_fun, tspan, y0, options);

elseif strcmp(CONST.Integration.Method, 'rk4')
    ode_fun = @(t, y, CONST) fcnDerivativesAstroBee(t, y, CONST);
    [t, y, CONST] = rk4(ode_fun, tspan, y0, CONST);

else
    error('Unknown integration method: %s. Supported: ''ode45'' or ''rk4''.', CONST.Integration.Method);
end

% Store results in CONST
CONST.CurrentState.q_p = [CONST.CurrentState.q_p; y(:, 4:7)]; % Quaternions
CONST.CurrentState.a_p = [CONST.CurrentState.a_p; y(:, 1:3)]; % Angular velocities
CONST.Time.Total = [CONST.Time.Total; t];

clear global K_state

if strcmp(CONST.Integration.Method, 'ode45')

    % Compute control torques for all time steps    
    for i = 1:length(t)
        [~, CONST] = fcnControlAstroBee(CONST.CurrentState.q_p(i, :), CONST.CurrentState.a_p(i, :), CONST);
    end
else
end

end


