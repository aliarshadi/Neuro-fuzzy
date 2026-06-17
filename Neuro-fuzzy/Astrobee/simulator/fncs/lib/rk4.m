function [t, y, CONST] = rk4(ode_fun, tspan, y0, CONST)

% Integrate using manual Runge-Kutta 4th order (fixed step)
dt = CONST.Time.TimeStep; % Fixed time step
num_steps = floor((tspan(2) - tspan(1)) / dt) + 1;
t = linspace(tspan(1), tspan(1) + (num_steps-1)*dt, num_steps)';
y = zeros(num_steps, length(y0));
y(1, :) = y0';
[~, CONST] = fcnControlAstroBee(y(1, 4:7), y(1, 1:3), CONST);

for i = 1:num_steps-1
    ti = t(i);
    yi = y(i, :)';

    k1 = ode_fun(ti, yi, CONST);
    k2 = ode_fun(ti + dt/2, yi + (dt/2)*k1, CONST);
    k3 = ode_fun(ti + dt/2, yi + (dt/2)*k2, CONST);
    k4 = ode_fun(ti + dt, yi + dt*k3, CONST);

    y(i+1, :) = yi' + (dt/6)*(k1 + 2*k2 + 2*k3 + k4)';
    [~, CONST] = fcnControlAstroBee(y(i+1, 4:7), y(i+1, 1:3), CONST);

end