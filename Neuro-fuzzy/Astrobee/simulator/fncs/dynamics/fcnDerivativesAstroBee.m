% Nested function for computing derivatives
function [dydt, CONST] = fcnDerivativesAstroBee(t, y, CONST)
% Inputs: time t, state vector y (7x1), CONST structure
% Outputs: derivatives dydt (7x1)

% استخراج حالت‌ها به صورت ستونی
w = y(1:3); % Angular velocity (3x1)
q = y(4:7); % Quaternion (4x1)
I = CONST.Satellite.Inertia;

% محاسبه گشتاور کنترلی
[T, CONST] = fcnControlAstroBee(q', w', CONST); 
T = T(:); % اطمینان از ستونی بودن گشتاور (3x1)

% محاسبه مشتق سرعت زاویه‌ای (معادله اویلر)
% w_cross باید ستونی باشد
w_cross = cross(w, I * w); 
w_dot = I \ (T - w_cross); % (3x1)

% محاسبه مشتق کواترنیون
omega = [0,    -w(1), -w(2), -w(3);
         w(1),  0,     w(3), -w(2);
         w(2), -w(3),  0,     w(1);
         w(3),  w(2), -w(1),    0];
q_dot = 0.5 * omega * q; % (4x1)

% ترکیب مشتقات برای خروجی ODE (باید 7x1 باشد)
dydt = [w_dot; q_dot]; 

end