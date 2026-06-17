function K =  Kcalc_Hinf_Comb(weight_we, weight_wcmd, eps, delta, chi, K_cmd, w_point, Wmodel1, Wmodel2, Wmodel3, Wmodel4, I_values, Tmax_values, axis)

tdist = ureal('tdist', 10^-5, 'Percentage', 5);
selected_I = I_values(axis);
Tmax = Tmax_values(axis);

% State-space model (2D: q_ei, wi)
A = [0, 0.5; 0, 0]; % \dot{q_ei} = 0.5 * wi, \dot{wi} = 0
B = [0, 0; 1/selected_I, 1/selected_I]; % Inputs: [tdist, tau]
C = [1, 0; 0, 1];
D = [0, 0; 0, 0];
Astrobee_x = ss(A, B, C, D);
Astrobee_x.StateName = {['q_e', num2str(axis)], ['w', num2str(axis)]};
Astrobee_x.InputName = {['tdist_', num2str(axis)], ['tau_', num2str(axis)]};
Astrobee_x.OutputName = {['q_e', num2str(axis)], ['w', num2str(axis)]};

% Weighting functions
max_w_sat = Tmax / selected_I / 10;
alfa = (0.5 + 0.5*(1 + 8*chi^2)^0.5)^0.5;
Ms = (alfa*sqrt(alfa^2 + 4*chi^2))/(sqrt((1-alfa^2)^2 + (2*chi*alfa)^2));
We = (1/delta) * tf([1/Ms, weight_we*max_w_sat], [1, weight_we*max_w_sat*eps]);
Wu = (1/Tmax) * tf(1, 1) * 0.01;
% w_point = 3 * 0.009861;
Wcmd = tf(K_cmd, [1/(w_point/weight_wcmd), 1]);
Wd = tf(tdist, [1/max_w_sat, 1]);
% Wmodel = tf(0.05^2, [1, 2*1*0.05, 0.05^2]);
Wmodel = tf(Wmodel1, [Wmodel2, Wmodel3, Wmodel4]);

% Design setup
Wd.u = ['dist_', num2str(axis)]; Wd.y = ['tdist_', num2str(axis)];
Wu.u = ['tau_', num2str(axis)]; Wu.y = ['eu_', num2str(axis)];
Wcmd.u = ['ficmd_', num2str(axis)]; Wcmd.y = ['fir_', num2str(axis)];
We.u = ['fierr_', num2str(axis)]; We.y = ['efi_', num2str(axis)];
Wmodel.u = ['fir_', num2str(axis)]; Wmodel.y = ['fimod_', num2str(axis)];

sum1 = sumblk(['fierr_', num2str(axis), ' = fimod_', num2str(axis), ' - q_e', num2str(axis)]);
sum2 = sumblk(['fi_errk_', num2str(axis), ' = fir_', num2str(axis), ' - q_e', num2str(axis)]);

ICinputs = {['dist_', num2str(axis)], ['ficmd_', num2str(axis)], ['tau_', num2str(axis)]};
ICoutputs = {['eu_', num2str(axis)], ['efi_', num2str(axis)], ['fi_errk_', num2str(axis)]};
Astrobee_x_IC = connect(Astrobee_x(1,:), We, Wu, Wcmd, Wd, Wmodel, sum1, sum2, ICinputs, ICoutputs);

% H-infinity synthesis
opts = musynOptions('Display', 'off');
% opts = hinfsynOptions('Method','RIC','Display','off','RelTol',0.01);

try
    [K, ~, ~] = musyn(Astrobee_x_IC, 1, 1, opts);
    % [K, ~, ~] = hinfsyn(Astrobee_x_IC,1,1,opts);
catch ME
    K = ss(0, 0, 0, 0);
end
if isempty(K)
    K = ss(0, 0, 0, 0);
elseif any(isnan(K.A(:))) || any(isinf(K.A(:))) || size(K.A, 1) > 15 
    K = ss(0, 0, 0, 0);
    % warning('Invalid or oversized controller for axis %d', axis);
end

end