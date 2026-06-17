function [CONST]= fncInitOP()

% Function that performs the initialitation for AstroBee simulations

% Satellite properties
CONST.Satellite.MaxTorques = [0.089, 0.040, 0.048]; % Maximun torques por axis: Nm for [Z, Y, X]  axis
Ixx = 0.15342798829078674;
Iyy = 0.14271405339241028;
Izz = 0.16230276226997375;
CONST.Satellite.Inertia = [Ixx, 0, 0; 0, Iyy, 0; 0, 0, Izz];

% State variables
r_0 = deg2rad([0, 0, 0]);
CONST.State.r_0 = r_0;                        % Initial Euler angles (in degrees): [Initial yaw, Initial pitch, Initial roll]
q_0 = eul2quat([r_0(3), r_0(2), r_0(1)], 'ZYX');
CONST.State.q_0 = q_0;

r_T = deg2rad([180, 180, 180]);
CONST.State.r_T = r_T;                       % Desired Euler angles (in degrees): [Desired yaw, Desired pitch, Desired roll]
q_T = eul2quat([r_T(3), r_T(2), r_T(1)], 'ZYX');
CONST.State.q_T = q_T;
CONST.State.w_0 = [0, 0, 0];                        % Initial angular velocity (no initial motion): Angular velocity (rad/s)
CONST.State.c_0 = [0, 0, 0];                        % Initial control (no initial control), Torques (Nm)

% Current state variables
CONST.CurrentState.q_p = [];
CONST.CurrentState.a_p = [];
CONST.CurrentState.c_p = [];
CONST.CurrentState.error =      [];
CONST.CurrentState.deverror =   [];
CONST.CurrentState.T_controlF0= [];
CONST.CurrentState.q_err =      [];
CONST.Time.Total = [];

% Simulation time parameters
CONST.Time.Initial =    0;  % Initial time of the simulation
CONST.Time.Final   =   20;  % Final time of the simulation
CONST.Time.TimeStep= 0.01;  % Time step of the simulation
% CONST.Time.Total   = CONST.Time.Initial:CONST.Time.TimeStep:CONST.Time.Final; % Vector time for simulation

CONST.Integration.Method = 'rk4'; % 'rk4' 'ode45'
CONST.Integration.opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', 0.01);

%% Control parameters
CONST.Control.Config = 'fuzzy'; % 'fuzzy' 'pid' 'hinf'

% Fuzzy configuration
% به جای فایل قدیمی، فایل جدید را بارگذاری کن
% CONST.Control.Fuzzy.fis.fisX = readfis('Ax1_ISS_NeuroFuzzy.fis');
CONST.Control.Fuzzy.fis.fisX = readfis("fis/Ax1_Central_v_Comb01"); % Ax2_Central_vB
% برای محورهای Y و Z فعلاً همان قبلی‌ها بماند یا آن‌ها را هم آموزش بده
CONST.Control.Fuzzy.fis.fisY = readfis("fis/Ax2_Central_v_Comb01"); % Ax2_Central_vB
CONST.Control.Fuzzy.fis.fisZ = readfis("fis/Ax3_Central_v_Comb01"); % Ax3_Central_vB

% PID confguration
PID_x = load('-mat', 'PID/Ax1_Central_{pid}_idx55'); %MinCost %Central %MinError
PID_y = load('-mat', 'PID/Ax2_Central_{pid}_idx72');
PID_z = load('-mat', 'PID/Ax3_Central_{pid}_idx75');
CONST.Control.PID.values.Kp_rot = [PID_x.PID.Kp_rot, PID_y.PID.Kp_rot, PID_z.PID.Kp_rot];
CONST.Control.PID.values.Ki_rot = [PID_x.PID.Ki_rot, PID_y.PID.Ki_rot, PID_z.PID.Ki_rot];
CONST.Control.PID.values.Kd_rot = [PID_x.PID.Kd_rot, PID_y.PID.Kd_rot, PID_z.PID.Kd_rot];
CONST.Control.PID.IntegralError = [0; 0; 0];

% Hinf configuration
hinf.X = load('-mat', 'hinf/Ax1_Central_Comb01'); %MinCost %Central %MinError
hinf.Y = load('-mat', 'hinf/Ax2_Central_Comb01');
hinf.Z = load('-mat', 'hinf/Ax3_Central_Comb01');
axis_name = {'X', 'Y', 'Z'};

I_values = [Ixx, Iyy, Izz];
Tmax_values = CONST.Satellite.MaxTorques; % [0.089, 0.040, 0.048]
K_array = cell(1, 3); % Three single-axis controllers

for ii = 1:3
    axis_hinf = axis_name{ii};
    hinf_temp = hinf.(axis_hinf);

    weight_we   = hinf_temp.Hinf.weight_we;      % Weight for performance function We
    weight_wcmd = hinf_temp.Hinf.weight_wcmd;    % Weight for command function Wcmd
    eps         = hinf_temp.Hinf.eps;            % Parameter for We
    delta       = hinf_temp.Hinf.delta;          % Scaling factor for We
    chi         = hinf_temp.Hinf.chi;            % Damping ratio for We
    K_cmd       = hinf_temp.Hinf.K_cmd;          % Gain for Wcmd
    w_point     = hinf_temp.Hinf.w_point;
    Wmodel1     = hinf_temp.Hinf.Wmodel1;
    Wmodel2     = hinf_temp.Hinf.Wmodel2;
    Wmodel3     = hinf_temp.Hinf.Wmodel3;
    Wmodel4     = hinf_temp.Hinf.Wmodel4;

    K_temp = Kcalc_Hinf_Comb(weight_we, weight_wcmd, eps, delta, chi, K_cmd, ...
        w_point, Wmodel1, Wmodel2, Wmodel3, Wmodel4, I_values, Tmax_values, ii);
    K_array{ii} = K_temp;

end
CONST.Control.Hinf.K = K_array; % Single MIMO controller
end
