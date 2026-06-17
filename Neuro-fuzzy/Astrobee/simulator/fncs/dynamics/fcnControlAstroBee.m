% Control Function for AstroBee
function [T_controlF, CONST] = fcnControlAstroBee(q, w, CONST)

% global K_state

dt  = CONST.Time.TimeStep;  % Time step of the simulation
q_T =           CONST.State.q_T;
fis =           CONST.Control.Fuzzy.fis;
pid =           CONST.Control.PID.values;
max_torques =   CONST.Satellite.MaxTorques;
controller  =   CONST.Control.Config;
intError    =   CONST.Control.PID.IntegralError;
fis = [fis.fisX, fis.fisY, fis.fisZ];
T_controlF0 = zeros(1, 3);
T_controlF = zeros(1, 3);

% % new version
q_e = quatmultiply(quatinv(q), q_T);
% Ensure shortest path
if q_e(1) < 0.0
    q_e = -q_e;
end
error = q_e(2:4);
wd=0;
devError =wd-w;


%% Fuzzy control
if strcmp(controller, 'fuzzy')
    error = round(error, 6);
    devError = round(devError, 6);

    % استخراج خروجی‌های عصبی-فازی یا فازی معمولی
    T_controlF0(1) = evalfis(fis(1), [error(1), devError(1)]);
    T_controlF0(2) = evalfis(fis(2), [error(2), devError(2)]);
    T_controlF0(3) = evalfis(fis(3), [error(3), devError(3)]);
    
    T_controlF = T_controlF0 .* max_torques;

% --- دقت کنید که در اینجا نباید end باشد ---
    
elseif strcmp(controller, 'pid')
    intError0 = intError(:,end) + error * dt; 

    T_controlF0(1) = pid.Kp_rot(1) * error(1) + pid.Ki_rot(1) * intError0(1) + pid.Kd_rot(1) * devError(1);
    T_controlF0(2) = pid.Kp_rot(2) * error(2) + pid.Ki_rot(2) * intError0(2) + pid.Kd_rot(2) * devError(2);
    T_controlF0(3) = pid.Kp_rot(3) * error(3) + pid.Ki_rot(3) * intError0(3) + pid.Kd_rot(3) * devError(3);
    
    T_controlF = max(min(T_controlF0, max_torques), -max_torques);
    CONST.Control.PID.IntegralError = [CONST.Control.PID.IntegralError, intError0];

elseif strcmp(controller, 'hinf')
    K_array = CONST.Control.Hinf.K; 

    if ~isfield(CONST.Control.Hinf, 'K_state') || isempty(CONST.Control.Hinf.K_state)
        CONST.Control.Hinf.K_state = cell(1, 3);
        for i = 1:3
            CONST.Control.Hinf.K_state{i} = zeros(size(K_array{i}.A, 1), 1);
        end
    end

    for i = 1:3
        K = K_array{i};
        u = error(i);
        T_axis = K.C * CONST.Control.Hinf.K_state{i} + K.D * u;
        CONST.Control.Hinf.K_state{i} = CONST.Control.Hinf.K_state{i} + dt * (K.A * CONST.Control.Hinf.K_state{i} + K.B * u);
        T_controlF(i) = T_axis;
    end
T_controlF = max(min(T_controlF, max_torques), -max_torques);

elseif strcmp(controller, 'neurofuzzy')
    nfm = CONST.Control.NeuroFuzzy.model;     % {modelX, modelY, modelZ}
    error    = round(error,    6);
    devError = round(devError, 6);
    T_controlF0(1) = nfEval(nfm{1}, error(1), devError(1));
    T_controlF0(2) = nfEval(nfm{2}, error(2), devError(2));
    T_controlF0(3) = nfEval(nfm{3}, error(3), devError(3));
    T_controlF = T_controlF0 .* max_torques;
    

end % این تنها end برای کل بلوک شرطی کنترلرهاست

CONST.CurrentState.error =          [CONST.CurrentState.error; error'];
CONST.CurrentState.deverror =       [CONST.CurrentState.deverror; devError];
CONST.CurrentState.T_controlF0 =    [CONST.CurrentState.T_controlF0; T_controlF0];
CONST.CurrentState.q_err =          [CONST.CurrentState.q_err; q_e'];
CONST.CurrentState.c_p = [CONST.CurrentState.c_p; T_controlF(:)'];

end




