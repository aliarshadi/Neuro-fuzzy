function Cost = optimFcnGeneral_PAR(X, optimProblem_data) % <-- NUEVO ARGUMENTO

axis = optimProblem_data.axis;
controller = optimProblem_data.problem.controller;
CONST = fncInit();
t0 = 0; % s
t1 = 5; % s
t2 = 30; % s
rt = optimProblem_data.rt; % deg

Cost = [10, 10]; % Initial penalization

if strcmp(controller, 'fuzzy')
    %Previous Constraints Check
    if X(1)<=X(2) && X(2)<=X(3) && X(4)<=X(5) && X(5)<=X(6)
        CONST.Control.Config = 'fuzzy';
        fisX = CONST.Control.Fuzzy.fis.fisX;
        fisY = CONST.Control.Fuzzy.fis.fisY;
        fisZ = CONST.Control.Fuzzy.fis.fisZ;
        fis = [fisX, fisY, fisZ];
        fis_op = fis(axis);
        fis_op = fisChangeValues(fis_op, X);
        fis(axis) = fis_op;
        CONST.Control.Fuzzy.fis.fisX = fis(1);
        CONST.Control.Fuzzy.fis.fisY = fis(2);
        CONST.Control.Fuzzy.fis.fisZ = fis(3);
    else
        return; 
    end
elseif strcmp(controller, 'pid')
    CONST.Control.Config = 'pid';
    CONST.Control.PID.values.Kp_rot(axis) = X(1);
    CONST.Control.PID.values.Ki_rot(axis) = X(2);
    CONST.Control.PID.values.Kd_rot(axis) = X(3);
elseif strcmp(controller, 'hinf')
    CONST.Control.Config = 'hinf';
    I_values = diag(CONST.Satellite.Inertia); 
    Tmax_values = CONST.Satellite.MaxTorques; 
    for ii = 1:3
        K_temp = Kcalc_Hinf(X(1), X(2), X(3), X(4), X(5), X(6), I_values, Tmax_values, ii);
        CONST.Control.Hinf.K{ii} = K_temp;
    end
else
    return; 
end

% Execute sim with maneuver at t=5s
CONST = runSimulation(CONST, axis, rt, t0, t1, t2);

% Rate results pasándole el optimProblem_data
Cost = optimProblem_data.rateFcn(CONST, optimProblem_data);
end