function Cost = optimFcnGeneral_Comb_PAR(X, optimProblem_data)

axis        = optimProblem_data.axis;
controller  = optimProblem_data.problem.controller;
nvars       = optimProblem_data.problem.nvars;
t0 = 0;  % [s]
t1 = 5;  % [s]
t2 = 30; % [s]

% --- 1. CHROMOSOME REPAIR MECHANISM ---
% Instead of penalizing with [10,10], we force the geometric constraints
% by sorting the variables. This ensures trapezoids are always valid.
if strcmp(controller, 'fuzzy')
    switch nvars
        case 6
            X_error = sort(X(1:3));      % Input 1 limits must be strictly increasing
            X_dev   = sort(X(4:6));      % Input 2 limits must be strictly increasing
        case 12
            X_error = sort(X(1:6));       % Input 1 limits must be strictly increasing
            X_dev   = sort(X(7:12));      % Input 2 limits must be strictly increasing
    end
    X_safe  = [X_error, X_dev];   % Rebuild the safe chromosome
end

% --- 2. MULTI-SCENARIO DEFINITION & WEIGHTS ---
angles  = [5, 20, 40, 90];       % Maneuver cases in degrees
weights = [1.0, 1.0, 1.0, 1.0];  % Weights for each operational point
weights = weights / sum(weights);% Normalize weights

AggregatedCost = [0, 0];

% --- 3. MULTI-SCENARIO EVALUATION LOOP ---
for i = 1:length(angles)
    rt = angles(i);

    CONST = fncInitOP();

    % Apply the chromosome X to the controller
    if strcmp(controller, 'fuzzy')
        CONST.Control.Config = 'fuzzy';
        fisX = CONST.Control.Fuzzy.fis.fisX;
        fisY = CONST.Control.Fuzzy.fis.fisY;
        fisZ = CONST.Control.Fuzzy.fis.fisZ;
        fis = [fisX, fisY, fisZ];
        fis_op = fis(axis);

        switch nvars
            case 6
                fis_op = fisChangeValues_v0(fis_op, X_safe);    %  6 inputs
            case 12
                fis_op = fisChangeValues(fis_op, X_safe);     % 12 inputs
        end

        fis(axis) = fis_op;
        CONST.Control.Fuzzy.fis.fisX = fis(1);
        CONST.Control.Fuzzy.fis.fisY = fis(2);
        CONST.Control.Fuzzy.fis.fisZ = fis(3);

    elseif strcmp(controller, 'pid')
        CONST.Control.Config = 'pid';
        CONST.Control.PID.values.Kp_rot(axis) = X(1);
        CONST.Control.PID.values.Ki_rot(axis) = X(2);
        CONST.Control.PID.values.Kd_rot(axis) = X(3);

    else
        % H_inf Config
        CONST.Control.Config = 'hinf';
        I_values = diag(CONST.Satellite.Inertia); % [Ixx, Iyy, Izz]
        Tmax_values = CONST.Satellite.MaxTorques; % [0.089, 0.040, 0.048]
        for ii = 1:3
            K_temp = Kcalc_Hinf_Comb(X(1), X(2), X(3), X(4), X(5), X(6), X(7), X(8), I_values, Tmax_values, ii);
            CONST.Control.Hinf.K{ii} = K_temp;
        end
    end

    % Execute simulation for the current angle
    CONST = runSimulation(CONST, axis, rt, t0, t1, t2);

    % Get the cost from the rate function
    optimProblem_data.current_rt = rt;
    currentCost = optimProblem_data.rateFcn(CONST, optimProblem_data);

    % Aggregate the cost
    AggregatedCost = AggregatedCost + weights(i) * currentCost;
end

Cost = AggregatedCost;

end