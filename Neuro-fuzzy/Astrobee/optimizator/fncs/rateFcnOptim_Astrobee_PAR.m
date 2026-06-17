function Cost = rateFcnOptim_Astrobee_PAR(CONST, optimProblem_data)

axis    = optimProblem_data.axis;
t       = CONST.Time.Total;
q_error = CONST.CurrentState.q_err;
c_p     = CONST.CurrentState.c_p;
MaxTorques = CONST.Satellite.MaxTorques;

% --- 1. REFERENCE SCORE CALCULATION ---
minTimeManeuver = 5; % [s]
maxTimeManeuver = 5.0 * minTimeManeuver; % [s]

if isfield(optimProblem_data, 'current_rt')
    ref_angle = optimProblem_data.current_rt;
else
    ref_angle = 10.0; % Safety fallback
end

totalCostRef  = minTimeManeuver;
totalErrorRef = maxTimeManeuver * sin(deg2rad(ref_angle)) * 0.5; 

% --- 2. SIGNAL EXTRACTION ---
errorSignal = abs(q_error(:, axis+1));
costSignal  = abs(c_p(:,axis)) / MaxTorques(axis);

maneuver_idx       = t > 4.99;
firstManeuverError = trapz(t(maneuver_idx), errorSignal(maneuver_idx));  
firstManeuverCost  = trapz(t(maneuver_idx), costSignal(maneuver_idx));  

totalError = firstManeuverError / totalErrorRef;
totalCost  = firstManeuverCost / totalCostRef;

% Extract mean and std for specific phases
initialIndex          = (t >= 0.0) & (t < 5.0);
initialActuationMean  = mean(costSignal(initialIndex));
initialErrorMean     = mean(errorSignal(initialIndex));
residualIndex         = t >= 25.0;
residualActuationMean = mean(costSignal(residualIndex));
residualErrorMean     = mean(errorSignal(residualIndex));

% --- 3. ANTI-CHATTERING METRIC ---
% Calculate the derivative of the raw control signal to detect aggressive bang-bang behavior
controlSignalNormalized = c_p(:,axis) / MaxTorques(axis);
controlDerivative       = diff(controlSignalNormalized);
chatteringIndex         = mean(abs(controlDerivative));

% --- 4. FINAL COST ASSIGNMENT AND PENALTIES ---
Cost(1) = totalError;
Cost(2) = totalCost;

% Penalty for steady-state or pre-maneuver actuation issues
if (initialActuationMean >= 0.01) || (residualActuationMean >= 0.01)
    Cost(1) = Cost(1) + 0.50;
    Cost(2) = Cost(2) + 0.50;
end

if (initialErrorMean >= 0.01) || (residualErrorMean >= 0.01)
    Cost(1) = Cost(1) + 0.50;
    Cost(2) = Cost(2) + 0.50;
end

% Severe penalty for chattering (high frequency torque oscillations)
% This pushes the MOPSO away from unstable bang-bang configurations
if chatteringIndex > 0.05
    Cost(1) = Cost(1) + 1.0;
    Cost(2) = Cost(2) + 1.0;
end

end