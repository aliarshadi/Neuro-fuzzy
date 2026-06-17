function Cost = rateFcnOptim_Astrobee(CONST)
% General objective function for Astrobee fuzzy optimization.
%
% INPUT:
%   X - Optimization variables (6 MF parameters)
%   axis - axis to be optimized
%
% OUTPUT:
%   Cost - [error_metric, control_effort]

%% Initialization

global currentProblem

axis    = currentProblem.axis;
t       = CONST.Time.Total;
q_error = CONST.CurrentState.q_err;
c_p     = CONST.CurrentState.c_p;
MaxTorques = CONST.Satellite.MaxTorques;
% a_p = CONST.CurrentState.a_p;

%%%% Calculate some reference values for the error and cost scores.
minTimeManeuver     = 5; % [s]
maxTimeManeuver     = 5.0*minTimeManeuver; % [s]

% totalCostRef      = minTimeManeuver*MaxTorque;% minTimeManeuver*wheelMaxAlpha;
% totalErrorRef     = maxTimeManeuver*sin(deg2rad(20.0))*0.5; % Triangle under the curve of error during maxTimeManeuver 
totalCostRef      = minTimeManeuver;% Area of minActuation
totalErrorRef     = maxTimeManeuver*sin(deg2rad(10.0))*0.5;

errorSignal = abs(q_error(:, axis+1));
costSignal  = abs(c_p(:,axis))/MaxTorques(axis);

% angular_acceleration = diff(a_p(:, axis)) / mean(diff(t));
% costSignal = abs([angular_acceleration; angular_acceleration(end)]) / MaxAlpha;

% Compute cost metrics (focus on maneuver phase, t > 5)
maneuver_idx        = t > 4.99;
firstManeuverError  = trapz(t(maneuver_idx), errorSignal(maneuver_idx));  % Error only after 5s
firstManeuverCost   = trapz(t(maneuver_idx), costSignal(maneuver_idx));  % Cost only after 5s

totalError  = firstManeuverError/totalErrorRef;
totalCost   = firstManeuverCost/totalCostRef;

% Stability score.
initialIndex         = (t >= 0.0) & (t < 5.0);
initialActuationMean = mean(costSignal(initialIndex));
initialActuationStd  = std(costSignal(initialIndex));
initialErrorMean     = mean(errorSignal(initialIndex));
initialErrorStd      = std(errorSignal(initialIndex));

residualIndex         = t >= 25.0;
residualActuationMean = mean(costSignal(residualIndex));
residualActuationStd  = std(costSignal(residualIndex));
residualErrorMean     = mean(errorSignal(residualIndex));
residualErrorStd      = std(errorSignal(residualIndex));

Cost(1) = totalError;
Cost(2) = totalCost;
if (initialActuationMean >= 0.01) || (residualActuationMean >= 0.01)
    Cost(1) = Cost(1) + 0.50;
    Cost(2) = Cost(2) + 0.50;
end
if (initialActuationStd >= 0.01) || (residualActuationStd >= 0.01)
    Cost(1) = Cost(1) + 0.50;
    Cost(2) = Cost(2) + 0.50;
end
if (initialErrorMean >= sin(0.01/2)) || (residualErrorMean >= sin(0.01/2))
    Cost(1) = Cost(1) + 0.50;
    Cost(2) = Cost(2) + 0.50;
end
if (initialErrorStd >= sin(0.004/2)) || (residualErrorStd >= sin(0.004/2))
    Cost(1) = Cost(1) + 0.50;
    Cost(2) = Cost(2) + 0.50;
end



end