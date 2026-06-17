function u = nfEval(model, e, de)
% NFEVAL  Evaluate a trained neuro-fuzzy model at one point (real-time use).
%   Replaces MATLAB's built-in evalfis() for use inside the control loop.
%
% Inputs:
%   model : trained model struct
%   e     : scalar error
%   de    : scalar derivative of error
%
% Output:
%   u     : scalar normalized control output, clipped to [-1, 1]

    X = [e, de];
    y = nfForward(model, X);
    % Saturate to the universe of the output (matches original fuzzy controller)
    u = max(min(y, 1), -1);
end
