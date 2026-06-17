function [mu, dmu_dc, dmu_dsigma] = nfGaussMF(x, c, sigma)
% NFGAUSSMF  Gaussian membership function and its derivatives.
%
%   mu(n,m) = exp( -0.5 * ( (x(n) - c(m)) / sigma(m) )^2 )
%
% Inputs:
%   x     : N x 1 column vector (input values)
%   c     : 1 x M row vector (centers of the M membership functions)
%   sigma : 1 x M row vector (widths, must all be > 0)
%
% Outputs:
%   mu         : N x M  membership values
%   dmu_dc     : N x M  partial derivative wrt center c
%   dmu_dsigma : N x M  partial derivative wrt width sigma

    x = x(:);                            % force column
    % Broadcasting: (N x 1) - (1 x M) = N x M
    diffMat = x - c;                     % N x M
    sigma2  = sigma .^ 2;                % 1 x M
    mu      = exp(-0.5 .* (diffMat ./ sigma).^2);   % N x M

    if nargout > 1
        % d/dc of mu = mu * (x-c) / sigma^2
        dmu_dc = mu .* diffMat ./ sigma2;
    end
    if nargout > 2
        % d/dsigma of mu = mu * (x-c)^2 / sigma^3
        dmu_dsigma = mu .* (diffMat .^ 2) ./ (sigma .* sigma2);
    end
end
