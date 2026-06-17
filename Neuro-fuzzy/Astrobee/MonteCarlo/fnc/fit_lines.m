% Función auxiliar para ajustar líneas y bandas con intervalos de predicción
function [y_fit, delta_95, delta_75] = fit_lines(x, y)
    [p, S] = polyfit(x, y, 2);
    [y_fit, delta] = polyval(p, x, S);
    n = length(x);
    df = n - 2;

    % t-value para 95% (percentiles 2.5% to 97.5%)
    t_95 = tinv(0.975, df);

    % t-value para 75% (percentiles 12.5% to 87.5%)
    t_75 = tinv(0.875, df);

    delta_95 = t_95 * delta;
    delta_75 = t_75 * delta;
end