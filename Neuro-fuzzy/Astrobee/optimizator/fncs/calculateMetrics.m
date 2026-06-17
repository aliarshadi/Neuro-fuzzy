function metrics = calculateMetrics(t, r_p, axis, final_value)
    % Calcula rise time (td), max overshoot (Mp), settling time (ts_2, ts_5)
    % t: vector de tiempo
    % r_p: señal de ángulo (grados) para el eje especificado
    % axis: eje actual (1, 2, o 3)
    % final_value: valor final esperado (20 grados para el eje activo)
    
    metrics = struct('td', [], 'Mp', [], 'ts_2', [], 'ts_5', []);
    
    % Filtrar datos después de t = 5 s (inicio del comando)
    idx_after_5s = t >= 5;
    t = t(idx_after_5s);
    r_p = r_p(idx_after_5s);
    
    if isempty(t)
        return;
    end
    
    % Rise Time (td): 10% a 90% del valor final
    val_10 = final_value * 0.1; % 2 grados
    val_90 = final_value * 0.9; % 18 grados
    idx_10 = find(r_p >= val_10, 1, 'first');
    idx_90 = find(r_p >= val_90, 1, 'first');
    if ~isempty(idx_10) && ~isempty(idx_90) && idx_90 > idx_10
        metrics.td = t(idx_90) - t(idx_10);
    else
        metrics.td = NaN;
    end
    
    % Maximum Overshoot (Mp): (pico - final_value) / final_value * 100
    peak_value = max(r_p);
    metrics.Mp = ((peak_value - final_value) / final_value) * 100;
    
    % Settling Time (ts): ±2% y ±5% del valor final
    range_2 = final_value * 0.02; % ±0.4 grados
    range_5 = final_value * 0.05; % ±1 grado
    lower_2 = final_value - range_2;
    upper_2 = final_value + range_2;
    lower_5 = final_value - range_5;
    upper_5 = final_value + range_5;
    
    % ts_2: Último tiempo donde r_p sale del rango ±2%
    outside_2 = find(r_p < lower_2 | r_p > upper_2, 1, 'last');
    if isempty(outside_2)
        metrics.ts_2 = t(1);
    else
        metrics.ts_2 = t(outside_2);
    end
    
    % ts_5: Último tiempo donde r_p sale del rango ±5%
    outside_5 = find(r_p < lower_5 | r_p > upper_5, 1, 'last');
    if isempty(outside_5)
        metrics.ts_5 = t(1);
    else
        metrics.ts_5 = t(outside_5);
    end
end