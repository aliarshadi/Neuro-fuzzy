function combineFIS(fis20_path, fis90_path, output_path)
    % Cargar los dos sistemas difusos
    fis20 = readfis(fis20_path);
    fis90 = readfis(fis90_path);

    % Extraer límites X de cada FIS
    X20 = extractLimits(fis20);
    X90 = extractLimits(fis90);

    % Combinar según tu criterio:
    % Primer límite (Error y DerivativeError) del de 20°
    % y los dos siguientes límites del de 90°
    X_combined = [X20(1), X90(2), X90(3), X20(4), X90(5), X90(6)];

    % Aplicar los nuevos valores de X al FIS base (usamos fis20 como base)
    fis_combined = fisChangeValues(fis20, X_combined);

    % Guardar el nuevo sistema difuso
    writefis(fis_combined, output_path);

    fprintf('Nuevo FIS combinado guardado en: %s\n', output_path);
    disp('Límites combinados usados:');
    disp(X_combined);
end

% -------------------------------------------------------------------------
function X = extractLimits(fis)
    % Esta función extrae los límites internos X1–X6 a partir de las MFs de los Inputs
    % Asumiendo 7 MFs tipo trapmf, como en tu archivo .fis

    % --- Input 1: Error ---
    mf1 = fis.Inputs(1).MembershipFunctions;

    X(1) = abs(mf1(4).Parameters(4)); % Z: segundo valor
    X(2) = abs(mf1(5).Parameters(4)); % PS
    X(3) = abs(mf1(6).Parameters(4)); % P

    % --- Input 2: DerivativeError ---
    mf2 = fis.Inputs(2).MembershipFunctions;

    X(4) = abs(mf2(4).Parameters(4)); % Z
    X(5) = abs(mf2(5).Parameters(4)); % PS
    X(6) = abs(mf2(6).Parameters(4)); % P
end
