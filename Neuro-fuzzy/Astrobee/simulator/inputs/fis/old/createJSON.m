% Crear una estructura con los datos del sistema difuso
fis = readfis('Ax1_MinCost_v06.fis'); % Cargar el archivo FIS
data = struct('Name', fis.Name, 'Inputs', fis.Inputs, 'Outputs', fis.Outputs, 'Rules', fis.Rules);

% Convertir la estructura a JSON
jsonStr = jsonencode(data);

% Guardar en un archivo
fid = fopen('fisX_MinCost.json', 'w');
fprintf(fid, '%s', jsonStr);
fclose(fid);