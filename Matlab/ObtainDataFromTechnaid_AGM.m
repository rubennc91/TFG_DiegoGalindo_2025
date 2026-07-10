%% Script Final: Carga y Visualización TechNAID
clear; clc; close all;

% 1. Configuración del nombre del archivo (con el nombre exacto que me has dado)
% Asegúrate de incluir la extensión .capp o .txt al final
filename = '(Sin título)_Captura _1.capp'; 

if ~exist(filename, 'file')
    error('El archivo "%s" no se encuentra en la carpeta actual.', filename);
end

% 2. Configuración de Importación Robusta
opts = detectImportOptions(filename, 'FileType', 'text');
opts.VariableNamesLine = 34;  
opts.DataLines = [35, Inf];   
opts.Delimiter = {' ', '\t'}; 
opts.ConsecutiveDelimitersRule = 'join'; 
opts.LeadingDelimitersRule = 'ignore';

% 3. Carga de datos
T = readtable(filename, opts);

% 4. Extracción de datos
f = T{:, 1}; 
imu1 = struct('acc', T{:, 2:4}, 'gyro', T{:, 5:7}, 'mag', T{:, 8:10});
imu2 = struct('acc', T{:, 12:14}, 'gyro', T{:, 15:17}, 'mag', T{:, 18:20});

%% 5. Ploteo de Datos
% Creamos una figura nueva y la traemos al frente
figure('Color', 'w', 'Name', 'Análisis TechNAID');
t = tiledlayout(3, 1, 'TileSpacing', 'compact');

% Acelerómetro
nexttile;
plot(f, imu1.acc, '-', 'LineWidth', 1.2); hold on;
plot(f, imu2.acc, '--', 'LineWidth', 1);
title('Acelerometría (m/s^2)');
ylabel('Acel [X,Y,Z]'); grid on;

% Giroscopio
nexttile;
plot(f, imu1.gyro, '-', 'LineWidth', 1.2); hold on;
plot(f, imu2.gyro, '--', 'LineWidth', 1);
title('Giroscopio (rad/s)');
ylabel('Giro [X,Y,Z]'); grid on;

% Magnetómetro
nexttile;
plot(f, imu1.mag, '-', 'LineWidth', 1.2); hold on;
plot(f, imu2.mag, '--', 'LineWidth', 1);
title('Magnetómetro (\muT)');
ylabel('Mag [X,Y,Z]'); xlabel('Número de Frame'); grid on;

% Leyenda global en la parte superior
lgd = legend('IMU1-X','IMU1-Y','IMU1-Z','IMU2-X','IMU2-Y','IMU2-Z');
lgd.Layout.Tile = 'east'; 

sgtitle(['Datos de captura: ', filename], 'Interpreter', 'none');

% Forzar visualización
drawnow;
shg;