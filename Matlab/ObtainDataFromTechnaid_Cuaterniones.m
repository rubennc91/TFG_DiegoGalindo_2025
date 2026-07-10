%% Script TechNAID: Importación de Cuaterniones
clear; clc; close all;

% 1. Configuración del nombre del archivo
filename = 'c1.capq'; % Cambia la extensión si es .capx o .txt

% 2. Configuración de Importación Robusta
opts = detectImportOptions(filename, 'FileType', 'text');
opts.VariableNamesLine = 24;  % En este archivo los nombres están en la línea 24
opts.DataLines = [25, Inf];   % Los datos numéricos empiezan en la 25
opts.Delimiter = {' ', '\t'}; 
opts.ConsecutiveDelimitersRule = 'join'; 
opts.LeadingDelimitersRule = 'ignore';

% 3. Carga de datos
T = readtable(filename, opts);

% 4. Organización de componentes (W, X, Y, Z)
f = T{:, 1}; % Frame

% IMU 1: Columnas 2 a 5 (qW, qX, qY, qZ)
imu1.q = T{:, 2:5};

% IMU 2: Columnas 6 a 9
imu2.q = T{:, 6:9};

%% 5. Visualización
figure('Color', 'w', 'Name', 'Cuaterniones TechNAID');
t = tiledlayout(2, 1, 'TileSpacing', 'compact');

% Gráfica IMU 1
nexttile;
plot(f, imu1.q, 'LineWidth', 1.5);
title('Orientación IMU 1 (Cuaterniones)');
ylabel('Amplitud'); grid on;
legend('qW', 'qX', 'qY', 'qZ', 'Location', 'eastoutside');

% Gráfica IMU 2
nexttile;
plot(f, imu2.q, 'LineWidth', 1.5);
title('Orientación IMU 2 (Cuaterniones)');
ylabel('Amplitud'); xlabel('Número de Frame'); grid on;
legend('qW', 'qX', 'qY', 'qZ', 'Location', 'eastoutside');

sgtitle(['Archivo: ', filename], 'Interpreter', 'none');

% Forzar visualización
drawnow; shg;