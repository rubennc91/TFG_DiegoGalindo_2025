%% VISUALIZACIÓN IMU: Acelerómetro, Giroscopio y Magnetómetro
clear; clc; close all;

%% Leer archivo
filename = "datos_nav_copia.txt";

if ~isfile(filename)
    error("El archivo '%s' no está en la carpeta actual.", filename);
end
data = readmatrix(filename);
if size(data,2) ~= 9
    error("Se esperaban 9 columnas (ACC, GYRO, MAG). Encontradas: %d", size(data,2));
end

%% Separar señales
acc  = data(:,1:3);   % Acelerómetro
gyro = data(:,4:6);   % Giroscopio
mag  = data(:,7:9);   % Magnetómetro

t = (1:size(data,1)).';

%% Plot
figure('Name','Datos IMU','Color','w');

% -------- Acelerómetro --------
subplot(3,1,1)
plot(t, acc(:,1), 'r', 'LineWidth', 1.1); hold on;  % X rojo
plot(t, acc(:,2), 'g', 'LineWidth', 1.1);           % Y verde
plot(t, acc(:,3), 'b', 'LineWidth', 1.1);           % Z azul
grid on;
ylim([-2 2]); 
ylabel('m/s^2');
title('Acelerómetro');
legend('Ax','Ay','Az','Location','best');

% -------- Giroscopio --------
subplot(3,1,2)
plot(t, gyro(:,1), 'r', 'LineWidth', 1.1); hold on; % X rojo
plot(t, gyro(:,2), 'g', 'LineWidth', 1.1);          % Y verde
plot(t, gyro(:,3), 'b', 'LineWidth', 1.1);          % Z azul
grid on;
ylim([-10 10]);   
ylabel('rad/s');
title('Giroscopio');
legend('Gx','Gy','Gz','Location','best');

% -------- Magnetómetro --------
subplot(3,1,3)
plot(t, mag(:,1), 'r', 'LineWidth', 1.1); hold on;  % X rojo
plot(t, mag(:,2), 'g', 'LineWidth', 1.1);           % Y verde
plot(t, mag(:,3), 'b', 'LineWidth', 1.1);           % Z azul
grid on;
ylim([-40 40]); 
xlabel('Muestra');
ylabel('uT');
title('Magnetómetro');
legend('Mx','My','Mz','Location','best');