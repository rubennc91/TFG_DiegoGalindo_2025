%% DIFERENCIA ANGULAR ENTRE 2 IMUs (cuaterniones) - VISUALIZACIÓN COMPLETA
clear; clc; close all;

%% 1) Leer archivo desde la carpeta actual de MATLAB
filename = "datos_nav.txt";

if ~isfile(filename)
    error("El archivo '%s' no está en la carpeta actual (Current Folder).", filename);
end

data = readmatrix(filename);  % lee números separados por comas

if size(data,2) ~= 8
    error("Se esperaban 8 columnas (4 IMU0 + 4 IMU1). Encontradas: %d", size(data,2));
end

q0 = data(:,1:4);   % IMU0  [q0 q1 q2 q3]
q1 = data(:,5:8);   % IMU1  [q0 q1 q2 q3]


%% 2) Normalizar cuaterniones (IMPORTANTE)
q0 = q0 ./ vecnorm(q0,2,2);
q1 = q1 ./ vecnorm(q1,2,2);

%% --- NUEVO: Gráficas de cuaterniones (componentes) ---
t = (1:size(data,1)).';

% IMU0
figure;
plot(t, q0(:,1), 'k', 'LineWidth', 1.1); hold on;
plot(t, q0(:,2), 'r', 'LineWidth', 1.1);
plot(t, q0(:,3), 'g', 'LineWidth', 1.1);
plot(t, q0(:,4), 'b', 'LineWidth', 1.1);
grid on;
xlabel("Muestra");
ylabel("Valor");
title("Evolución cuaternión IMU0");
legend("q0 (w)","q1 (x)","q2 (y)","q3 (z)","Location","best");

% IMU1
figure;
plot(t, q1(:,1), 'k','LineWidth', 1.1); hold on;
plot(t, q1(:,2), 'r','LineWidth', 1.1);
plot(t, q1(:,3), 'g','LineWidth', 1.1);
plot(t, q1(:,4), 'b','LineWidth', 1.1);
grid on;
xlabel("Muestra");
ylabel("Valor");
title("Evolución cuaternión IMU1");
legend("q0 (w)","q1 (x)","q2 (y)","q3 (z)","Location","best");

%% 3) Crear cuaterniones (MATLAB usa [w x y z])
Q0 = quaternion(q0);
Q1 = quaternion(q1);

%% 4) Cuaternión relativo (IMU1 respecto a IMU0)
Qrel = Q1 .* conj(Q0);

%% 5) Diferencia angular (magnitud) y Euler relativos
wxyz = compact(Qrel);      % Nx4 = [w x y z]
w = wxyz(:,1);
ang_deg = rad2deg(2*acos(min(1, abs(w))));

eul_deg = eulerd(Qrel, "ZYX", "frame");  % [yaw pitch roll]

%% 6) Gráficas (usan TODAS las muestras)
figure;
plot(t, ang_deg, 'LineWidth', 1.2);
grid on;
xlabel("Muestra");
ylabel("Diferencia angular (°)");
title("Diferencia angular total entre IMU1 e IMU0");

figure;
plot(t, eul_deg(:,1), 'LineWidth', 1.1); hold on;
plot(t, eul_deg(:,2), 'LineWidth', 1.1);
plot(t, eul_deg(:,3), 'LineWidth', 1.1);
grid on;
xlabel("Muestra");
ylabel("Ángulo (°)");
title("Diferencia angular relativa (Euler ZYX)");
legend("Yaw","Pitch","Roll","Location","best");
