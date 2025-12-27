%% ========================================
% PRACTICA 1: Simulación Virtualizada
% ========================================

% Configuracion de graficas: lightmode y LaTeX
set(groot,'defaultFigureColor','w');
set(groot,'defaultAxesColor','w');
set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');

clear; clc; close all;

fprintf('========================================\n');
fprintf('PRÁCTICA 1 - COMUNICACIONES\n');
fprintf('Simulación Virtual del Bicóptero\n');
fprintf('========================================\n\n');

% Cargar datos del bicóptero
fprintf('Cargando datos del bicóptero...\n');
LoadBicopterData;
fprintf('✓ Datos del bicóptero cargados\n\n');

% Generar señal de referencia
dur = 5000;  % 50 segundos con Ts=0.01
sim_ref = zeros(dur, 1);

% Referencias: cambios cada 10 segundos
sim_ref(1:1000) = 0;        % 0-10s: neutral
sim_ref(1001:2000) = 0.3;   % 10-20s: +0.3 rad
sim_ref(2001:3000) = 0;     % 20-30s: neutral
sim_ref(3001:4000) = -0.3;  % 30-40s: -0.3 rad
sim_ref(4001:5000) = 0;     % 40-50s: neutral

fprintf('Señal de referencia generada:\n');
fprintf('  - 0-10s: neutral (0 rad)\n');
fprintf('  - 10-20s: +0.3 rad\n');
fprintf('  - 20-30s: neutral (0 rad)\n');
fprintf('  - 30-40s: -0.3 rad\n');
fprintf('  - 40-50s: neutral (0 rad)\n\n');

% Crear estructura para From Workspace
sim_ref_ts = timeseries(sim_ref, (0:dur-1)*0.01);

% Ejecutar simulación Simulink
fprintf('Ejecutando simulación Simulink...\n');
virtual_model = sim('untitled.slx');
fprintf('✓ Simulación completada\n\n');

% Extraer datos
tiempo = out_theta.time;
theta = out_theta.data;
ref = sim_ref(1:length(theta));

% Graficar resultados
figure('Position', [100 100 1000 600]);
plot(tiempo, ref, 'b--', 'LineWidth', 2, 'DisplayName', 'Referencia');
hold on;
plot(tiempo, theta, 'r-', 'LineWidth', 1.5, 'DisplayName', 'Θ simulada');
xlabel('Tiempo [s]', 'Interpreter', 'latex');
ylabel('Angulo [rad]', 'Interpreter', 'latex');
title('Simulacion Virtual del Bicopter - Practica 1', 'Interpreter', 'latex');
legend('Location', 'best');
grid on;
xlim([0 50]);

% Guardar figura de resultados
resultados_path = fullfile(pwd, 'resultados', 'practica1_resultados_virtuales.png');
saveas(gcf, resultados_path);
fprintf('✓ Gráfica de resultados guardada: %s\n\n', resultados_path);

% Mostrar métricas
fprintf('RESULTADOS DE LA SIMULACIÓN\n');
fprintf('============================\n');
RMSE = sqrt(mean((theta - ref).^2));
Error_max = max(abs(theta - ref));
Error_mean = mean(abs(theta - ref));
fprintf('RMSE: %.4f rad\n', RMSE);
fprintf('Error máximo: %.4f rad\n', Error_max);
fprintf('Error medio: %.4f rad\n', Error_mean);
fprintf('============================\n');
fprintf('\n✓ PRÁCTICA 1 COMPLETADA\n');
