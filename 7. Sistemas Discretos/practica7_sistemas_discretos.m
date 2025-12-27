% Practica 7: Fundamentos de control discreto
% Aerobalancin (Bicopter)

% Configuracion de graficas: lightmode y LaTeX
set(groot,'defaultFigureColor','w');
set(groot,'defaultAxesColor','w');
set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');

clear all; close all; clc;

% Modelo continuo del sistema (de Practica 2)
num = [-0.1193, 0.6157];
den = [1, 2.021, 18.17];
G = tf(num, den);

% Tiempos de muestreo para analisis
Ts_values = [0.1, 0.25, 0.5, 2];

% Ejercicio 1: Efecto del tiempo de muestreo en el modelo
fprintf('Ejercicio 1: Efecto del tiempo de muestreo en el modelo\n');
fprintf('Modelo continuo: G(s) = (%s) / (%s)\n', poly2str(num, 's'), poly2str(den, 's'));

figure(1);
for i = 1:length(Ts_values)
    Ts = Ts_values(i);
    Gd = c2d(G, Ts, 'zoh'); % Discretizacion con Zero-Order Hold
    
    % Respuesta a escalon
    subplot(2, 2, i);
    step(Gd);
    title(['Respuesta a escalon, Ts = ', num2str(Ts), ' s'], 'Interpreter', 'latex');
    grid on;
    
    % Polos y ceros
    [z, p, k] = zpkdata(Gd);
    fprintf('Ts = %.2f s: Polos = %s, Ceros = %s\n', Ts, mat2str(p{1}), mat2str(z{1}));
end
saveas(gcf, 'resultados/fig_modelo_discreto.png');

% Ejercicio 2: Efecto del tiempo de muestreo en el controlador
fprintf('\nEjercicio 2: Efecto del tiempo de muestreo en el controlador\n');

% PID continuo: Kp=2.6, Ki=19.5 (PI controller)
Kp = 2.6;
Ki = 19.5;
C = tf([Kp, Ki], [1, 0]); % PI controller

% Discretizar PID con diferentes Ts
Ts_pid = [0.01, 0.1, 0.25, 0.5, 1, 2];

figure(2);
for i = 1:length(Ts_pid)
    Ts = Ts_pid(i);
    Cd = c2d(C, Ts, 'tustin'); % Discretizacion con Tustin
    
    % Respuesta del controlador a escalon
    subplot(2, 3, i);
    step(Cd);
    title(['PID discreto, Ts = ', num2str(Ts), ' s'], 'Interpreter', 'latex');
    grid on;
end
saveas(gcf, 'resultados/fig_pid_discreto.png');

% Simulacion del lazo cerrado discreto
% Para simplificar, simulamos con MATLAB (no Simulink)
% Usamos el modelo discreto con Ts=0.1 para ejemplo
Ts_sim = 0.1;
Gd_sim = c2d(G, Ts_sim, 'zoh');
Cd_sim = c2d(C, Ts_sim, 'tustin');

% Lazo cerrado
T_cl = feedback(Cd_sim * Gd_sim, 1);

figure(3);
step(T_cl);
title('', 'Interpreter', 'latex');
grid on;
saveas(gcf, 'resultados/fig_lazo_cerrado.png');

% Ejercicio 3: Efecto en el sistema real con Ts=0.75 s
fprintf('\nEjercicio 3: Efecto en el sistema real con Ts=0.75 s\n');

Ts_real = 0.75;
Gd_real = c2d(G, Ts_real, 'zoh');
Cd_real = c2d(C, Ts_real, 'tustin');
T_cl_real = feedback(Cd_real * Gd_real, 1);

figure(4);
step(T_cl_real);
title('', 'Interpreter', 'latex');
grid on;
saveas(gcf, 'resultados/fig_real_ts075.png');

% Analisis de estabilidad
fprintf('Estabilidad: ');
if isstable(T_cl_real)
    fprintf('Estable\n');
else
    fprintf('Inestable\n');
end

% Guardar resultados
save('resultados/sistemas_discretos_resultados.mat', ...
     'G', 'Ts_values', 'Ts_pid', 'Ts_sim', 'Ts_real', 'Gd_sim', 'Cd_sim', 'T_cl', 'Gd_real', 'Cd_real', 'T_cl_real');

fprintf('Resultados guardados en sistemas_discretos_resultados.mat\n');