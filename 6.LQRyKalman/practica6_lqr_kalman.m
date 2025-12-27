%% PRACTICA 6: LQR Y FILTRO DE KALMAN
% Control de Aeronaves - Master en Ingenieria Aeronautica
% Universidad Carlos III de Madrid
%
% Esta practica disena controladores optimos LQR con accion integral
% y observadores de estados mediante Filtro de Kalman.
%
% Ejercicios:
%   1. Regulador Cuadratico Lineal (LQR) con accion integral
%   2. Filtro de Kalman
%   3. Combinacion de observador y controlador (LQG Tracker)
%   4. Implementacion en el bicopter

% Configuracion de graficas: lightmode y LaTeX
set(groot,'defaultFigureColor','w');
set(groot,'defaultAxesColor','w');
set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');

clear; clc; close all;

%% Configuracion de rutas y creacion de carpeta de resultados
fprintf('========================================\n');
fprintf('  PRACTICA 6: LQR Y FILTRO DE KALMAN\n');
fprintf('========================================\n\n');

% Crear carpeta de resultados si no existe
if ~exist('resultados', 'dir')
    mkdir('resultados');
    fprintf('[OK] Carpeta resultados creada\n\n');
end

%% Cargar modelo en espacio de estados de la practica 2
fprintf('Cargando modelo en espacio de estados...\n');

if exist('../2. Identificacion/resultados/modelo_identificado.mat', 'file')
    load('../2. Identificacion/resultados/modelo_identificado.mat');
    fprintf('[OK] Modelo cargado desde Practica 2\n\n');
else
    % Crear modelo por defecto
    fprintf('[AVISO] Modelo no encontrado. Creando modelo por defecto.\n');
    K_planta = 0.8; wn = 3.5; zeta = 0.25; z = 0.5;
    G = tf(K_planta*[1, z], [1, 2*zeta*wn, wn^2]);
    
    % Convertir a espacio de estados
    sys_ss = ss(G);
    [A, B, C, D] = ssdata(sys_ss);
    Ts = 0.01;
    fprintf('[OK] Modelo por defecto creado\n\n');
end

% Mostrar matrices del sistema
fprintf('Matrices del sistema identificado:\n');
fprintf('Matriz A:\n');
disp(A);
fprintf('Matriz B:\n');
disp(B);
fprintf('Matriz C:\n');
disp(C);
fprintf('Matriz D:\n');
disp(D);

% Crear sistema en espacio de estados
sys = ss(A, B, C, D);
n = size(A, 1);  % Numero de estados

%% ========================================================================
%  EJERCICIO 1: REGULADOR CUADRATICO LINEAL CON ACCION INTEGRAL
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 1: LQR CON ACCION INTEGRAL\n');
fprintf('========================================\n\n');

%% 1.1 Verificar controlabilidad del sistema
fprintf('1.1 Verificando controlabilidad...\n');

Co = ctrb(A, B);
rank_Co = rank(Co);

fprintf('    Dimension del sistema: %d estados\n', n);
fprintf('    Rango de matriz de controlabilidad: %d\n', rank_Co);

if rank_Co == n
    fprintf('    [OK] Sistema CONTROLABLE\n\n');
else
    fprintf('    [ERROR] Sistema NO CONTROLABLE\n\n');
end

%% 1.2 Definir matrices de ponderacion Q y R para LQR
fprintf('1.2 Definiendo matrices de ponderacion Q y R...\n\n');

% El problema de optimizacion LQR minimiza:
% J = integral(x'*Qx*x + xi'*Qi*xi + u'*R*u) dt
%
% Q grande -> respuesta rapida, control agresivo
% R grande -> respuesta lenta, control suave
%
% La matriz Q tiene la forma:
% Q = [Qx  0 ]
%     [0   Qi]
%
% Donde Qx penaliza los estados y Qi penaliza el estado integral

% Matriz Qx para los estados originales (n x n)
Qx = diag([100, 10]);  % Penaliza mas el primer estado (posicion)

% Matriz Qi para el estado integral (accion integral)
Qi = 500;  % Penalizacion del error integral para eliminar error estacionario

% Matriz Q completa (sistema aumentado)
Q_lqr = blkdiag(Qx, Qi);

% Matriz R para la accion de control
R_lqr = 1;  % Penalizacion del esfuerzo de control

fprintf('    Matriz Qx (estados):\n');
disp(Qx);
fprintf('    Qi (integral): %.1f\n', Qi);
fprintf('    Matriz Q completa:\n');
disp(Q_lqr);
fprintf('    Matriz R: %.1f\n\n', R_lqr);

%% 1.3 Disenar LQR con accion integral usando lqi
fprintf('1.3 Disenando LQR con accion integral...\n');

% La funcion lqi calcula la ganancia K que minimiza el indice J
% K = [Kx, Ki] donde Kx son las ganancias de los estados y Ki del integral
% La ley de control es: u = -Kx*x - Ki*xi

[K_lqr, S_lqr, e_lqr] = lqi(sys, Q_lqr, R_lqr);

% Separar ganancias
Kx_lqr = K_lqr(1:n);
Ki_lqr = K_lqr(n+1:end);

fprintf('    Ganancia LQR obtenida:\n');
fprintf('    K = [Kx, Ki] = [');
fprintf('%.4f ', K_lqr);
fprintf(']\n\n');

fprintf('    Kx (estados) = [');
fprintf('%.4f ', Kx_lqr);
fprintf(']\n');
fprintf('    Ki (integral) = %.4f\n\n', Ki_lqr);

% Mostrar polos resultantes en lazo cerrado
fprintf('    Polos en lazo cerrado (eigenvalores de A-BK):\n');
for i = 1:length(e_lqr)
    if imag(e_lqr(i)) ~= 0
        fprintf('      p%d = %.4f + %.4fj\n', i, real(e_lqr(i)), imag(e_lqr(i)));
    else
        fprintf('      p%d = %.4f\n', i, real(e_lqr(i)));
    end
end
fprintf('\n');

%% 1.4 Comparar diferentes sintonizaciones de Q y R
fprintf('1.4 Comparando diferentes sintonizaciones...\n');

% Configuraciones a probar
configs = {
    {diag([10, 1]), 10, 1, 'Q bajo, R=1 (lento)'};
    {diag([100, 10]), 500, 1, 'Q medio, R=1 (nominal)'};
    {diag([1000, 100]), 1000, 1, 'Q alto, R=1 (agresivo)'};
    {diag([100, 10]), 500, 10, 'Q medio, R=10 (suave)'};
};

fig1 = figure('Name', 'Comparacion LQR', 'Position', [100, 100, 1200, 800]);

% Simulacion de respuesta al escalon para cada configuracion
t_sim = 0:Ts:10;
ref_step = ones(length(t_sim), 1);
ref_step(t_sim < 1) = 0;

colors = {'b', 'r', 'g', 'm'};
legends = {};

subplot(2,2,1);
hold on;

K_configs = cell(length(configs), 1);

for idx = 1:length(configs)
    Qx_test = configs{idx}{1};
    Qi_test = configs{idx}{2};
    R_test = configs{idx}{3};
    label = configs{idx}{4};
    
    Q_test = blkdiag(Qx_test, Qi_test);
    
    try
        [K_test, ~, ~] = lqi(sys, Q_test, R_test);
        K_configs{idx} = K_test;
        
        % Simular respuesta
        [y_test, ~] = simular_lqr_integral(A, B, C, K_test, t_sim, ref_step, Ts);
        
        plot(t_sim, y_test, colors{idx}, 'LineWidth', 1.5);
        legends{end+1} = label;
    catch
        fprintf('    [AVISO] Configuracion %d fallo\n', idx);
    end
end

plot(t_sim, ref_step, 'k--', 'LineWidth', 1);
legends{end+1} = 'Referencia';
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

% Grafico de acciones de control
subplot(2,2,2);
hold on;
legends_u = {};

for idx = 1:length(configs)
    if ~isempty(K_configs{idx})
        K_test = K_configs{idx};
        [~, u_test] = simular_lqr_integral(A, B, C, K_test, t_sim, ref_step, Ts);
        plot(t_sim, u_test, colors{idx}, 'LineWidth', 1.5);
        legends_u{end+1} = configs{idx}{4};
    end
end

xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

% Mapa de polos para cada configuracion
subplot(2,2,3);
hold on;
legends_p = {};

for idx = 1:length(configs)
    Qx_test = configs{idx}{1};
    Qi_test = configs{idx}{2};
    R_test = configs{idx}{3};
    
    Q_test = blkdiag(Qx_test, Qi_test);
    
    try
        [~, ~, e_test] = lqi(sys, Q_test, R_test);
        plot(real(e_test), imag(e_test), 'o', 'Color', colors{idx}, ...
            'MarkerSize', 10, 'LineWidth', 2, 'MarkerFaceColor', colors{idx});
        legends_p{end+1} = configs{idx}{4};
    catch
    end
end

xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;
axis equal;
xline(0, 'k--');

% Texto con valores de K
subplot(2,2,4);
axis off;
text(0.1, 0.9, 'Ganancias LQR para cada configuracion:', 'FontWeight', 'bold', 'FontSize', 12);
y_pos = 0.75;
for idx = 1:length(configs)
    if ~isempty(K_configs{idx})
        K_test = K_configs{idx};
        text(0.1, y_pos, sprintf('%s:', configs{idx}{4}), 'FontWeight', 'bold');
        y_pos = y_pos - 0.1;
        text(0.1, y_pos, sprintf('  K = [%.3f, %.3f, %.3f]', K_test(1), K_test(2), K_test(3)));
        y_pos = y_pos - 0.12;
    end
end

saveas(fig1, 'resultados/fig_comparacion_lqr.png');
fprintf('    [OK] Figura guardada: resultados/fig_comparacion_lqr.png\n\n');

fprintf('>>> EJERCICIO 1 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 2: FILTRO DE KALMAN
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 2: FILTRO DE KALMAN\n');
fprintf('========================================\n\n');

%% 2.1 Verificar observabilidad
fprintf('2.1 Verificando observabilidad...\n');

Ob = obsv(A, C);
rank_Ob = rank(Ob);

fprintf('    Rango de matriz de observabilidad: %d\n', rank_Ob);

if rank_Ob == n
    fprintf('    [OK] Sistema OBSERVABLE\n\n');
else
    fprintf('    [ERROR] Sistema NO OBSERVABLE\n\n');
end

%% 2.2 Definir matrices de covarianza del ruido
fprintf('2.2 Definiendo matrices de covarianza del ruido...\n\n');

% El filtro de Kalman considera:
% x_dot = A*x + B*u + G*w   (w = ruido de proceso/modelo)
% y = C*x + D*u + v         (v = ruido de medicion)
%
% Q_kalman = E[w*w'] = covarianza del ruido de proceso
% R_kalman = E[v*v'] = covarianza del ruido de medicion
%
% Si R >> Q: confiamos mas en el modelo que en el sensor
% Si Q >> R: confiamos mas en el sensor que en el modelo

% Matriz G: como afecta el ruido de proceso a los estados
G = eye(n);  % El ruido afecta directamente a los estados

% Matriz H: efecto directo del ruido de proceso en la salida
H = zeros(size(C,1), n);  % Sin efecto directo

% Covarianza del ruido de proceso (incertidumbre del modelo)
Q_kalman = 0.01 * eye(n);  % Ruido de proceso moderado

% Covarianza del ruido de medicion
R_kalman = 0.0005;  % Consistente con Band-Limited White Noise del enunciado

fprintf('    Matriz G (entrada de ruido de proceso):\n');
disp(G);
fprintf('    Covarianza de ruido de proceso Q:\n');
disp(Q_kalman);
fprintf('    Covarianza de ruido de medicion R: %.4f\n\n', R_kalman);

%% 2.3 Disenar Filtro de Kalman
fprintf('2.3 Disenando Filtro de Kalman...\n');

% Sistema con entrada de ruido de proceso
% El sistema pasado a kalman es: ss(A, [B, G], C, [D, H])
sys_noise = ss(A, [B, G], C, [D, H]);

% Disenar filtro de Kalman
[kalmf, L_kalman, P_kalman] = kalman(sys_noise, Q_kalman, R_kalman);

fprintf('    Ganancia del Filtro de Kalman L:\n');
disp(L_kalman);

% Verificar polos del observador
eig_obs = eig(A - L_kalman*C);
fprintf('    Polos del observador (Kalman):\n');
for i = 1:length(eig_obs)
    if imag(eig_obs(i)) ~= 0
        fprintf('      p%d = %.4f + %.4fj\n', i, real(eig_obs(i)), imag(eig_obs(i)));
    else
        fprintf('      p%d = %.4f\n', i, real(eig_obs(i)));
    end
end
fprintf('\n');

%% 2.4 Comparar diferentes configuraciones del Filtro de Kalman
fprintf('2.4 Comparando diferentes configuraciones del Filtro de Kalman...\n');

% Configuraciones a probar
kalman_configs = {
    {0.001*eye(n), 0.01, 'Q<<R (confiar en modelo)'};
    {0.01*eye(n), 0.001, 'Q>>R (confiar en sensor)'};
    {0.01*eye(n), 0.01, 'Q=R (equilibrado)'};
    {0.1*eye(n), 0.001, 'Q>>>R (muy rapido)'};
};

fig2 = figure('Name', 'Comparacion Filtro de Kalman', 'Position', [150, 150, 1200, 600]);

% Simular estimacion con ruido
t_kalman = 0:Ts:5;
N_kalman = length(t_kalman);

% Generar entrada y ruido
u_kalman = ones(N_kalman, 1);
u_kalman(t_kalman < 0.5) = 0;

% Ruido de medicion
rng(42);  % Semilla para reproducibilidad
v_noise = sqrt(0.0005) * randn(N_kalman, 1);

% Simular sistema real
x_real = zeros(N_kalman, n);
y_real = zeros(N_kalman, 1);
y_noisy = zeros(N_kalman, 1);

for k = 1:N_kalman-1
    y_real(k) = C * x_real(k,:)';
    y_noisy(k) = y_real(k) + v_noise(k);
    x_dot = A * x_real(k,:)' + B * u_kalman(k);
    x_real(k+1,:) = x_real(k,:)' + Ts * x_dot;
end
y_real(N_kalman) = C * x_real(N_kalman,:)';
y_noisy(N_kalman) = y_real(N_kalman) + v_noise(N_kalman);

subplot(1,2,1);
hold on;
plot(t_kalman, y_noisy, 'c-', 'LineWidth', 0.5, 'DisplayName', 'Medicion ruidosa');
plot(t_kalman, y_real, 'k-', 'LineWidth', 2, 'DisplayName', 'Salida real');

colors_k = {'b', 'r', 'g', 'm'};
L_configs = cell(length(kalman_configs), 1);

for idx = 1:length(kalman_configs)
    Q_test = kalman_configs{idx}{1};
    R_test = kalman_configs{idx}{2};
    label = kalman_configs{idx}{3};
    
    sys_test = ss(A, [B, eye(n)], C, [D, zeros(1,n)]);
    [~, L_test, ~] = kalman(sys_test, Q_test, R_test);
    L_configs{idx} = L_test;
    
    % Simular observador
    x_hat = zeros(N_kalman, n);
    x_hat(1,:) = [-0.5; 0.5];  % Condicion inicial erronea
    
    for k = 1:N_kalman-1
        y_hat = C * x_hat(k,:)';
        x_hat_dot = A * x_hat(k,:)' + B * u_kalman(k) + L_test * (y_noisy(k) - y_hat);
        x_hat(k+1,:) = x_hat(k,:)' + Ts * x_hat_dot;
    end
    
    y_est = (C * x_hat')';
    plot(t_kalman, y_est, colors_k{idx}, 'LineWidth', 1.5, 'DisplayName', label);
end

xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

% Comparar ganancias L
subplot(1,2,2);
bar_data = zeros(length(kalman_configs), n);
for idx = 1:length(kalman_configs)
    bar_data(idx, :) = L_configs{idx}';
end

bar(bar_data);
set(gca, 'XTickLabel', {'Q<<R', 'Q>>R', 'Q=R', 'Q>>>R'});
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

saveas(fig2, 'resultados/fig_comparacion_kalman.png');
fprintf('    [OK] Figura guardada: resultados/fig_comparacion_kalman.png\n\n');

fprintf('>>> EJERCICIO 2 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 3: COMBINACION DE OBSERVADOR Y CONTROLADOR (LQG)
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 3: LQG TRACKER\n');
fprintf('========================================\n\n');

%% 3.1 Construir LQG Tracker
fprintf('3.1 Construyendo LQG Tracker...\n');

% El LQG Tracker combina:
% - Controlador LQR con accion integral (K)
% - Filtro de Kalman (kalmf)

% Usar lqgtrack para crear el controlador completo
% Primero necesitamos redefinir el filtro de Kalman con las entradas correctas
sys_for_kalman = ss(A, [B, G], C, [D, H]);
[kalmf_track, L_track, ~] = kalman(sys_for_kalman, Q_kalman, R_kalman);

% Crear LQG Tracker
% lqgtrack(kalmf, K) combina el filtro de Kalman con la ganancia K
CTRL = lqgtrack(kalmf_track, K_lqr);

fprintf('    LQG Tracker creado correctamente\n');
fprintf('    Orden del controlador: %d\n\n', size(CTRL.A, 1));

%% 3.2 Simular sistema con perturbaciones a diferentes frecuencias
fprintf('3.2 Simulando con perturbaciones a diferentes frecuencias...\n');

% Frecuencias de perturbacion a probar
frecuencias = [0, 0.25, 0.5, 1.0, 2.0];

% Parametros de simulacion
t_lqg = 0:Ts:60;
N_lqg = length(t_lqg);

% Referencia (escalon en t=1s)
ref_lqg = ones(N_lqg, 1);
ref_lqg(t_lqg < 1) = 0;

% Perturbacion con retardo de 25 segundos
t_delay = 25;  % Retardo en segundos

% Ruido de medicion (Band-Limited White Noise)
rng(123);
noise_power = 0.0005;
v_lqg = sqrt(noise_power/Ts) * randn(N_lqg, 1);

fig3 = figure('Name', 'LQG con Perturbaciones', 'Position', [200, 200, 1400, 800]);

resultados_freq = struct();

for freq_idx = 1:length(frecuencias)
    freq = frecuencias(freq_idx);
    
    % Generar perturbacion sinusoidal con amplitud 0.2 y fase pi/2
    if freq == 0
        dy = zeros(N_lqg, 1);
    else
        dy = 0.2 * sin(freq * t_lqg' + pi/2);
    end
    
    % Aplicar retardo a la perturbacion
    dy(t_lqg < t_delay) = 0;
    
    % Simular sistema controlado con LQG
    [y_lqg, u_lqg, x_lqg, x_hat_lqg] = simular_lqg_completo(A, B, C, D, ...
        K_lqr, L_kalman, t_lqg, ref_lqg, dy, v_lqg, Ts);
    
    % Guardar resultados
    resultados_freq(freq_idx).frecuencia = freq;
    resultados_freq(freq_idx).y = y_lqg;
    resultados_freq(freq_idx).u = u_lqg;
    resultados_freq(freq_idx).dy = dy;
    
    % Graficar
    subplot(2, 3, freq_idx);
    plot(t_lqg, ref_lqg, 'k--', 'LineWidth', 1.5, 'DisplayName', 'Referencia');
    hold on;
    plot(t_lqg, y_lqg, 'b-', 'LineWidth', 1, 'DisplayName', 'Salida y');
    if freq > 0
        plot(t_lqg, dy, 'r-', 'LineWidth', 0.5, 'DisplayName', 'Perturbacion');
    end
    xlabel('', 'Interpreter', 'latex');
    ylabel('', 'Interpreter', 'latex');
    title(sprintf('Frecuencia = %.2f rad/s', freq));
    legend();
    grid on;
    ylim([-0.5, 1.5]);
end

% Grafico resumen
subplot(2, 3, 6);
hold on;
colors_freq = {'b', 'r', 'g', 'm', 'c'};
for freq_idx = 1:length(frecuencias)
    plot(t_lqg, resultados_freq(freq_idx).y, colors_freq{freq_idx}, ...
        'LineWidth', 1, 'DisplayName', sprintf('%.2f rad/s', frecuencias(freq_idx)));
end
plot(t_lqg, ref_lqg, 'k--', 'LineWidth', 2, 'DisplayName', 'Referencia');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

saveas(fig3, 'resultados/fig_lqg_perturbaciones.png');
fprintf('    [OK] Figura guardada: resultados/fig_lqg_perturbaciones.png\n\n');

%% 3.3 Analisis detallado para 3 frecuencias especificas
fprintf('3.3 Analisis detallado para frecuencias 0, 0.25 y 0.5 rad/s...\n');

freq_detalle = [0, 0.25, 0.5];

fig4 = figure('Name', 'Analisis Detallado LQG', 'Position', [250, 250, 1200, 800]);

for i = 1:3
    freq = freq_detalle(i);
    
    % Generar perturbacion
    if freq == 0
        dy = zeros(N_lqg, 1);
    else
        dy = 0.2 * sin(freq * t_lqg' + pi/2);
    end
    dy(t_lqg < t_delay) = 0;
    
    % Simular
    [y_lqg, u_lqg, ~, ~] = simular_lqg_completo(A, B, C, D, ...
        K_lqr, L_kalman, t_lqg, ref_lqg, dy, v_lqg, Ts);
    
    % Salida
    subplot(3, 3, (i-1)*3 + 1);
    plot(t_lqg, ref_lqg, 'k--', 'LineWidth', 1.5);
    hold on;
    plot(t_lqg, y_lqg, 'b-', 'LineWidth', 1);
    xlabel('', 'Interpreter', 'latex');
    ylabel('', 'Interpreter', 'latex');
    title(sprintf('Salida (w=%.2f rad/s)', freq));
    legend();
    grid on;
    
    % Control
    subplot(3, 3, (i-1)*3 + 2);
    plot(t_lqg, u_lqg, 'm-', 'LineWidth', 1);
    xlabel('', 'Interpreter', 'latex');
    ylabel('', 'Interpreter', 'latex');
    title('', 'Interpreter', 'latex');
    grid on;
    
    % Error
    subplot(3, 3, (i-1)*3 + 3);
    error_lqg = ref_lqg - y_lqg;
    plot(t_lqg, error_lqg, 'r-', 'LineWidth', 1);
    xlabel('', 'Interpreter', 'latex');
    ylabel('', 'Interpreter', 'latex');
    title('', 'Interpreter', 'latex');
    grid on;
end

saveas(fig4, 'resultados/fig_lqg_analisis_detallado.png');
fprintf('    [OK] Figura guardada: resultados/fig_lqg_analisis_detallado.png\n\n');

fprintf('>>> EJERCICIO 3 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 4: IMPLEMENTACION EN EL BICOPTER
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 4: IMPLEMENTACION BICOPTER\n');
fprintf('========================================\n\n');

%% 4.1 Generar senal de referencia para bicopter
fprintf('4.1 Generando senal de referencia...\n');

% Senal de referencia similar a practicas anteriores
N_bic = 5000;
t_bic = (0:N_bic-1)' * Ts;

ref_bic = zeros(N_bic, 1);
ref_bic(1:1000) = 0;
ref_bic(1001:2000) = 0.4;
ref_bic(2001:3000) = 0;
ref_bic(3001:4000) = -0.4;
ref_bic(4001:5000) = 0;

fprintf('    Senal de referencia para bicopter:\n');
fprintf('      0-10s: 0 rad\n');
fprintf('      10-20s: +0.4 rad\n');
fprintf('      20-30s: 0 rad\n');
fprintf('      30-40s: -0.4 rad\n');
fprintf('      40-50s: 0 rad\n\n');

%% 4.2 Simular control LQG del bicopter
fprintf('4.2 Simulando control LQG del bicopter...\n');

% Ruido de medicion realista
rng(456);
v_bic = sqrt(noise_power/Ts) * randn(N_bic, 1);

% Sin perturbacion externa
dy_bic = zeros(N_bic, 1);

% Condiciones iniciales del tracker [-0.2, -0.2, -0.2]
x_hat_init = [-0.2; -0.2];
xi_init = -0.2;

% Simular
[y_bic, u_bic, x_bic, x_hat_bic] = simular_lqg_bicopter(A, B, C, D, ...
    K_lqr, L_kalman, t_bic, ref_bic, dy_bic, v_bic, Ts, x_hat_init, xi_init);

fprintf('    [OK] Simulacion del bicopter completada\n\n');

%% 4.3 Visualizar resultados del bicopter
fprintf('4.3 Visualizando resultados del bicopter...\n');

fig5 = figure('Name', 'Control LQG Bicopter', 'Position', [300, 300, 1200, 700]);

subplot(2,2,1);
plot(t_bic, ref_bic, 'b--', 'LineWidth', 1.5, 'DisplayName', 'Referencia');
hold on;
plot(t_bic, y_bic, 'r-', 'LineWidth', 1, 'DisplayName', 'Theta');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

subplot(2,2,2);
plot(t_bic, u_bic, 'm-', 'LineWidth', 1);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;
ylim([-1.5, 1.5]);

subplot(2,2,3);
error_bic = ref_bic - y_bic;
plot(t_bic, error_bic, 'k-', 'LineWidth', 1);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

subplot(2,2,4);
plot(t_bic, x_hat_bic(:,1), 'b-', 'LineWidth', 1, 'DisplayName', 'x\_hat\_1');
hold on;
plot(t_bic, x_hat_bic(:,2), 'r-', 'LineWidth', 1, 'DisplayName', 'x\_hat\_2');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

saveas(fig5, 'resultados/fig_control_lqg_bicopter.png');
fprintf('    [OK] Figura guardada: resultados/fig_control_lqg_bicopter.png\n\n');

%% 4.4 Metricas de rendimiento
fprintf('4.4 Calculando metricas de rendimiento...\n');

RMSE_bic = sqrt(mean(error_bic.^2));
error_max_bic = max(abs(error_bic));
IAE_bic = trapz(t_bic, abs(error_bic));

% Calcular energia de control
energia_control = trapz(t_bic, u_bic.^2);

fprintf('\n    METRICAS DE CONTROL LQG (Bicopter):\n');
fprintf('    ------------------------------------\n');
fprintf('    RMSE: %.4f rad\n', RMSE_bic);
fprintf('    Error maximo: %.4f rad\n', error_max_bic);
fprintf('    IAE: %.4f\n', IAE_bic);
fprintf('    Energia de control: %.4f\n\n', energia_control);

fprintf('>>> EJERCICIO 4 COMPLETADO <<<\n\n');

%% ========================================================================
%  GUARDAR RESULTADOS
%  ========================================================================

fprintf('========================================\n');
fprintf('  GUARDANDO RESULTADOS\n');
fprintf('========================================\n\n');

% Estructura con resultados del LQR
resultados_lqr.Q = Q_lqr;
resultados_lqr.R = R_lqr;
resultados_lqr.K = K_lqr;
resultados_lqr.Kx = Kx_lqr;
resultados_lqr.Ki = Ki_lqr;
resultados_lqr.polos = e_lqr;

% Estructura con resultados del Kalman
resultados_kalman.Q = Q_kalman;
resultados_kalman.R = R_kalman;
resultados_kalman.L = L_kalman;
resultados_kalman.polos_observador = eig_obs;

% Estructura con resultados del LQG
resultados_lqg.frecuencias = frecuencias;
resultados_lqg.resultados_freq = resultados_freq;

% Estructura con metricas
metricas.RMSE = RMSE_bic;
metricas.error_max = error_max_bic;
metricas.IAE = IAE_bic;
metricas.energia_control = energia_control;

% Guardar todo
save('resultados/lqr_kalman_resultados.mat', 'resultados_lqr', 'resultados_kalman', ...
    'resultados_lqg', 'metricas', 'A', 'B', 'C', 'D', 'Ts');
fprintf('[OK] Resultados guardados en: resultados/lqr_kalman_resultados.mat\n\n');

%% ========================================================================
%  RESUMEN DE LA PRACTICA
%  ========================================================================

fprintf('========================================\n');
fprintf('  RESUMEN DE LA PRACTICA 6\n');
fprintf('========================================\n\n');

fprintf('  EJERCICIO 1: LQR con accion integral\n');
fprintf('  ------------------------------------\n');
fprintf('  Matriz Q (estados + integral):\n');
fprintf('    Qx = diag([%.0f, %.0f])\n', Q_lqr(1,1), Q_lqr(2,2));
fprintf('    Qi = %.0f\n', Q_lqr(3,3));
fprintf('  Matriz R: %.0f\n', R_lqr);
fprintf('  Ganancia K = [%.4f, %.4f, %.4f]\n\n', K_lqr(1), K_lqr(2), K_lqr(3));

fprintf('  EJERCICIO 2: Filtro de Kalman\n');
fprintf('  ----------------------------\n');
fprintf('  Matriz Q (proceso): diag([%.4f, %.4f])\n', Q_kalman(1,1), Q_kalman(2,2));
fprintf('  Matriz R (medicion): %.4f\n', R_kalman);
fprintf('  Ganancia L = [%.4f; %.4f]\n\n', L_kalman(1), L_kalman(2));

fprintf('  EJERCICIO 3: LQG Tracker\n');
fprintf('  -----------------------\n');
fprintf('  Frecuencias probadas: ');
fprintf('%.2f ', frecuencias);
fprintf('rad/s\n\n');

fprintf('  EJERCICIO 4: Control del bicopter\n');
fprintf('  ---------------------------------\n');
fprintf('  RMSE: %.4f rad\n', RMSE_bic);
fprintf('  Error maximo: %.4f rad\n', error_max_bic);
fprintf('  IAE: %.4f\n\n', IAE_bic);

fprintf('  FIGURAS GENERADAS:\n');
fprintf('  - fig_comparacion_lqr.png\n');
fprintf('  - fig_comparacion_kalman.png\n');
fprintf('  - fig_lqg_perturbaciones.png\n');
fprintf('  - fig_lqg_analisis_detallado.png\n');
fprintf('  - fig_control_lqg_bicopter.png\n\n');

fprintf('========================================\n');
fprintf('  FIN DE LA PRACTICA 6\n');
fprintf('========================================\n');

%% ========================================================================
%  FUNCIONES AUXILIARES
%  ========================================================================

function [y, u] = simular_lqr_integral(A, B, C, K, t, ref, Ts)
    % Simula sistema con LQR y accion integral
    n = size(A, 1);
    N = length(t);
    
    Kx = K(1:n);
    Ki = K(n+1:end);
    
    x = zeros(N, n);
    xi = 0;
    y = zeros(N, 1);
    u = zeros(N, 1);
    
    for k = 1:N-1
        y(k) = C * x(k,:)';
        e = ref(k) - y(k);
        u(k) = -Kx * x(k,:)' - Ki * xi;
        u(k) = max(min(u(k), 10), -10);
        
        x_dot = A * x(k,:)' + B * u(k);
        x(k+1,:) = x(k,:)' + Ts * x_dot;
        xi = xi + Ts * e;
    end
    y(N) = C * x(N,:)';
    u(N) = u(N-1);
end

function [y, u, x, x_hat] = simular_lqg_completo(A, B, C, D, K, L, t, ref, dy, v, Ts)
    % Simula sistema con controlador LQG completo
    n = size(A, 1);
    N = length(t);
    
    Kx = K(1:n);
    Ki = K(n+1:end);
    
    x = zeros(N, n);
    x_hat = zeros(N, n);
    xi = 0;
    y = zeros(N, 1);
    u = zeros(N, 1);
    
    for k = 1:N-1
        % Salida real con perturbacion y ruido
        y(k) = C * x(k,:)' + dy(k) + v(k);
        
        % Error de seguimiento
        e = ref(k) - y(k);
        
        % Control basado en estados estimados
        u(k) = -Kx * x_hat(k,:)' - Ki * xi;
        u(k) = max(min(u(k), 10), -10);
        
        % Actualizar sistema real
        x_dot = A * x(k,:)' + B * u(k);
        x(k+1,:) = x(k,:)' + Ts * x_dot;
        
        % Actualizar observador (Kalman)
        y_hat = C * x_hat(k,:)';
        x_hat_dot = A * x_hat(k,:)' + B * u(k) + L * (y(k) - dy(k) - y_hat);
        x_hat(k+1,:) = x_hat(k,:)' + Ts * x_hat_dot;
        
        % Actualizar integral
        xi = xi + Ts * e;
    end
    y(N) = C * x(N,:)' + dy(N) + v(N);
    u(N) = u(N-1);
end

function [y, u, x, x_hat] = simular_lqg_bicopter(A, B, C, D, K, L, t, ref, dy, v, Ts, x_hat_init, xi_init)
    % Simula sistema LQG para bicopter con condiciones iniciales especificas
    n = size(A, 1);
    N = length(t);
    
    Kx = K(1:n);
    Ki = K(n+1:end);
    
    x = zeros(N, n);
    x_hat = zeros(N, n);
    x_hat(1,:) = x_hat_init';
    xi = xi_init;
    y = zeros(N, 1);
    u = zeros(N, 1);
    
    for k = 1:N-1
        % Salida real con perturbacion y ruido
        y(k) = C * x(k,:)' + dy(k) + v(k);
        
        % Error de seguimiento
        e = ref(k) - y(k);
        
        % Control basado en estados estimados
        u(k) = -Kx * x_hat(k,:)' - Ki * xi;
        u(k) = max(min(u(k), 1), -1);  % Saturacion para bicopter
        
        % Actualizar sistema real
        x_dot = A * x(k,:)' + B * u(k);
        x(k+1,:) = x(k,:)' + Ts * x_dot;
        
        % Actualizar observador (Kalman)
        y_hat = C * x_hat(k,:)';
        x_hat_dot = A * x_hat(k,:)' + B * u(k) + L * (y(k) - dy(k) - y_hat);
        x_hat(k+1,:) = x_hat(k,:)' + Ts * x_hat_dot;
        
        % Actualizar integral
        xi = xi + Ts * e;
    end
    y(N) = C * x(N,:)' + dy(N) + v(N);
    u(N) = u(N-1);
end
