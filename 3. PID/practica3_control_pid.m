%% PRACTICA 3: DISENO DE CONTROLADORES PID MEDIANTE LUGAR DE LAS RAICES
% Control de Aeronaves - Master en Ingenieria Aeronautica
% Universidad Carlos III de Madrid
%
% Esta practica disena controladores PID utilizando el lugar de las raices
% y la herramienta rltool de MATLAB.
%
% Ejercicios:
%   1. Diseno mediante rltool (analisis de sensibilidad)
%   2. Implementacion del lazo de control

% Configuracion de graficas: lightmode y LaTeX
set(groot,'defaultFigureColor','w');
set(groot,'defaultAxesColor','w');
set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');

clear; clc; close all;

%% Configuracion de rutas y creacion de carpeta de resultados
fprintf('========================================\n');
fprintf('  PRACTICA 3: CONTROL PID\n');
fprintf('========================================\n\n');

% Crear carpeta de resultados si no existe
if ~exist('resultados', 'dir')
    mkdir('resultados');
    fprintf('[OK] Carpeta resultados creada\n\n');
end

%% Cargar modelo identificado de la practica 2
fprintf('Cargando modelo identificado...\n');

% Intentar cargar modelo de practica 2
if exist('../2. Identificacion/resultados/modelo_identificado.mat', 'file')
    load('../2. Identificacion/resultados/modelo_identificado.mat', 'G');
    fprintf('[OK] Modelo cargado desde Practica 2\n\n');
else
    % Crear modelo por defecto si no existe
    fprintf('[AVISO] Modelo no encontrado. Usando modelo por defecto.\n');
    K = 0.8;
    wn = 3.5;
    zeta = 0.25;
    z = 0.5;
    num = K * [1, z];
    den = [1, 2*zeta*wn, wn^2];
    G = tf(num, den);
    fprintf('[OK] Modelo por defecto creado\n\n');
end

% Mostrar modelo
fprintf('Funcion de transferencia del sistema:\n');
disp(G);

%% ========================================================================
%  EJERCICIO 1: DISENO MEDIANTE RLTOOL
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 1: DISENO CON RLTOOL\n');
fprintf('========================================\n\n');

%% 1.1 Analisis del sistema en lazo abierto
fprintf('1.1 Analizando sistema en lazo abierto...\n');

% Polos y ceros del sistema
polos_G = pole(G);
ceros_G = zero(G);

fprintf('    Polos del sistema:\n');
for i = 1:length(polos_G)
    if imag(polos_G(i)) ~= 0
        fprintf('      p%d = %.4f + %.4fj\n', i, real(polos_G(i)), imag(polos_G(i)));
    else
        fprintf('      p%d = %.4f\n', i, polos_G(i));
    end
end
fprintf('    Ceros del sistema:\n');
for i = 1:length(ceros_G)
    fprintf('      z%d = %.4f\n', i, ceros_G(i));
end
fprintf('\n');

%% 1.2 Controlador proporcional (solo ganancia K)
fprintf('1.2 Diseno de controlador proporcional...\n\n');

% Probar diferentes ganancias
K_values = [0.5, 1, 2, 5, 10];
fig1 = figure('Name', 'Efecto Ganancia Proporcional', 'Position', [100, 100, 1000, 600]);

% Lugar de las raices
subplot(2,2,1);
rlocus(G);
title('', 'Interpreter', 'latex');
grid on;

% Respuesta a escalon para diferentes K
subplot(2,2,2);
hold on;
colors = lines(length(K_values));
legends = cell(length(K_values), 1);
for i = 1:length(K_values)
    K = K_values(i);
    C = K;
    T = feedback(C*G, 1);
    [y, t_step] = step(T, 10);
    plot(t_step, y, 'Color', colors(i,:), 'LineWidth', 1.5);
    legends{i} = sprintf('K = %.1f', K);
end
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend('', 'Interpreter', 'latex');
grid on;

% Rechazo de perturbaciones (S = 1/(1+L))
subplot(2,2,3);
hold on;
for i = 1:length(K_values)
    K = K_values(i);
    C = K;
    S = feedback(1, C*G);  % Sensibilidad S = 1/(1+CG)
    [y, t_step] = step(S, 10);
    plot(t_step, y, 'Color', colors(i,:), 'LineWidth', 1.5);
end
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend('', 'Interpreter', 'latex');
grid on;

% Bode de sensibilidad
subplot(2,2,4);
hold on;
for i = 1:length(K_values)
    K = K_values(i);
    C = K;
    S = feedback(1, C*G);
    bode(S);
end
title('', 'Interpreter', 'latex');
legend('', 'Interpreter', 'latex');
grid on;

saveas(fig1, 'resultados/fig_controlador_proporcional.png');
fprintf('    [OK] Figura guardada: resultados/fig_controlador_proporcional.png\n\n');

%% 1.3 Diseno de ganancia feedforward (F)
fprintf('1.3 Diseno de ganancia feedforward...\n');

% Con C=1, obtener valor en estado estacionario
C = 1;
T_unity = feedback(C*G, 1);
info_ss = dcgain(T_unity);
F = 1 / info_ss;

fprintf('    Ganancia en DC del sistema (C=1): %.4f\n', info_ss);
fprintf('    Ganancia feedforward F = 1/y_ss = %.4f\n\n', F);

% Comparar con y sin feedforward
fig2 = figure('Name', 'Efecto Feedforward', 'Position', [150, 150, 900, 400]);

subplot(1,2,1);
% Sin feedforward
T_sin_F = feedback(G, 1);
% Con feedforward
T_con_F = F * T_sin_F;
step(T_sin_F, T_con_F, 10);
legend('Sin F (F=1)', sprintf('Con F=%.2f', F));
title('', 'Interpreter', 'latex');
grid on;

subplot(1,2,2);
% Sensibilidad (no afectada por F)
S = feedback(1, G);
step(S, 10);
title('', 'Interpreter', 'latex');
grid on;

saveas(fig2, 'resultados/fig_feedforward.png');
fprintf('    [OK] Figura guardada: resultados/fig_feedforward.png\n\n');

%% 1.4 Diseno de controlador PI
fprintf('1.4 Diseno de controlador PI...\n\n');

% Estructura PI: C(s) = Kp + Ki/s = (Ki + Kp*s)/s
%En rltool: C(s) = K*(s - Location)/s

% Parametros iniciales de diseno
% Objetivo: buenos seguimiento y rechazo de perturbaciones

% Valores de diseno (ajustar segun lugar de las raices)
K_pi = 2;           % Ganancia del controlador
Location = -0.5;    % Posicion del cero

% Convertir a ganancias PI tradicionales
Kp = K_pi / (-Location);
Ki = K_pi;

fprintf('    Parametros del lugar de las raices:\n');
fprintf('      K = %.4f\n', K_pi);
fprintf('      Location (cero) = %.4f\n', Location);
fprintf('    Ganancias PI equivalentes:\n');
fprintf('      Kp = %.4f\n', Kp);
fprintf('      Ki = %.4f\n\n', Ki);

% Crear controlador PI
C_pi = pid(Kp, Ki, 0);
fprintf('    Controlador PI:\n');
disp(C_pi);

%% 1.5 Analisis del sistema controlado con PI
fprintf('1.5 Analizando sistema controlado con PI...\n');

% Funciones de transferencia en lazo cerrado
L = C_pi * G;           % Ganancia de lazo abierto
T = feedback(L, 1);     % Funcion de transferencia en lazo cerrado
S = feedback(1, L);     % Sensibilidad
T_comp = -feedback(L, 1);  % Sensibilidad complementaria

% Polos del sistema en lazo cerrado
polos_CL = pole(T);
fprintf('    Polos en lazo cerrado:\n');
for i = 1:length(polos_CL)
    if imag(polos_CL(i)) ~= 0
        fprintf('      p%d = %.4f + %.4fj\n', i, real(polos_CL(i)), imag(polos_CL(i)));
    else
        fprintf('      p%d = %.4f\n', i, polos_CL(i));
    end
end
fprintf('\n');

% Figura de analisis completo
fig3 = figure('Name', 'Analisis Sistema Controlado PI', 'Position', [200, 200, 1000, 700]);

% Lugar de las raices
subplot(2,3,1);
rlocus(C_pi * G);
hold on;
plot(real(polos_CL), imag(polos_CL), 'rx', 'MarkerSize', 10, 'LineWidth', 2);
title('', 'Interpreter', 'latex');
grid on;

% Mapa de polos y ceros
subplot(2,3,2);
pzmap(T);
title('', 'Interpreter', 'latex');
grid on;

% Respuesta al escalon (r2y)
subplot(2,3,3);
step(T, 10);
title('', 'Interpreter', 'latex');
grid on;

% Respuesta a perturbacion (dy2y = S)
subplot(2,3,4);
step(S, 10);
title('', 'Interpreter', 'latex');
grid on;

% Bode de L (ganancia de lazo)
subplot(2,3,5);
margin(L);
title('', 'Interpreter', 'latex');

% Bode de S y T
subplot(2,3,6);
bode(S, T);
legend('S (sensibilidad)', 'T (complementaria)');
title('', 'Interpreter', 'latex');
grid on;

saveas(fig3, 'resultados/fig_analisis_pi.png');
fprintf('    [OK] Figura guardada: resultados/fig_analisis_pi.png\n\n');

%% 1.6 Caracteristicas de la respuesta
fprintf('1.6 Caracteristicas de la respuesta al escalon:\n');

info = stepinfo(T);
fprintf('      Tiempo de subida: %.3f s\n', info.RiseTime);
fprintf('      Tiempo de establecimiento: %.3f s\n', info.SettlingTime);
fprintf('      Sobreoscilacion: %.2f %%\n', info.Overshoot);
fprintf('      Error en estado estacionario: %.4f\n\n', 1 - dcgain(T));

% Margenes de estabilidad
[Gm, Pm, Wcg, Wcp] = margin(L);
fprintf('    Margenes de estabilidad:\n');
fprintf('      Margen de ganancia: %.2f dB (@ %.2f rad/s)\n', 20*log10(Gm), Wcg);
fprintf('      Margen de fase: %.2f deg (@ %.2f rad/s)\n\n', Pm, Wcp);

fprintf('>>> EJERCICIO 1 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 2: IMPLEMENTACION DEL LAZO DE CONTROL
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 2: IMPLEMENTACION LAZO\n');
fprintf('========================================\n\n');

%% 2.1 Generar senal de referencia
fprintf('2.1 Generando senal de referencia...\n');

Ts = 0.01;              % Periodo de muestreo
N = 5000;               % Numero de muestras
t = (0:N-1)' * Ts;      % Vector de tiempo

% Senal de referencia segun enunciado
ref = zeros(N, 1);
ref(1:1000) = 0;        % 0-10s: 0 rad
ref(1001:2000) = 0.4;   % 10-20s: +0.4 rad
ref(2001:3000) = 0;     % 20-30s: 0 rad
ref(3001:4000) = -0.4;  % 30-40s: -0.4 rad
ref(4001:5000) = 0;     % 40-50s: 0 rad

fprintf('    Senal de referencia:\n');
fprintf('      0-10s: 0 rad\n');
fprintf('      10-20s: +0.4 rad\n');
fprintf('      20-30s: 0 rad\n');
fprintf('      30-40s: -0.4 rad\n');
fprintf('      40-50s: 0 rad\n\n');

%% 2.2 Simular sistema controlado
fprintf('2.2 Simulando sistema controlado...\n');

% Simular respuesta del sistema en lazo cerrado
y = lsim(T, ref, t);

% Anadir ruido de medida
ruido = 0.01 * randn(N, 1);
y_ruidoso = y + ruido;

% Calcular senal de control
e = ref - y_ruidoso;
u = lsim(C_pi, e, t);

fprintf('    [OK] Simulacion completada\n\n');

%% 2.3 Visualizar resultados de control
fprintf('2.3 Visualizando resultados de control...\n');

fig4 = figure('Name', 'Control PID - Simulacion', 'Position', [250, 250, 1000, 600]);

% Seguimiento de referencia
subplot(3,1,1);
plot(t, ref, 'b--', 'LineWidth', 1.5, 'DisplayName', 'Referencia');
hold on;
plot(t, y_ruidoso, 'r-', 'LineWidth', 1, 'DisplayName', 'Salida');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend('', 'Interpreter', 'latex');
grid on;

% Error de seguimiento
subplot(3,1,2);
plot(t, e, 'k-', 'LineWidth', 1);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

% Senal de control
subplot(3,1,3);
plot(t, u, 'm-', 'LineWidth', 1);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

saveas(fig4, 'resultados/fig_control_pid_simulacion.png');
fprintf('    [OK] Figura guardada: resultados/fig_control_pid_simulacion.png\n\n');

%% 2.4 Metricas de control
fprintf('2.4 Calculando metricas de control...\n');

% Error cuadratico medio
RMSE = sqrt(mean(e.^2));
% Error maximo
error_max = max(abs(e));
% Indice IAE (Integral del error absoluto)
IAE = trapz(t, abs(e));
% Indice ISE (Integral del error cuadratico)
ISE = trapz(t, e.^2);

fprintf('\n    METRICAS DE CONTROL:\n');
fprintf('    ---------------------\n');
fprintf('    RMSE: %.4f rad\n', RMSE);
fprintf('    Error maximo: %.4f rad\n', error_max);
fprintf('    IAE: %.4f\n', IAE);
fprintf('    ISE: %.4f\n\n', ISE);

%% 2.5 Analisis adicional con perturbaciones (Opcional)
fprintf('2.5 Simulacion con perturbacion y ruido...\n');

% Simular con perturbacion escalon
t_sim = 0:Ts:50;
% Referencia: escalon en t=1s
ref_sim = zeros(size(t_sim))';
ref_sim(t_sim >= 1) = 1;

% Perturbacion: escalon en t=25s
dy_sim = zeros(size(t_sim))';
dy_sim(t_sim >= 25) = 0.5;

% Ruido de medida (ruido blanco)
n_sim = 0.02 * randn(length(t_sim), 1);

% Respuesta total: y = T*r + S*dy - T*n
y_ref = lsim(T, ref_sim, t_sim);
y_dy = lsim(S, dy_sim, t_sim);
y_total = y_ref + y_dy + lsim(-T, n_sim, t_sim);

fig5 = figure('Name', 'Control con Perturbaciones', 'Position', [300, 300, 1000, 500]);

subplot(2,1,1);
plot(t_sim, ref_sim, 'b--', 'LineWidth', 1.5, 'DisplayName', 'Referencia');
hold on;
plot(t_sim, y_ref, 'r-', 'LineWidth', 1, 'DisplayName', 'Respuesta (sin dy)');
plot(t_sim, y_total, 'g-', 'LineWidth', 1, 'DisplayName', 'Respuesta (con dy+ruido)');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend('', 'Interpreter', 'latex');
grid on;

subplot(2,1,2);
plot(t_sim, dy_sim, 'k-', 'LineWidth', 1.5, 'DisplayName', 'Perturbacion');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

saveas(fig5, 'resultados/fig_control_perturbaciones.png');
fprintf('    [OK] Figura guardada: resultados/fig_control_perturbaciones.png\n\n');

fprintf('>>> EJERCICIO 2 COMPLETADO <<<\n\n');

%% ========================================================================
%  GUARDAR RESULTADOS
%  ========================================================================

fprintf('========================================\n');
fprintf('  GUARDANDO RESULTADOS\n');
fprintf('========================================\n\n');

% Estructura con resultados
resultados_pid.G = G;
resultados_pid.C_pi = C_pi;
resultados_pid.Kp = Kp;
resultados_pid.Ki = Ki;
resultados_pid.T = T;
resultados_pid.S = S;
resultados_pid.L = L;
resultados_pid.polos_CL = polos_CL;
resultados_pid.Gm = Gm;
resultados_pid.Pm = Pm;
resultados_pid.metricas.RMSE = RMSE;
resultados_pid.metricas.error_max = error_max;
resultados_pid.metricas.IAE = IAE;
resultados_pid.metricas.ISE = ISE;

% Guardar
save('resultados/control_pid_resultados.mat', 'resultados_pid');
fprintf('[OK] Resultados guardados en: resultados/control_pid_resultados.mat\n\n');

% Guardar controlador para practicas posteriores
save('resultados/controlador_pi.mat', 'C_pi', 'Kp', 'Ki', 'T', 'S', 'L');
fprintf('[OK] Controlador guardado en: resultados/controlador_pi.mat\n\n');

%% ========================================================================
%  RESUMEN DE LA PRACTICA
%  ========================================================================

fprintf('========================================\n');
fprintf('  RESUMEN DE LA PRACTICA 3\n');
fprintf('========================================\n\n');

fprintf('  EJERCICIO 1: Diseno con rltool\n');
fprintf('  - Controlador PI disenado\n');
fprintf('  - Kp = %.4f, Ki = %.4f\n', Kp, Ki);
fprintf('  - Margen de fase: %.2f deg\n', Pm);
fprintf('  - Margen de ganancia: %.2f dB\n\n', 20*log10(Gm));

fprintf('  EJERCICIO 2: Implementacion del lazo\n');
fprintf('  - Seguimiento de referencia verificado\n');
fprintf('  - RMSE: %.4f rad\n', RMSE);
fprintf('  - Error maximo: %.4f rad\n\n', error_max);

fprintf('  FIGURAS GENERADAS:\n');
fprintf('  - fig_controlador_proporcional.png\n');
fprintf('  - fig_feedforward.png\n');
fprintf('  - fig_analisis_pi.png\n');
fprintf('  - fig_control_pid_simulacion.png\n');
fprintf('  - fig_control_perturbaciones.png\n\n');

fprintf('========================================\n');
fprintf('  FIN DE LA PRACTICA 3\n');
fprintf('========================================\n');
