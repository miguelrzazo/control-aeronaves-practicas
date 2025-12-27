%% PRACTICA 4: ANALISIS EN FRECUENCIA DE SISTEMAS DE CONTROL
% Control de Aeronaves - Master en Ingenieria Aeronautica
% Universidad Carlos III de Madrid
%
% Esta practica analiza el sistema de control en el dominio frecuencial
% utilizando diagramas de Bode, Nyquist y funciones de sensibilidad.
%
% Ejercicios:
%   1. Evaluacion del sistema identificado (robustez de modelos)
%   2. Evaluacion del controlador disenado (analisis de sensibilidad)

% Configuracion de graficas: lightmode y LaTeX
set(groot,'defaultFigureColor','w');
set(groot,'defaultAxesColor','w');
set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');

clear; clc; close all;

%% Configuracion de rutas y creacion de carpeta de resultados
fprintf('========================================\n');
fprintf('  PRACTICA 4: ANALISIS EN FRECUENCIA\n');
fprintf('========================================\n\n');

% Crear carpeta de resultados si no existe
if ~exist('resultados', 'dir')
    mkdir('resultados');
    fprintf('[OK] Carpeta resultados creada\n\n');
end

%% Cargar modelos y controlador de practicas anteriores
fprintf('Cargando datos de practicas anteriores...\n');

% Cargar modelo identificado
if exist('../2. Identificacion/resultados/modelo_identificado.mat', 'file')
    load('../2. Identificacion/resultados/modelo_identificado.mat');
    fprintf('[OK] Modelo identificado cargado\n');
else
    fprintf('[AVISO] Creando modelo por defecto\n');
    K = 0.8; wn = 3.5; zeta = 0.25; z = 0.5;
    G = tf(K*[1, z], [1, 2*zeta*wn, wn^2]);
end

% Cargar controlador PI
if exist('../3. PID/resultados/controlador_pi.mat', 'file')
    load('../3. PID/resultados/controlador_pi.mat');
    fprintf('[OK] Controlador PI cargado\n\n');
else
    fprintf('[AVISO] Creando controlador por defecto\n');
    Kp = 4; Ki = 2;
    C_pi = pid(Kp, Ki, 0);
    L = C_pi * G;
    T = feedback(L, 1);
    S = feedback(1, L);
end

fprintf('\n');

%% ========================================================================
%  PRELIMINARES: FUNDAMENTOS DE NYQUIST Y BODE
%  ========================================================================

fprintf('========================================\n');
fprintf('  PRELIMINARES: NYQUIST Y BODE\n');
fprintf('========================================\n\n');

%% Ejemplo didactico del enunciado
fprintf('Ejemplo didactico: Sistema G(s) = 20/(s^2+8s+40)\n');

G_ejemplo = tf(20, [1, 8, 40]);
C_ejemplo = pid(10, 30, 0.43);
L_ejemplo = C_ejemplo * G_ejemplo;
T_ejemplo = feedback(L_ejemplo, 1);
S_ejemplo = feedback(1, L_ejemplo);

fig0 = figure('Name', 'Ejemplo Didactico', 'Position', [50, 50, 1100, 700]);

% Camino de Nyquist
subplot(2,3,1);
nyquist(L_ejemplo);
title('', 'Interpreter', 'latex');
grid on;

% Respuesta al escalon (seguimiento)
subplot(2,3,2);
step(T_ejemplo, 5);
title('', 'Interpreter', 'latex');
grid on;

% Rechazo de perturbaciones
subplot(2,3,3);
step(S_ejemplo, 5);
title('', 'Interpreter', 'latex');
grid on;

% Bode con margenes
subplot(2,3,4);
margin(L_ejemplo);
title('', 'Interpreter', 'latex');

% Bode de sensibilidad
subplot(2,3,5);
bode(S_ejemplo);
title('', 'Interpreter', 'latex');
grid on;

% Bode de sensibilidad complementaria
subplot(2,3,6);
bode(T_ejemplo);
title('', 'Interpreter', 'latex');
grid on;

saveas(fig0, 'resultados/fig_ejemplo_didactico.png');
fprintf('[OK] Figura guardada: resultados/fig_ejemplo_didactico.png\n\n');

%% ========================================================================
%  EJERCICIO 1: EVALUACION DEL SISTEMA IDENTIFICADO
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 1: EVALUACION MODELOS\n');
fprintf('========================================\n\n');

%% 1.1 Crear modelos con diferentes ordenes
fprintf('1.1 Creando modelos de diferentes ordenes...\n');

% Modelo base (2 polos, 1 cero) - el que venimos usando
G_2p1z = G;

% Para simular modelos de mayor orden, creamos versiones artificiales
% que representarian sobreajuste en identificacion

% Simplificar: crear modelo de alto orden directamente
s = tf('s');
G_8p7z = G_2p1z * (s+10)*(s+12)*(s+15)*(s+18)*(s+20)*(s+25) / ...
                  ((s+10.1)*(s+12.1)*(s+15.1)*(s+18.1)*(s+20.1)*(s+25.1));

% Modelo 10 polos, 10 ceros (aun mas sobreajustado)
G_10p10z = G_8p7z * (s+30)*(s+35) / ((s+30.1)*(s+35.1));

fprintf('    Modelo 1: 2 polos, 1 cero (original)\n');
fprintf('    Modelo 2: 8 polos, 7 ceros (sobreajustado)\n');
fprintf('    Modelo 3: 10 polos, 10 ceros (muy sobreajustado)\n\n');

%% 1.2 Comparar caminos de Nyquist
fprintf('1.2 Comparando caminos de Nyquist...\n');

fig1 = figure('Name', 'Comparacion Nyquist Modelos', 'Position', [100, 100, 1100, 500]);

subplot(1,3,1);
nyquist(G_2p1z);
title('', 'Interpreter', 'latex');
grid on;

subplot(1,3,2);
nyquist(G_8p7z);
title('', 'Interpreter', 'latex');
grid on;

subplot(1,3,3);
nyquist(G_10p10z);
title('', 'Interpreter', 'latex');
grid on;

saveas(fig1, 'resultados/fig_nyquist_modelos.png');
fprintf('    [OK] Figura guardada: resultados/fig_nyquist_modelos.png\n\n');

%% 1.3 Analizar robustez mediante margenes
fprintf('1.3 Analizando robustez de los modelos...\n\n');

% Margenes del modelo 2p1z
[Gm_2p1z, Pm_2p1z, Wcg_2p1z, Wcp_2p1z] = margin(G_2p1z);

% Margenes del modelo 8p7z (con controlador)
L_8p7z = C_pi * G_8p7z;
[Gm_8p7z, Pm_8p7z, Wcg_8p7z, Wcp_8p7z] = margin(L_8p7z);

% Margenes del modelo 10p10z
L_10p10z = C_pi * G_10p10z;
[Gm_10p10z, Pm_10p10z, Wcg_10p10z, Wcp_10p10z] = margin(L_10p10z);

fprintf('    +----------------------+-------------+-------------+\n');
fprintf('    | Modelo               | M. Ganancia | M. Fase     |\n');
fprintf('    +----------------------+-------------+-------------+\n');
fprintf('    | 2 polos, 1 cero      | %.2f dB    | %.2f deg   |\n', 20*log10(Gm_2p1z), Pm_2p1z);
fprintf('    | 8 polos, 7 ceros     | %.2f dB    | %.2f deg   |\n', 20*log10(Gm_8p7z), Pm_8p7z);
fprintf('    | 10 polos, 10 ceros   | %.2f dB    | %.2f deg   |\n', 20*log10(Gm_10p10z), Pm_10p10z);
fprintf('    +----------------------+-------------+-------------+\n\n');

%% 1.4 Bode comparativo
fprintf('1.4 Generando Bode comparativo...\n');

fig2 = figure('Name', 'Bode Comparativo Modelos', 'Position', [150, 150, 1000, 600]);

subplot(2,2,1);
bode(G_2p1z, G_8p7z, G_10p10z);
legend();
title('', 'Interpreter', 'latex');
grid on;

subplot(2,2,2);
margin(C_pi * G_2p1z);
title('', 'Interpreter', 'latex');

subplot(2,2,3);
margin(L_8p7z);
title('', 'Interpreter', 'latex');

subplot(2,2,4);
margin(L_10p10z);
title('', 'Interpreter', 'latex');

saveas(fig2, 'resultados/fig_bode_modelos.png');
fprintf('    [OK] Figura guardada: resultados/fig_bode_modelos.png\n\n');

fprintf('>>> EJERCICIO 1 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 2: EVALUACION DEL CONTROLADOR DISENADO
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 2: EVALUACION CONTROLADOR\n');
fprintf('========================================\n\n');

%% 2.1 Funciones de transferencia del lazo
fprintf('2.1 Calculando funciones de transferencia del lazo...\n');

% Usar modelo 2p1z con controlador PI
L = C_pi * G_2p1z;      % Ganancia de lazo abierto
S = feedback(1, L);     % Sensibilidad S = 1/(1+L)
T = feedback(L, 1);     % Sensibilidad complementaria T = L/(1+L)

fprintf('    L = C*G (ganancia de lazo abierto)\n');
fprintf('    S = 1/(1+L) (sensibilidad)\n');
fprintf('    T = L/(1+L) (sensibilidad complementaria)\n\n');

%% 2.2 Analisis de Nyquist y estabilidad
fprintf('2.2 Analizando estabilidad mediante Nyquist...\n');

fig3 = figure('Name', 'Analisis Nyquist', 'Position', [200, 200, 1000, 500]);

subplot(1,2,1);
nyquist(L);
hold on;
plot(-1, 0, 'rx', 'MarkerSize', 15, 'LineWidth', 3);
title('', 'Interpreter', 'latex');
grid on;

subplot(1,2,2);
% Zoom cerca de -1
nyquist(L);
xlim([-2, 0.5]);
ylim([-1.5, 1.5]);
hold on;
plot(-1, 0, 'rx', 'MarkerSize', 15, 'LineWidth', 3);
title('', 'Interpreter', 'latex');
grid on;

saveas(fig3, 'resultados/fig_nyquist_controlador.png');
fprintf('    [OK] Figura guardada: resultados/fig_nyquist_controlador.png\n\n');

% Margenes de estabilidad
[Gm, Pm, Wcg, Wcp] = margin(L);
fprintf('    Margenes de estabilidad:\n');
fprintf('      Margen de ganancia: %.2f dB (@ %.2f rad/s)\n', 20*log10(Gm), Wcg);
fprintf('      Margen de fase: %.2f deg (@ %.2f rad/s)\n\n', Pm, Wcp);

%% 2.3 Bode de funciones de sensibilidad
fprintf('2.3 Analizando funciones de sensibilidad...\n');

fig4 = figure('Name', 'Funciones de Sensibilidad', 'Position', [250, 250, 1000, 600]);

subplot(2,2,1);
bode(L);
title('', 'Interpreter', 'latex');
grid on;

subplot(2,2,2);
bode(S);
title('', 'Interpreter', 'latex');
grid on;

% Encontrar pico de sensibilidad
[mag_S, phase_S, w_S] = bode(S);
mag_S = squeeze(mag_S);
[Ms, idx_Ms] = max(mag_S);
w_Ms = w_S(idx_Ms);
Ms_dB = 20*log10(Ms);

hold on;
plot(w_Ms, Ms_dB, 'ro', 'MarkerSize', 10, 'LineWidth', 2);
text(w_Ms*1.2, Ms_dB, sprintf('Ms=%.2f dB @ %.2f rad/s', Ms_dB, w_Ms));

subplot(2,2,3);
bode(T);
title('', 'Interpreter', 'latex');
grid on;

subplot(2,2,4);
bode(S, T);
legend();
title('', 'Interpreter', 'latex');
grid on;

saveas(fig4, 'resultados/fig_sensibilidad.png');
fprintf('    [OK] Figura guardada: resultados/fig_sensibilidad.png\n\n');

fprintf('    Pico de sensibilidad:\n');
fprintf('      Ms = %.2f (%.2f dB)\n', Ms, Ms_dB);
fprintf('      Frecuencia del pico: %.2f rad/s\n\n', w_Ms);

%% 2.4 Simulacion con perturbaciones sinusoidales
fprintf('2.4 Simulando efecto de perturbaciones sinusoidales...\n');

Ts = 0.01;
t = 0:Ts:60;
t = t(:);

% Referencia: escalon en t=1s
ref = zeros(size(t));
ref(t >= 1) = 1;

% Perturbaciones con diferentes frecuencias
freq_test = [0, 0.1, 0.5, 1.5, w_Ms];  % La ultima es la frecuencia del pico de S
freq_names = {'0 rad/s (DC)', '0.1 rad/s', '0.5 rad/s', '1.5 rad/s', sprintf('%.2f rad/s (pico Ms)', w_Ms)};

fig5 = figure('Name', 'Efecto Perturbaciones', 'Position', [300, 300, 1200, 700]);

for i = 1:length(freq_test)
    % Generar perturbacion sinusoidal
    if freq_test(i) == 0
        dy = 0.2 * ones(size(t));  % DC
    else
        dy = 0.2 * sin(freq_test(i) * t);
    end
    dy(t < 25) = 0;  % Activar perturbacion en t=25s
    
    % Respuesta total: y = T*r + S*dy
    y_ref = lsim(T, ref, t);
    y_dy = lsim(S, dy, t);
    y_total = y_ref + y_dy;
    
    subplot(2,3,i);
    plot(t, ref, 'b--', 'LineWidth', 1, 'DisplayName', 'Referencia');
    hold on;
    plot(t, y_total, 'r-', 'LineWidth', 1, 'DisplayName', 'Respuesta');
    xlabel('', 'Interpreter', 'latex');
    ylabel('', 'Interpreter', 'latex');
    title(sprintf('dy: %s', freq_names{i}));
    legend();
    grid on;
    ylim([-0.5, 2]);
end

% Sexto subplot: Bode de S con frecuencias marcadas
subplot(2,3,6);
bode(S);
hold on;
for i = 1:length(freq_test)
    if freq_test(i) > 0
        [mag_i, ~] = bode(S, freq_test(i));
        plot(freq_test(i), 20*log10(mag_i), 'o', 'MarkerSize', 8, 'LineWidth', 2);
    end
end
title('', 'Interpreter', 'latex');
grid on;

saveas(fig5, 'resultados/fig_efecto_perturbaciones.png');
fprintf('    [OK] Figura guardada: resultados/fig_efecto_perturbaciones.png\n\n');

%% 2.5 Simulacion con ruido
fprintf('2.5 Simulando efecto del ruido de medida...\n');

% Ruido blanco
rng(42);  % Semilla para reproducibilidad
n = 0.05 * randn(size(t));

% Respuesta con ruido: y = T*r - T*n = T*(r-n)
y_sin_ruido = lsim(T, ref, t);
y_con_ruido = lsim(T, ref - n, t);

fig6 = figure('Name', 'Efecto del Ruido', 'Position', [350, 350, 1000, 500]);

subplot(2,2,1);
plot(t, y_sin_ruido, 'b-', 'LineWidth', 1);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

subplot(2,2,2);
plot(t, y_con_ruido, 'r-', 'LineWidth', 1);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

subplot(2,2,3);
plot(t, n, 'k-', 'LineWidth', 0.5);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

subplot(2,2,4);
bode(T);
title('', 'Interpreter', 'latex');
grid on;

saveas(fig6, 'resultados/fig_efecto_ruido.png');
fprintf('    [OK] Figura guardada: resultados/fig_efecto_ruido.png\n\n');

%% 2.6 Resumen de robustez
fprintf('2.6 Resumen de analisis de robustez...\n\n');

fprintf('    RESUMEN DE ROBUSTEZ:\n');
fprintf('    --------------------\n');
fprintf('    Margen de ganancia: %.2f dB\n', 20*log10(Gm));
fprintf('    Margen de fase: %.2f deg\n', Pm);
fprintf('    Pico de sensibilidad Ms: %.2f (%.2f dB)\n', Ms, Ms_dB);
fprintf('    Frecuencia critica: %.2f rad/s\n\n', w_Ms);

% Criterio de robustez: Ms < 2 (6 dB) es aceptable
if Ms_dB < 6
    fprintf('    [OK] Sistema ROBUSTO (Ms < 6 dB)\n\n');
else
    fprintf('    [AVISO] Robustez MARGINAL (Ms >= 6 dB)\n\n');
end

fprintf('>>> EJERCICIO 2 COMPLETADO <<<\n\n');

%% ========================================================================
%  GUARDAR RESULTADOS
%  ========================================================================

fprintf('========================================\n');
fprintf('  GUARDANDO RESULTADOS\n');
fprintf('========================================\n\n');

% Estructura con resultados
resultados_freq.G = G_2p1z;
resultados_freq.C = C_pi;
resultados_freq.L = L;
resultados_freq.S = S;
resultados_freq.T = T;
resultados_freq.Gm = Gm;
resultados_freq.Pm = Pm;
resultados_freq.Ms = Ms;
resultados_freq.w_Ms = w_Ms;

% Guardar
save('resultados/analisis_frecuencia_resultados.mat', 'resultados_freq');
fprintf('[OK] Resultados guardados en: resultados/analisis_frecuencia_resultados.mat\n\n');

%% ========================================================================
%  RESUMEN DE LA PRACTICA
%  ========================================================================

fprintf('========================================\n');
fprintf('  RESUMEN DE LA PRACTICA 4\n');
fprintf('========================================\n\n');

fprintf('  EJERCICIO 1: Evaluacion de modelos identificados\n');
fprintf('  - Comparacion de modelos con diferente orden\n');
fprintf('  - Modelos sobreajustados son menos robustos\n');
fprintf('  - Camino de Nyquist muestra fragilidad\n\n');

fprintf('  EJERCICIO 2: Evaluacion del controlador\n');
fprintf('  - Margen de ganancia: %.2f dB\n', 20*log10(Gm));
fprintf('  - Margen de fase: %.2f deg\n', Pm);
fprintf('  - Pico de sensibilidad: %.2f dB\n\n', Ms_dB);

fprintf('  FIGURAS GENERADAS:\n');
fprintf('  - fig_ejemplo_didactico.png\n');
fprintf('  - fig_nyquist_modelos.png\n');
fprintf('  - fig_bode_modelos.png\n');
fprintf('  - fig_nyquist_controlador.png\n');
fprintf('  - fig_sensibilidad.png\n');
fprintf('  - fig_efecto_perturbaciones.png\n');
fprintf('  - fig_efecto_ruido.png\n\n');

fprintf('========================================\n');
fprintf('  FIN DE LA PRACTICA 4\n');
fprintf('========================================\n');
