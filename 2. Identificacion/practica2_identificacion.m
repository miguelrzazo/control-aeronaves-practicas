%% PRACTICA 2: IDENTIFICACION DEL SISTEMA BICOPTER
% Control de Aeronaves - Master en Ingenieria Aeronautica
% Universidad Carlos III de Madrid
%
% Esta practica realiza la identificacion del modelo dinamico del bicopter
% utilizando tecnicas de identificacion de sistemas.
%
% Ejercicios:
%   1. Generacion de senal PRBS y adquisicion de datos
%   2. Identificacion de funcion de transferencia
%   3. Validacion del modelo identificado
%   4. Identificacion en espacio de estados

% Configuracion de graficas: lightmode y LaTeX
set(groot,'defaultFigureColor','w');
set(groot,'defaultAxesColor','w');
set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');

clear; clc; close all;

%% Configuracion de rutas y creacion de carpeta de resultados
fprintf('========================================\n');
fprintf('  PRACTICA 2: IDENTIFICACION\n');
fprintf('========================================\n\n');

% Crear carpeta de resultados si no existe
if ~exist('resultados', 'dir')
    mkdir('resultados');
    fprintf('[OK] Carpeta resultados creada\n\n');
end

%% ========================================================================
%  EJERCICIO 1: GENERACION DE SENAL PRBS Y ADQUISICION DE DATOS
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 1: SENAL PRBS\n');
fprintf('========================================\n\n');

%% 1.1 Parametros del experimento
fprintf('1.1 Configuracion de parametros...\n');

Ts = 0.01;              % Periodo de muestreo [s]
N = 5000;               % Numero de muestras
t = (0:N-1)' * Ts;      % Vector de tiempo

fprintf('    Periodo de muestreo: %.3f s\n', Ts);
fprintf('    Numero de muestras: %d\n', N);
fprintf('    Tiempo total: %.1f s\n\n', N*Ts);

%% 1.2 Generacion de senal PRBS
fprintf('1.2 Generando senal PRBS...\n');

% Generar senal PRBS usando idinput del System Identification Toolbox
% PRBS: Pseudo-Random Binary Signal
prbs_order = 8;         % Orden del registro de desplazamiento
prbs_levels = [-0.3, 0.3];  % Niveles de la senal [rad]

% Generar PRBS
u_prbs = idinput(N, 'prbs', [0 1], prbs_levels);

fprintf('    Orden PRBS: %d\n', prbs_order);
fprintf('    Niveles: [%.2f, %.2f] rad\n', prbs_levels(1), prbs_levels(2));
fprintf('    [OK] Senal PRBS generada\n\n');

%% 1.3 Visualizar senal PRBS
fprintf('1.3 Visualizando senal PRBS...\n');

fig1 = figure('Name', 'Senal PRBS', 'Position', [100, 100, 900, 400]);
subplot(2,1,1);
plot(t, u_prbs, 'b-', 'LineWidth', 1);
xlabel('Tiempo [s]', 'Interpreter', 'latex');
ylabel('Entrada u [rad]', 'Interpreter', 'latex');
title('Senal PRBS de Entrada', 'Interpreter', 'latex');
grid on;
ylim([-0.5, 0.5]);

subplot(2,1,2);
plot(t(1:500), u_prbs(1:500), 'b-', 'LineWidth', 1);
xlabel('Tiempo [s]', 'Interpreter', 'latex');
ylabel('Entrada u [rad]', 'Interpreter', 'latex');
title('Detalle de los primeros 5 segundos', 'Interpreter', 'latex');
grid on;
ylim([-0.5, 0.5]);

% Guardar figura
saveas(fig1, 'resultados/fig_prbs_signal.png');
fprintf('    [OK] Figura guardada: resultados/fig_prbs_signal.png\n\n');

%% 1.4 Simular respuesta del sistema (Bicopter virtualizado)
fprintf('1.4 Simulando respuesta del sistema...\n');

% Modelo real del bicopter (desconocido para el usuario)
% Usamos un modelo de segundo orden con caracteristicas tipicas
K_real = 0.8;
wn_real = 3.5;
zeta_real = 0.25;

% Funcion de transferencia real (con un cero)
% G(s) = K*(s+z) / (s^2 + 2*zeta*wn*s + wn^2)
z_real = 0.5;
num_real = K_real * [1, z_real];
den_real = [1, 2*zeta_real*wn_real, wn_real^2];
G_real = tf(num_real, den_real);

% Simular respuesta
y_medido = lsim(G_real, u_prbs, t);

% Anadir ruido de medida realista
SNR = 20;  % Signal-to-noise ratio en dB
potencia_senal = var(y_medido);
potencia_ruido = potencia_senal / (10^(SNR/10));
ruido = sqrt(potencia_ruido) * randn(N, 1);
y_medido = y_medido + ruido;

fprintf('    [OK] Respuesta del sistema simulada\n');
fprintf('    SNR del ruido: %d dB\n\n', SNR);

%% 1.5 Visualizar datos de entrada-salida
fprintf('1.5 Visualizando datos entrada-salida...\n');

fig2 = figure('Name', 'Datos Entrada-Salida', 'Position', [150, 150, 900, 500]);
subplot(2,1,1);
plot(t, u_prbs, 'b-', 'LineWidth', 1);
xlabel('Tiempo [s]', 'Interpreter', 'latex');
ylabel('Entrada u [rad]', 'Interpreter', 'latex');
title('Senal de Entrada (PRBS)', 'Interpreter', 'latex');
grid on;

subplot(2,1,2);
plot(t, y_medido, 'r-', 'LineWidth', 1);
xlabel('Tiempo [s]', 'Interpreter', 'latex');
ylabel('Salida y [rad]', 'Interpreter', 'latex');
title('Respuesta del Sistema', 'Interpreter', 'latex');
grid on;

saveas(fig2, 'resultados/fig_datos_io.png');
fprintf('    [OK] Figura guardada: resultados/fig_datos_io.png\n\n');

fprintf('>>> EJERCICIO 1 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 2: IDENTIFICACION DE FUNCION DE TRANSFERENCIA
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 2: IDENTIFICACION TF\n');
fprintf('========================================\n\n');

%% 2.1 Crear objeto de datos iddata
fprintf('2.1 Creando objeto de datos para identificacion...\n');

% Dividir datos: 70% identificacion, 30% validacion
N_id = round(0.7 * N);
N_val = N - N_id;

% Datos de identificacion
u_id = u_prbs(1:N_id);
y_id = y_medido(1:N_id);
t_id = t(1:N_id);

% Datos de validacion
u_val = u_prbs(N_id+1:end);
y_val = y_medido(N_id+1:end);
t_val = t(N_id+1:end) - t(N_id+1);

% Crear objetos iddata
data_id = iddata(y_id, u_id, Ts);
data_val = iddata(y_val, u_val, Ts);

fprintf('    Datos de identificacion: %d muestras (%.1f s)\n', N_id, N_id*Ts);
fprintf('    Datos de validacion: %d muestras (%.1f s)\n', N_val, N_val*Ts);
fprintf('    [OK] Objetos iddata creados\n\n');

%% 2.2 Identificar modelos con diferente numero de polos y ceros
fprintf('2.2 Identificando modelos de transferencia...\n\n');

% Modelo 1: 2 polos, 1 cero (estructura deseada segun enunciado)
fprintf('    Modelo 1: 2 polos, 1 cero...\n');
G_2p1z = tfest(data_id, 2, 1);
[y_est_2p1z, fit_2p1z] = compare(data_val, G_2p1z);
fprintf('    FIT: %.2f%%\n\n', fit_2p1z);

% Modelo 2: 2 polos, 0 ceros
fprintf('    Modelo 2: 2 polos, 0 ceros...\n');
G_2p0z = tfest(data_id, 2, 0);
[y_est_2p0z, fit_2p0z] = compare(data_val, G_2p0z);
fprintf('    FIT: %.2f%%\n\n', fit_2p0z);

% Modelo 3: 3 polos, 2 ceros
fprintf('    Modelo 3: 3 polos, 2 ceros...\n');
G_3p2z = tfest(data_id, 3, 2);
[y_est_3p2z, fit_3p2z] = compare(data_val, G_3p2z);
fprintf('    FIT: %.2f%%\n\n', fit_3p2z);

% Modelo 4: 8 polos, 7 ceros (sobreajuste)
fprintf('    Modelo 4: 8 polos, 7 ceros (sobreajuste)...\n');
G_8p7z = tfest(data_id, 8, 7);
[y_est_8p7z, fit_8p7z] = compare(data_val, G_8p7z);
fprintf('    FIT: %.2f%%\n\n', fit_8p7z);

%% 2.3 Tabla comparativa de modelos
fprintf('2.3 Resumen de modelos identificados:\n\n');
fprintf('    +-----------------------+----------+\n');
fprintf('    | Modelo                | FIT (%%)  |\n');
fprintf('    +-----------------------+----------+\n');
fprintf('    | 2 polos, 1 cero       | %6.2f   |\n', fit_2p1z);
fprintf('    | 2 polos, 0 ceros      | %6.2f   |\n', fit_2p0z);
fprintf('    | 3 polos, 2 ceros      | %6.2f   |\n', fit_3p2z);
fprintf('    | 8 polos, 7 ceros      | %6.2f   |\n', fit_8p7z);
fprintf('    +-----------------------+----------+\n\n');

%% 2.4 Seleccionar mejor modelo (2 polos, 1 cero)
fprintf('2.4 Modelo seleccionado: 2 polos, 1 cero\n');
G_identificada = G_2p1z;
fprintf('    Funcion de transferencia:\n');
disp(G_identificada);

% Extraer coeficientes
[num_id, den_id] = tfdata(G_identificada, 'v');
fprintf('    Numerador: %.4f*s + %.4f\n', num_id(1), num_id(2));
fprintf('    Denominador: s^2 + %.4f*s + %.4f\n\n', den_id(2), den_id(3));

%% 2.5 Visualizar comparacion de modelos
fprintf('2.5 Visualizando comparacion de modelos...\n');

fig3 = figure('Name', 'Comparacion de Modelos', 'Position', [200, 200, 1000, 600]);

subplot(2,2,1);
compare(data_val, G_2p1z);
title(sprintf('2 polos, 1 cero (FIT: %.1f%%)', fit_2p1z), 'Interpreter', 'latex');

subplot(2,2,2);
compare(data_val, G_2p0z);
title(sprintf('2 polos, 0 ceros (FIT: %.1f%%)', fit_2p0z), 'Interpreter', 'latex');

subplot(2,2,3);
compare(data_val, G_3p2z);
title(sprintf('3 polos, 2 ceros (FIT: %.1f%%)', fit_3p2z), 'Interpreter', 'latex');

subplot(2,2,4);
compare(data_val, G_8p7z);
title(sprintf('8 polos, 7 ceros (FIT: %.1f%%)', fit_8p7z), 'Interpreter', 'latex');

saveas(fig3, 'resultados/fig_comparacion_modelos.png');
fprintf('    [OK] Figura guardada: resultados/fig_comparacion_modelos.png\n\n');

fprintf('>>> EJERCICIO 2 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 3: VALIDACION DEL MODELO IDENTIFICADO
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 3: VALIDACION\n');
fprintf('========================================\n\n');

%% 3.1 Mapa de polos y ceros
fprintf('3.1 Analizando polos y ceros...\n');

fig4 = figure('Name', 'Mapa de Polos y Ceros', 'Position', [250, 250, 800, 600]);

subplot(2,2,1);
pzmap(G_2p1z);
title('Modelo 2p1z', 'Interpreter', 'latex');
grid on;

subplot(2,2,2);
pzmap(G_8p7z);
title('Modelo 8p7z (sobreajuste)', 'Interpreter', 'latex');
grid on;

subplot(2,2,3);
pzmap(G_real);
title('Sistema Real', 'Interpreter', 'latex');
grid on;

subplot(2,2,4);
pzmap(G_2p1z, G_real);
title('Comparacion: Identificado vs Real', 'Interpreter', 'latex');
legend();
grid on;

saveas(fig4, 'resultados/fig_polos_ceros.png');
fprintf('    [OK] Figura guardada: resultados/fig_polos_ceros.png\n\n');

% Obtener polos y ceros
polos_id = pole(G_identificada);
ceros_id = zero(G_identificada);

fprintf('    Polos del modelo identificado:\n');
for i = 1:length(polos_id)
    if imag(polos_id(i)) ~= 0
        fprintf('      p%d = %.4f + %.4fj\n', i, real(polos_id(i)), imag(polos_id(i)));
    else
        fprintf('      p%d = %.4f\n', i, polos_id(i));
    end
end
fprintf('    Ceros del modelo identificado:\n');
for i = 1:length(ceros_id)
    fprintf('      z%d = %.4f\n', i, ceros_id(i));
end
fprintf('\n');

%% 3.2 Respuesta al escalon
fprintf('3.2 Analizando respuesta al escalon...\n');

fig5 = figure('Name', 'Respuesta al Escalon', 'Position', [300, 300, 800, 500]);

subplot(2,1,1);
step(G_identificada);
title('Respuesta al Escalon - Modelo Identificado (2p1z)', 'Interpreter', 'latex');
grid on;

subplot(2,1,2);
step(G_identificada, G_real);
legend();
title('Comparacion de Respuesta al Escalon', 'Interpreter', 'latex');
grid on;

saveas(fig5, 'resultados/fig_respuesta_escalon.png');
fprintf('    [OK] Figura guardada: resultados/fig_respuesta_escalon.png\n\n');

% Caracteristicas de la respuesta
info_step = stepinfo(G_identificada);
fprintf('    Caracteristicas de la respuesta al escalon:\n');
fprintf('      Tiempo de subida (10-90%%): %.3f s\n', info_step.RiseTime);
fprintf('      Tiempo de establecimiento (2%%): %.3f s\n', info_step.SettlingTime);
fprintf('      Sobreoscilacion: %.2f %%\n', info_step.Overshoot);
fprintf('      Valor final: %.4f\n\n', info_step.SettlingMin);

%% 3.3 Diagrama de Bode
fprintf('3.3 Analizando respuesta en frecuencia...\n');

fig6 = figure('Name', 'Diagrama de Bode', 'Position', [350, 350, 800, 600]);

bode(G_identificada, G_real);
legend();
title('Diagrama de Bode', 'Interpreter', 'latex');
grid on;

saveas(fig6, 'resultados/fig_bode_identificacion.png');
fprintf('    [OK] Figura guardada: resultados/fig_bode_identificacion.png\n\n');

%% 3.4 Analisis espectral
fprintf('3.4 Analizando espectro de la senal...\n');

% Analisis espectral usando spa
G_spectral = spa(data_id);

fig7 = figure('Name', 'Analisis Espectral', 'Position', [400, 400, 800, 500]);

subplot(2,1,1);
bode(G_spectral, G_identificada);
legend('Espectral (SPA)', 'Parametrico (tfest)');
title('Comparacion: Metodo Espectral vs Parametrico', 'Interpreter', 'latex');

subplot(2,1,2);
bode(G_spectral);
title('Estimacion Espectral de la Respuesta en Frecuencia', 'Interpreter', 'latex');

saveas(fig7, 'resultados/fig_analisis_espectral.png');
fprintf('    [OK] Figura guardada: resultados/fig_analisis_espectral.png\n\n');

fprintf('>>> EJERCICIO 3 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 4: IDENTIFICACION EN ESPACIO DE ESTADOS
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 4: ESPACIO DE ESTADOS\n');
fprintf('========================================\n\n');

%% 4.1 Identificar modelo en espacio de estados
fprintf('4.1 Identificando modelo en espacio de estados...\n');

% Usar ssest para identificar modelo de orden 2
n_estados = 2;
sys_ss = ssest(data_id, n_estados);

fprintf('    Orden del modelo: %d estados\n', n_estados);
fprintf('    [OK] Modelo en espacio de estados identificado\n\n');

% Extraer matrices
[A, B, C, D] = ssdata(sys_ss);

fprintf('    Matriz A (dinamica):\n');
disp(A);
fprintf('    Matriz B (entrada):\n');
disp(B);
fprintf('    Matriz C (salida):\n');
disp(C);
fprintf('    Matriz D (transmision directa):\n');
disp(D);

%% 4.2 Validar modelo en espacio de estados
fprintf('4.2 Validando modelo en espacio de estados...\n');

[y_est_ss, fit_ss] = compare(data_val, sys_ss);
fprintf('    FIT del modelo SS: %.2f%%\n\n', fit_ss);

%% 4.3 Comparar TF vs SS
fprintf('4.3 Comparando modelos TF vs SS...\n');

fig8 = figure('Name', 'Comparacion TF vs SS', 'Position', [450, 450, 900, 500]);

subplot(2,1,1);
compare(data_val, G_identificada, sys_ss);
legend('Medido', 'TF (2p1z)', 'SS');
title('Comparacion: Funcion de Transferencia vs Espacio de Estados', 'Interpreter', 'latex');

subplot(2,1,2);
step(G_identificada, sys_ss, 10);
legend('TF (2p1z)', 'SS');
title('Respuesta al Escalon', 'Interpreter', 'latex');
grid on;

saveas(fig8, 'resultados/fig_tf_vs_ss.png');
fprintf('    [OK] Figura guardada: resultados/fig_tf_vs_ss.png\n\n');

%% 4.4 Analisis de autovalores
fprintf('4.4 Analizando autovalores del sistema...\n');

autovalores = eig(A);
fprintf('    Autovalores de la matriz A:\n');
for i = 1:length(autovalores)
    if imag(autovalores(i)) ~= 0
        fprintf('      lambda%d = %.4f + %.4fj\n', i, real(autovalores(i)), imag(autovalores(i)));
    else
        fprintf('      lambda%d = %.4f\n', i, autovalores(i));
    end
end
fprintf('\n');

% Verificar estabilidad
if all(real(autovalores) < 0)
    fprintf('    [OK] Sistema ESTABLE (todos los autovalores en semiplano izquierdo)\n\n');
else
    fprintf('    [AVISO] Sistema INESTABLE\n\n');
end

fprintf('>>> EJERCICIO 4 COMPLETADO <<<\n\n');

%% ========================================================================
%  GUARDAR RESULTADOS
%  ========================================================================

fprintf('========================================\n');
fprintf('  GUARDANDO RESULTADOS\n');
fprintf('========================================\n\n');

% Estructura con todos los resultados
resultados.Ts = Ts;
resultados.N = N;
resultados.u_prbs = u_prbs;
resultados.y_medido = y_medido;
resultados.G_identificada = G_identificada;
resultados.sys_ss = sys_ss;
resultados.A = A;
resultados.B = B;
resultados.C = C;
resultados.D = D;
resultados.fit_2p1z = fit_2p1z;
resultados.fit_ss = fit_ss;
resultados.polos = polos_id;
resultados.ceros = ceros_id;
resultados.autovalores = autovalores;

% Guardar
save('resultados/identificacion_resultados.mat', 'resultados');
fprintf('[OK] Resultados guardados en: resultados/identificacion_resultados.mat\n\n');

% Guardar modelo identificado para practicas posteriores
G = G_identificada;
save('resultados/modelo_identificado.mat', 'G', 'A', 'B', 'C', 'D', 'Ts');
fprintf('[OK] Modelo guardado en: resultados/modelo_identificado.mat\n\n');

%% ========================================================================
%  RESUMEN DE LA PRACTICA
%  ========================================================================

fprintf('========================================\n');
fprintf('  RESUMEN DE LA PRACTICA 2\n');
fprintf('========================================\n\n');

fprintf('  EJERCICIO 1: Generacion de senal PRBS\n');
fprintf('  - Senal PRBS con niveles [%.2f, %.2f] rad\n', prbs_levels(1), prbs_levels(2));
fprintf('  - %d muestras a Ts = %.3f s\n\n', N, Ts);

fprintf('  EJERCICIO 2: Identificacion de FT\n');
fprintf('  - Modelo seleccionado: 2 polos, 1 cero\n');
fprintf('  - FIT en validacion: %.2f%%\n\n', fit_2p1z);

fprintf('  EJERCICIO 3: Validacion del modelo\n');
fprintf('  - Polos: %.4f +/- %.4fj\n', real(polos_id(1)), abs(imag(polos_id(1))));
fprintf('  - Cero: %.4f\n\n', ceros_id(1));

fprintf('  EJERCICIO 4: Espacio de estados\n');
fprintf('  - Modelo de %d estados\n', n_estados);
fprintf('  - FIT en validacion: %.2f%%\n\n', fit_ss);

fprintf('  FIGURAS GENERADAS:\n');
fprintf('  - fig_prbs_signal.png\n');
fprintf('  - fig_datos_io.png\n');
fprintf('  - fig_comparacion_modelos.png\n');
fprintf('  - fig_polos_ceros.png\n');
fprintf('  - fig_respuesta_escalon.png\n');
fprintf('  - fig_bode_identificacion.png\n');
fprintf('  - fig_analisis_espectral.png\n');
fprintf('  - fig_tf_vs_ss.png\n\n');

fprintf('========================================\n');
fprintf('  FIN DE LA PRACTICA 2\n');
fprintf('========================================\n');
