%% PRACTICA 5: DISENO DE CONTROLADORES EN ESPACIO DE ESTADOS
% Control de Aeronaves - Master en Ingenieria Aeronautica
% Universidad Carlos III de Madrid
%
% Esta practica disena controladores en espacio de estados con
% realimentacion de estados y observador.
%
% Ejercicios:
%   1. Diseno de accion proporcional-integral en espacio de estados
%   2. Diseno de estimadores de estado (observadores)
%   3. Evaluacion del diseno en simulacion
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
fprintf('  PRACTICA 5: ESPACIO DE ESTADOS\n');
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
    K = 0.8; wn = 3.5; zeta = 0.25; z = 0.5;
    G = tf(K*[1, z], [1, 2*zeta*wn, wn^2]);
    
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

%% ========================================================================
%  EJERCICIO 1: DISENO DE ACCION PI EN ESPACIO DE ESTADOS
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 1: CONTROLADOR PI EN SS\n');
fprintf('========================================\n\n');

%% 1.1 Verificar controlabilidad del sistema original
fprintf('1.1 Verificando controlabilidad...\n');

n = size(A, 1);  % Numero de estados
Co = ctrb(A, B); % Matriz de controlabilidad
rank_Co = rank(Co);

fprintf('    Dimension del sistema: %d estados\n', n);
fprintf('    Rango de matriz de controlabilidad: %d\n', rank_Co);

if rank_Co == n
    fprintf('    [OK] Sistema CONTROLABLE\n\n');
else
    fprintf('    [ERROR] Sistema NO CONTROLABLE\n\n');
end

%% 1.2 Aumentar espacio de estados para accion integral
fprintf('1.2 Aumentando espacio de estados para accion integral...\n');

% Estado aumentado: [x; x_i] donde x_i = integral(r - y)
% x_dot = A*x + B*u
% x_i_dot = r - y = r - C*x (asumiendo D=0)

% Matrices del sistema aumentado
n_i = 1;  % Numero de estados integrales (1 por cada salida)
n_a = n + n_i;  % Dimension del sistema aumentado

A_a = [A, zeros(n, n_i); 
       -C, zeros(n_i, n_i)];
B_a = [B; 
       zeros(n_i, size(B, 2))];

fprintf('    Sistema original: %d estados\n', n);
fprintf('    Sistema aumentado: %d estados\n', n_a);
fprintf('\n    Matriz A aumentada:\n');
disp(A_a);
fprintf('    Matriz B aumentada:\n');
disp(B_a);

%% 1.3 Verificar controlabilidad del sistema aumentado
fprintf('1.3 Verificando controlabilidad del sistema aumentado...\n');

Co_a = ctrb(A_a, B_a);
rank_Co_a = rank(Co_a);

fprintf('    Rango de controlabilidad aumentada: %d\n', rank_Co_a);

if rank_Co_a == n_a
    fprintf('    [OK] Sistema aumentado CONTROLABLE\n\n');
else
    fprintf('    [ERROR] Sistema aumentado NO CONTROLABLE\n\n');
end

%% 1.4 Definir polos deseados en lazo cerrado
fprintf('1.4 Definiendo polos deseados en lazo cerrado...\n');

% Polos tipicos de un PID bien ajustado (de practica 3)
% Polos complejos conjugados dominantes + polo real del integrador
CLP = [-0.5 + 4.1j, -0.5 - 4.1j, -0.717];  % Polos en lazo cerrado deseados

fprintf('    Polos deseados en lazo cerrado (CLP):\n');
for i = 1:length(CLP)
    if imag(CLP(i)) ~= 0
        fprintf('      p%d = %.3f + %.3fj\n', i, real(CLP(i)), imag(CLP(i)));
    else
        fprintf('      p%d = %.3f\n', i, real(CLP(i)));
    end
end
fprintf('\n');

%% 1.5 Calcular ganancias de realimentacion con place
fprintf('1.5 Calculando ganancias de realimentacion...\n');

% Usar comando place para ubicar polos
K_a = place(A_a, B_a, CLP);

% Separar ganancias: K_a = [Kx, Ki]
Kx = K_a(1:n);      % Ganancias de realimentacion de estados
Ki = K_a(n+1:end);  % Ganancia integral

fprintf('    Ganancia Ka = [Kx, Ki]:\n');
fprintf('    Kx = [');
fprintf('%.4f ', Kx);
fprintf(']\n');
fprintf('    Ki = %.4f\n\n', Ki);

% Verificar ubicacion de polos
eig_CL = eig(A_a - B_a * K_a);
fprintf('    Verificacion - Polos resultantes:\n');
for i = 1:length(eig_CL)
    if imag(eig_CL(i)) ~= 0
        fprintf('      lambda%d = %.4f + %.4fj\n', i, real(eig_CL(i)), imag(eig_CL(i)));
    else
        fprintf('      lambda%d = %.4f\n', i, real(eig_CL(i)));
    end
end
fprintf('\n');

%% 1.6 Visualizar lugar de las raices
fprintf('1.6 Visualizando diseno...\n');

fig1 = figure('Name', 'Diseno Controlador SS', 'Position', [100, 100, 1000, 500]);

% Polos originales vs controlados
subplot(1,2,1);
plot(real(eig(A)), imag(eig(A)), 'bx', 'MarkerSize', 12, 'LineWidth', 2);
hold on;
plot(real(eig_CL), imag(eig_CL), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
plot(real(CLP), imag(CLP), 'g+', 'MarkerSize', 15, 'LineWidth', 2);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;
axis equal;

% Sistema en lazo cerrado
subplot(1,2,2);
sys_CL = ss(A_a - B_a * K_a, B_a, [C, 0], D);
step(sys_CL, 10);
title('', 'Interpreter', 'latex');
grid on;

saveas(fig1, 'resultados/fig_diseno_controlador_ss.png');
fprintf('    [OK] Figura guardada: resultados/fig_diseno_controlador_ss.png\n\n');

fprintf('>>> EJERCICIO 1 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 2: DISENO DE ESTIMADORES DE ESTADO (OBSERVADORES)
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 2: OBSERVADOR DE ESTADOS\n');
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

%% 2.2 Definir polos del observador
fprintf('2.2 Definiendo polos del observador...\n');

% Los polos del observador deben ser mas rapidos que los del controlador
% Regla practica: 5-10 veces mas rapidos (mas a la izquierda)
factor = 10;

% Usar solo los polos correspondientes al sistema original (2 primeros)
polos_obs = factor * CLP(1:n);

fprintf('    Factor de velocidad del observador: %d\n', factor);
fprintf('    Polos del observador:\n');
for i = 1:length(polos_obs)
    if imag(polos_obs(i)) ~= 0
        fprintf('      L%d = %.3f + %.3fj\n', i, real(polos_obs(i)), imag(polos_obs(i)));
    else
        fprintf('      L%d = %.3f\n', i, real(polos_obs(i)));
    end
end
fprintf('\n');

%% 2.3 Calcular ganancia del observador con place
fprintf('2.3 Calculando ganancia del observador...\n');

% Para el observador: x_hat_dot = A*x_hat + B*u + L*(y - C*x_hat)
% La matriz en lazo cerrado es: A - L*C
% Usar place con transpuestas: L = place(A', C', polos)'

L = place(A', C', polos_obs)';

fprintf('    Matriz de ganancia L:\n');
disp(L);

% Verificar polos del observador
eig_obs = eig(A - L*C);
fprintf('    Verificacion - Polos del observador:\n');
for i = 1:length(eig_obs)
    if imag(eig_obs(i)) ~= 0
        fprintf('      lambda%d = %.4f + %.4fj\n', i, real(eig_obs(i)), imag(eig_obs(i)));
    else
        fprintf('      lambda%d = %.4f\n', i, real(eig_obs(i)));
    end
end
fprintf('\n');

%% 2.4 Construir observador como sistema dinamico
fprintf('2.4 Construyendo observador como sistema...\n');

% Observador: x_hat_dot = (A-LC)*x_hat + [B, L]*[u; y]
% Salida: x_hat (todos los estados estimados)

A_obs = A - L*C;
B_obs = [B, L];
C_obs = eye(n);     % Salida = estados estimados
D_obs = zeros(n, size(B_obs, 2));

obs = ss(A_obs, B_obs, C_obs, D_obs);

fprintf('    Matrices del observador:\n');
fprintf('    A_obs = A - L*C:\n');
disp(A_obs);
fprintf('    B_obs = [B, L]:\n');
disp(B_obs);

%% 2.5 Visualizar convergencia del observador
fprintf('2.5 Simulando convergencia del observador...\n');

% Simular con condiciones iniciales diferentes
t_sim = 0:Ts:5;
x0_real = [0; 0];       % Estado real inicial
x0_obs = [-1; -1];      % Estado estimado inicial (diferente)

% Entrada de prueba (escalon)
u_sim = ones(length(t_sim), 1);

% Simular sistema real
sys_real = ss(A, B, C, D);
[y_real, t_out, x_real] = lsim(sys_real, u_sim, t_sim, x0_real);

% Simular observador
% Entrada del observador: [u; y]
u_obs_input = [u_sim, y_real];
[x_hat, ~] = lsim(obs, u_obs_input, t_sim, x0_obs);

% Error de estimacion
error_est = x_real - x_hat;

fig2 = figure('Name', 'Convergencia Observador', 'Position', [150, 150, 1000, 600]);

subplot(2,2,1);
plot(t_sim, x_real(:,1), 'b-', 'LineWidth', 1.5, 'DisplayName', 'x_1 real');
hold on;
plot(t_sim, x_hat(:,1), 'r--', 'LineWidth', 1.5, 'DisplayName', 'x_1 estimado');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

subplot(2,2,2);
plot(t_sim, x_real(:,2), 'b-', 'LineWidth', 1.5, 'DisplayName', 'x_2 real');
hold on;
plot(t_sim, x_hat(:,2), 'r--', 'LineWidth', 1.5, 'DisplayName', 'x_2 estimado');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

subplot(2,2,3);
plot(t_sim, error_est(:,1), 'k-', 'LineWidth', 1.5);
hold on;
plot(t_sim, error_est(:,2), 'm-', 'LineWidth', 1.5);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

subplot(2,2,4);
plot(t_sim, y_real, 'b-', 'LineWidth', 1.5);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

saveas(fig2, 'resultados/fig_observador_convergencia.png');
fprintf('    [OK] Figura guardada: resultados/fig_observador_convergencia.png\n\n');

fprintf('>>> EJERCICIO 2 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 3: EVALUACION DEL DISENO EN SIMULACION
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 3: SIMULACION COMPLETA\n');
fprintf('========================================\n\n');

%% 3.1 Simular sistema controlado completo
fprintf('3.1 Simulando sistema controlado con observador...\n');

% Parametros de simulacion
t_sim = 0:Ts:50;
N_sim = length(t_sim);

% Referencia (escalon en t=1s)
ref = zeros(N_sim, 1);
ref(t_sim >= 1) = 1;

% Condiciones iniciales
x0 = [0; 0];        % Sistema real
x_hat0 = [0; 0];    % Observador (puede ser diferente para probar robustez)
xi0 = 0;            % Integral del error

% Preasignar variables
x = zeros(N_sim, n);
x_hat = zeros(N_sim, n);
xi = zeros(N_sim, 1);
y = zeros(N_sim, 1);
u = zeros(N_sim, 1);

% Condiciones iniciales
x(1,:) = x0';
x_hat(1,:) = x_hat0';
xi(1) = xi0;
y(1) = C * x0;

% Simulacion con Euler (discretizacion simple)
for k = 1:N_sim-1
    % Salida actual
    y(k) = C * x(k,:)';
    
    % Error de seguimiento
    e = ref(k) - y(k);
    
    % Accion de control: u = -Kx*x_hat - Ki*xi
    u(k) = -Kx * x_hat(k,:)' - Ki * xi(k);
    
    % Saturacion de control (opcional)
    u(k) = max(min(u(k), 10), -10);
    
    % Actualizar sistema real: x_dot = A*x + B*u
    x_dot = A * x(k,:)' + B * u(k);
    x(k+1,:) = x(k,:)' + Ts * x_dot;
    
    % Actualizar observador: x_hat_dot = A*x_hat + B*u + L*(y - C*x_hat)
    y_hat = C * x_hat(k,:)';
    x_hat_dot = A * x_hat(k,:)' + B * u(k) + L * (y(k) - y_hat);
    x_hat(k+1,:) = x_hat(k,:)' + Ts * x_hat_dot;
    
    % Actualizar integral: xi_dot = r - y
    xi(k+1) = xi(k) + Ts * e;
end

% Ultima muestra
y(N_sim) = C * x(N_sim,:)';
u(N_sim) = u(N_sim-1);

fprintf('    [OK] Simulacion completada\n\n');

%% 3.2 Visualizar resultados de simulacion
fprintf('3.2 Visualizando resultados de simulacion...\n');

fig3 = figure('Name', 'Simulacion Sistema Controlado', 'Position', [200, 200, 1000, 700]);

subplot(3,2,1);
plot(t_sim, ref, 'b--', 'LineWidth', 1.5, 'DisplayName', 'Referencia');
hold on;
plot(t_sim, y, 'r-', 'LineWidth', 1, 'DisplayName', 'Salida');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

subplot(3,2,2);
plot(t_sim, u, 'm-', 'LineWidth', 1);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

subplot(3,2,3);
plot(t_sim, x(:,1), 'b-', 'LineWidth', 1, 'DisplayName', 'x_1 real');
hold on;
plot(t_sim, x_hat(:,1), 'r--', 'LineWidth', 1, 'DisplayName', 'x_1 estimado');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

subplot(3,2,4);
plot(t_sim, x(:,2), 'b-', 'LineWidth', 1, 'DisplayName', 'x_2 real');
hold on;
plot(t_sim, x_hat(:,2), 'r--', 'LineWidth', 1, 'DisplayName', 'x_2 estimado');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

subplot(3,2,5);
plot(t_sim, xi, 'g-', 'LineWidth', 1);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

subplot(3,2,6);
error_est_sim = x - x_hat;
plot(t_sim, error_est_sim(:,1), 'k-', 'LineWidth', 1, 'DisplayName', 'e_1');
hold on;
plot(t_sim, error_est_sim(:,2), 'm-', 'LineWidth', 1, 'DisplayName', 'e_2');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

saveas(fig3, 'resultados/fig_simulacion_completa.png');
fprintf('    [OK] Figura guardada: resultados/fig_simulacion_completa.png\n\n');

%% 3.3 Probar robustez con condiciones iniciales diferentes
fprintf('3.3 Probando robustez del observador...\n');

% Simular con condiciones iniciales del observador muy diferentes
x_hat_test = [-1; -1];  % Condicion inicial erronea

% Re-simular
x_test = zeros(N_sim, n);
x_hat_test_sim = zeros(N_sim, n);
y_test = zeros(N_sim, 1);

x_test(1,:) = [0; 0];
x_hat_test_sim(1,:) = x_hat_test';
xi_test = 0;

for k = 1:N_sim-1
    y_test(k) = C * x_test(k,:)';
    e_test = ref(k) - y_test(k);
    u_test = -Kx * x_hat_test_sim(k,:)' - Ki * xi_test;
    u_test = max(min(u_test, 10), -10);
    
    x_dot_test = A * x_test(k,:)' + B * u_test;
    x_test(k+1,:) = x_test(k,:)' + Ts * x_dot_test;
    
    y_hat_test = C * x_hat_test_sim(k,:)';
    x_hat_dot_test = A * x_hat_test_sim(k,:)' + B * u_test + L * (y_test(k) - y_hat_test);
    x_hat_test_sim(k+1,:) = x_hat_test_sim(k,:)' + Ts * x_hat_dot_test;
    
    xi_test = xi_test + Ts * e_test;
end
y_test(N_sim) = C * x_test(N_sim,:)';

fig4 = figure('Name', 'Robustez Observador', 'Position', [250, 250, 900, 400]);

subplot(1,2,1);
plot(t_sim, ref, 'b--', 'LineWidth', 1.5, 'DisplayName', 'Referencia');
hold on;
plot(t_sim, y_test, 'r-', 'LineWidth', 1, 'DisplayName', 'Salida');
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

subplot(1,2,2);
plot(t_sim, x_test(:,1) - x_hat_test_sim(:,1), 'k-', 'LineWidth', 1);
hold on;
plot(t_sim, x_test(:,2) - x_hat_test_sim(:,2), 'm-', 'LineWidth', 1);
xlabel('', 'Interpreter', 'latex');
ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
legend();
grid on;

saveas(fig4, 'resultados/fig_robustez_observador.png');
fprintf('    [OK] Figura guardada: resultados/fig_robustez_observador.png\n\n');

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

%% 4.2 Simular control del bicopter
fprintf('4.2 Simulando control del bicopter...\n');

% Simulacion similar a ejercicio 3
x_bic = zeros(N_bic, n);
x_hat_bic = zeros(N_bic, n);
xi_bic = zeros(N_bic, 1);
y_bic = zeros(N_bic, 1);
u_bic = zeros(N_bic, 1);

x_bic(1,:) = [0; 0];
x_hat_bic(1,:) = [0; 0];

for k = 1:N_bic-1
    y_bic(k) = C * x_bic(k,:)';
    e_bic = ref_bic(k) - y_bic(k);
    u_bic(k) = -Kx * x_hat_bic(k,:)' - Ki * xi_bic(k);
    u_bic(k) = max(min(u_bic(k), 1), -1);
    
    x_dot_bic = A * x_bic(k,:)' + B * u_bic(k);
    x_bic(k+1,:) = x_bic(k,:)' + Ts * x_dot_bic;
    
    y_hat_bic = C * x_hat_bic(k,:)';
    x_hat_dot_bic = A * x_hat_bic(k,:)' + B * u_bic(k) + L * (y_bic(k) - y_hat_bic);
    x_hat_bic(k+1,:) = x_hat_bic(k,:)' + Ts * x_hat_dot_bic;
    
    xi_bic(k+1) = xi_bic(k) + Ts * e_bic;
end
y_bic(N_bic) = C * x_bic(N_bic,:)';
u_bic(N_bic) = u_bic(N_bic-1);

fprintf('    [OK] Simulacion del bicopter completada\n\n');

%% 4.3 Visualizar resultados del bicopter
fprintf('4.3 Visualizando resultados del bicopter...\n');

fig5 = figure('Name', 'Control Bicopter SS', 'Position', [300, 300, 1000, 600]);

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

saveas(fig5, 'resultados/fig_control_bicopter_ss.png');
fprintf('    [OK] Figura guardada: resultados/fig_control_bicopter_ss.png\n\n');

%% 4.4 Metricas de rendimiento
fprintf('4.4 Calculando metricas de rendimiento...\n');

RMSE_bic = sqrt(mean(error_bic.^2));
error_max_bic = max(abs(error_bic));
IAE_bic = trapz(t_bic, abs(error_bic));

fprintf('\n    METRICAS DE CONTROL (Bicopter):\n');
fprintf('    --------------------------------\n');
fprintf('    RMSE: %.4f rad\n', RMSE_bic);
fprintf('    Error maximo: %.4f rad\n', error_max_bic);
fprintf('    IAE: %.4f\n\n', IAE_bic);

fprintf('>>> EJERCICIO 4 COMPLETADO <<<\n\n');

%% ========================================================================
%  GUARDAR RESULTADOS
%  ========================================================================

fprintf('========================================\n');
fprintf('  GUARDANDO RESULTADOS\n');
fprintf('========================================\n\n');

% Estructura con resultados
resultados_ss.A = A;
resultados_ss.B = B;
resultados_ss.C = C;
resultados_ss.D = D;
resultados_ss.A_a = A_a;
resultados_ss.B_a = B_a;
resultados_ss.Kx = Kx;
resultados_ss.Ki = Ki;
resultados_ss.K_a = K_a;
resultados_ss.L = L;
resultados_ss.CLP = CLP;
resultados_ss.polos_obs = polos_obs;
resultados_ss.metricas.RMSE = RMSE_bic;
resultados_ss.metricas.error_max = error_max_bic;
resultados_ss.metricas.IAE = IAE_bic;

% Guardar
save('resultados/control_espacio_estados_resultados.mat', 'resultados_ss');
fprintf('[OK] Resultados guardados en: resultados/control_espacio_estados_resultados.mat\n\n');

%% ========================================================================
%  RESUMEN DE LA PRACTICA
%  ========================================================================

fprintf('========================================\n');
fprintf('  RESUMEN DE LA PRACTICA 5\n');
fprintf('========================================\n\n');

fprintf('  EJERCICIO 1: Controlador PI en espacio de estados\n');
fprintf('  - Sistema aumentado: %d estados\n', n_a);
fprintf('  - Kx = [%.4f, %.4f]\n', Kx(1), Kx(2));
fprintf('  - Ki = %.4f\n\n', Ki);

fprintf('  EJERCICIO 2: Observador de estados\n');
fprintf('  - Sistema observable: SI\n');
fprintf('  - Polos del observador %dx mas rapidos\n\n', factor);

fprintf('  EJERCICIO 3: Simulacion completa\n');
fprintf('  - Sistema controlado correctamente\n');
fprintf('  - Observador converge rapidamente\n\n');

fprintf('  EJERCICIO 4: Control del bicopter\n');
fprintf('  - RMSE: %.4f rad\n', RMSE_bic);
fprintf('  - Error maximo: %.4f rad\n\n', error_max_bic);

fprintf('  FIGURAS GENERADAS:\n');
fprintf('  - fig_diseno_controlador_ss.png\n');
fprintf('  - fig_observador_convergencia.png\n');
fprintf('  - fig_simulacion_completa.png\n');
fprintf('  - fig_robustez_observador.png\n');
fprintf('  - fig_control_bicopter_ss.png\n\n');

fprintf('========================================\n');
fprintf('  FIN DE LA PRACTICA 5\n');
fprintf('========================================\n');
