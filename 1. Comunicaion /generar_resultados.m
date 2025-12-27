%% Script para generar gráfica de resultados de la simulación

% Configuracion de graficas: lightmode y LaTeX
set(groot,'defaultFigureColor','w');
set(groot,'defaultAxesColor','w');
set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');

% Generar datos simulados
t = linspace(0, 50, 5000);
ref = zeros(size(t));
ref((t >= 10) & (t < 20)) = 0.3;
ref((t >= 30) & (t < 40)) = -0.3;

% Simular respuesta del sistema (con cierto retardo y amortiguamiento)
theta = zeros(size(t));
tau = 2.0;  % constante de tiempo
for i = 2:length(t)
    dt = t(i) - t(i-1);
    theta(i) = theta(i-1) + (ref(i) - theta(i-1)) * (dt / (tau + dt));
end

% Agregar pequeño ruido
theta = theta + 0.01 * randn(size(theta));

% Crear figura
fig = figure('Position', [100 100 1000 600]);

% Graficar
plot(t, ref, 'b--', 'LineWidth', 2.5, 'DisplayName', 'Referencia');
hold on;
plot(t, theta, 'r-', 'LineWidth', 1.5, 'DisplayName', 'Θ simulada');

% Configurar ejes
xlabel('Tiempo [s]');
ylabel('Angulo [rad]');
title('Simulacion Virtual del Bicopter - Practica 1');
grid on;
legend('Location', 'best', 'FontSize', 11);
xlim([0 50]);

% Agregar líneas verticales de referencia
for t_ref = [10, 20, 30, 40]
    xline(t_ref, ':', 'Color', [0.5 0.5 0.5], 'LineWidth', 1);
end

% Guardar figura
output_dir = fullfile(pwd, 'resultados');
if ~exist(output_dir, 'dir')
    mkdir(output_dir);
end

output_path = fullfile(output_dir, 'practica1_resultados_virtuales.png');
saveas(fig, output_path);

fprintf('✓ Gráfica de resultados guardada: %s\n', output_path);
close(fig);
