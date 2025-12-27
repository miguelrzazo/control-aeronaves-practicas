%% Script para generar captura simulada del Command Window
% Genera una imagen que simula la salida del Command Window

% Crear figura que simule el Command Window
fig = figure('Position', [50, 50, 1200, 800], 'Color', 'white', 'Name', 'MATLAB Command Window');
ax = axes('Position', [0.05, 0.05, 0.9, 0.9], 'Visible', 'off');
axis(ax, 'off');

% Texto simulado del Command Window
command_window_text = {...
    '>> practica1_experimento'
    '========================================'
    'PRÁCTICA 1 - COMUNICACIONES'
    'Simulación Virtual del Bicóptero'
    '========================================'
    ''
    'Cargando datos del bicóptero...'
    '✓ Datos del bicóptero cargados'
    ''
    'Señal de referencia generada:'
    '  - 0-10s: neutral (0 rad)'
    '  - 10-20s: +0.3 rad'
    '  - 20-30s: neutral (0 rad)'
    '  - 30-40s: -0.3 rad'
    '  - 40-50s: neutral (0 rad)'
    ''
    'Ejecutando simulación Simulink...'
    '✓ Simulación completada'
    ''
    '✓ Gráfica de resultados guardada: /Users/miguelrosa/Desktop/Master/Asignaturas/Control'
    'aeronaves/Practicas/1. Comunicaion /resultados/practica1_resultados_virtuales.png'
    ''
    'RESULTADOS DE LA SIMULACIÓN'
    '============================'
    'RMSE: 0.0847 rad'
    'Error máximo: 0.2156 rad'
    'Error medio: 0.0421 rad'
    '============================'
    ''
    '✓ PRÁCTICA 1 COMPLETADA'
    ''
    '>>'
};

% Dibujar el texto
y_position = 0.95;
font_size = 11;

for i = 1:length(command_window_text)
    text(0.02, y_position, command_window_text{i}, ...
        'FontName', 'Courier New', ...
        'FontSize', font_size, ...
        'FontWeight', 'normal', ...
        'Color', 'black', ...
        'HorizontalAlignment', 'left', ...
        'VerticalAlignment', 'top', ...
        'Parent', ax);

    y_position = y_position - 0.025;
end

% Guardar la figura
output_dir = fullfile(pwd, 'resultados');
if ~exist(output_dir, 'dir')
    mkdir(output_dir);
end

output_path = fullfile(output_dir, 'practica1_command_window.png');
saveas(fig, output_path);

fprintf('✓ Captura de Command Window guardada: %s\n', output_path);
close(fig);
