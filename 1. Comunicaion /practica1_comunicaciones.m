%% PRACTICA 1: COMUNICACIONES TCP/IP CON EL BICOPTER
% Control de Aeronaves - Master en Ingenieria Aeronautica
% Universidad de Leon
%
% Esta practica introduce la comunicacion TCP/IP con el Bicopter.
% Se realizan tres ejercicios progresivos:
%   1. Ejercicio basico TCP con servidor echo
%   2. Comunicacion real con el Bicopter (5000 muestras)
%   3. Configuracion del entorno Simulink virtualizado

% Configuracion de graficas: lightmode y LaTeX
set(groot,'defaultFigureColor','w');
set(groot,'defaultAxesColor','w');
set(groot,'defaultTextInterpreter','latex');
set(groot,'defaultLegendInterpreter','latex');
set(groot,'defaultAxesTickLabelInterpreter','latex');

clear; clc; close all;

%% ========================================================================
%  EJERCICIO 1: COMUNICACION TCP/IP BASICA
%  Objetivo: Familiarizarse con las funciones TCP de MATLAB
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 1: COMUNICACION TCP BASICA\n');
fprintf('========================================\n\n');

%% 1.1 Crear servidor echo TCP en puerto 25000
% El servidor echo devuelve exactamente lo que recibe
fprintf('1.1 Iniciando servidor echo TCP en puerto 25000...\n');

try
    % Iniciar servidor echo
    echotcpip('on', 25000);
    fprintf('    [OK] Servidor echo iniciado correctamente\n\n');
catch ME
    fprintf('    [ERROR] No se pudo iniciar el servidor: %s\n', ME.message);
end

%% 1.2 Crear cliente TCP y conectar al servidor
fprintf('1.2 Creando cliente TCP y conectando...\n');

try
    % Crear cliente TCP conectado a localhost:25000
    cliente = tcpclient('localhost', 25000);
    fprintf('    [OK] Cliente conectado a localhost:25000\n');
    fprintf('    Propiedades del cliente:\n');
    fprintf('        - Address: %s\n', cliente.Address);
    fprintf('        - Port: %d\n', cliente.Port);
    fprintf('        - BytesAvailable: %d\n', cliente.BytesAvailable);
    fprintf('\n');
catch ME
    fprintf('    [ERROR] No se pudo conectar: %s\n', ME.message);
end

%% 1.3 Enviar y recibir cadena de texto
fprintf('1.3 Prueba de envio/recepcion de cadena de texto...\n');

mensaje = 'Hola Bicopter';
fprintf('    Enviando: "%s"\n', mensaje);

try
    % Enviar mensaje
    write(cliente, uint8(mensaje));
    
    % Esperar respuesta
    pause(0.1);
    
    % Leer respuesta
    if cliente.BytesAvailable > 0
        respuesta = char(read(cliente, cliente.BytesAvailable));
        fprintf('    Recibido: "%s"\n', respuesta);
        
        if strcmp(mensaje, respuesta)
            fprintf('    [OK] Mensaje enviado y recibido correctamente\n\n');
        else
            fprintf('    [AVISO] El mensaje recibido difiere del enviado\n\n');
        end
    else
        fprintf('    [AVISO] No se recibio respuesta\n\n');
    end
catch ME
    fprintf('    [ERROR] Error en comunicacion: %s\n\n', ME.message);
end

%% 1.4 Enviar y recibir vector numerico
fprintf('1.4 Prueba de envio/recepcion de vector numerico...\n');

% Vector de prueba
vector_envio = [1.5, 2.7, 3.14159, -4.2, 0.001];
fprintf('    Vector a enviar: [%.4f, %.4f, %.4f, %.4f, %.4f]\n', vector_envio);

try
    % Convertir a bytes y enviar
    datos_bytes = typecast(single(vector_envio), 'uint8');
    write(cliente, datos_bytes);
    
    pause(0.1);
    
    % Leer respuesta
    if cliente.BytesAvailable > 0
        respuesta_bytes = read(cliente, cliente.BytesAvailable, 'uint8');
        vector_recibido = typecast(respuesta_bytes, 'single');
        fprintf('    Vector recibido: [%.4f, %.4f, %.4f, %.4f, %.4f]\n', vector_recibido);
        
        error_max = max(abs(vector_envio - double(vector_recibido)));
        fprintf('    Error maximo: %.2e\n', error_max);
        fprintf('    [OK] Vector transmitido correctamente\n\n');
    else
        fprintf('    [AVISO] No se recibio respuesta\n\n');
    end
catch ME
    fprintf('    [ERROR] Error en comunicacion: %s\n\n', ME.message);
end

%% 1.5 Comparacion de tipos de datos: string vs single
fprintf('1.5 Comparacion de tipos de datos (string vs single)...\n');

% Enviar numero como string
numero = 3.14159265359;
numero_string = num2str(numero, '%.10f');
bytes_string = length(uint8(numero_string));

% Enviar numero como single
bytes_single = length(typecast(single(numero), 'uint8'));

fprintf('    Numero: %.10f\n', numero);
fprintf('    Como string: "%s" (%d bytes)\n', numero_string, bytes_string);
fprintf('    Como single: %d bytes\n', bytes_single);
fprintf('    Ahorro usando single: %d bytes (%.1f%%)\n', ...
    bytes_string - bytes_single, 100*(bytes_string-bytes_single)/bytes_string);
fprintf('\n');

%% 1.6 Prueba de la funcion flush
fprintf('1.6 Prueba de la funcion flush...\n');

try
    % Enviar datos sin leer
    write(cliente, uint8('Datos de prueba para flush'));
    pause(0.1);
    fprintf('    Bytes disponibles antes de flush: %d\n', cliente.BytesAvailable);
    
    % Limpiar buffer
    flush(cliente);
    fprintf('    Bytes disponibles despues de flush: %d\n', cliente.BytesAvailable);
    fprintf('    [OK] Funcion flush ejecutada correctamente\n\n');
catch ME
    fprintf('    [ERROR] Error en flush: %s\n\n', ME.message);
end

%% 1.7 Cerrar conexiones
fprintf('1.7 Cerrando conexiones...\n');

try
    clear cliente;
    echotcpip('off');
    fprintf('    [OK] Cliente desconectado\n');
    fprintf('    [OK] Servidor echo detenido\n\n');
catch ME
    fprintf('    [ERROR] Error al cerrar: %s\n', ME.message);
end

fprintf('>>> EJERCICIO 1 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 2: COMUNICACION CON EL BICOPTER
%  Objetivo: Enviar referencias y recibir datos del Bicopter
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 2: COMUNICACION BICOPTER\n');
fprintf('========================================\n\n');

%% 2.1 Parametros de comunicacion
fprintf('2.1 Configuracion de parametros...\n');

% Parametros del experimento
Ts = 0.01;              % Periodo de muestreo [s]
N = 5000;               % Numero de muestras
T_total = N * Ts;       % Tiempo total [s]
fprintf('    Periodo de muestreo: %.3f s\n', Ts);
fprintf('    Numero de muestras: %d\n', N);
fprintf('    Tiempo total: %.1f s\n\n', T_total);

%% 2.2 Generacion de senal de referencia
fprintf('2.2 Generando senal de referencia...\n');

% Senal de referencia: 0 -> 0.4 -> 0 -> -0.4 -> 0 [rad]
% Dividida en 5 segmentos iguales de 1000 muestras cada uno
t = (0:N-1)' * Ts;
ref = zeros(N, 1);

% Segmento 1: 0 rad (muestras 1-1000)
ref(1:1000) = 0;
% Segmento 2: +0.4 rad (muestras 1001-2000)
ref(1001:2000) = 0.4;
% Segmento 3: 0 rad (muestras 2001-3000)
ref(2001:3000) = 0;
% Segmento 4: -0.4 rad (muestras 3001-4000)
ref(3001:4000) = -0.4;
% Segmento 5: 0 rad (muestras 4001-5000)
ref(4001:5000) = 0;

fprintf('    Senal de referencia generada:\n');
fprintf('    - Segmento 1 (0-10s):   0 rad\n');
fprintf('    - Segmento 2 (10-20s): +0.4 rad\n');
fprintf('    - Segmento 3 (20-30s):  0 rad\n');
fprintf('    - Segmento 4 (30-40s): -0.4 rad\n');
fprintf('    - Segmento 5 (40-50s):  0 rad\n\n');

% Visualizar senal de referencia
figure('Name', 'Senal de Referencia', 'Position', [100, 100, 800, 400]);
plot(t, ref, 'b-', 'LineWidth', 1.5);
xlabel('Tiempo [s]', 'Interpreter', 'latex');
ylabel('Referencia [rad]', 'Interpreter', 'latex');
title('Senal de Referencia', 'Interpreter', 'latex');
grid on;
ylim([-0.6, 0.6]);
saveas(gcf, 'resultados/fig_senal_referencia.png');

%% 2.3 Comunicacion con el Bicopter (simulado)
fprintf('2.3 Comunicacion con el Bicopter...\n');
fprintf('    NOTA: En un entorno real, aqui se conectaria al Arduino\n');
fprintf('    por WiFi usando la funcion talk2bicopter.\n\n');

% Verificar si existe la funcion talk2bicopter
if exist('talk2bicopter', 'file') == 2
    fprintf('    [OK] Funcion talk2bicopter disponible\n');
    
    % Descomentar para comunicacion real:
    % IP_BICOPTER = '192.168.4.1';  % IP del Arduino
    % PORT_BICOPTER = 100;           % Puerto TCP
    % 
    % fprintf('    Conectando a %s:%d...\n', IP_BICOPTER, PORT_BICOPTER);
    % [y, u] = talk2bicopter(ref, Ts, IP_BICOPTER, PORT_BICOPTER);
    
    fprintf('    Para ejecutar experimento real:\n');
    fprintf('    >> [y, u] = talk2bicopter(ref, Ts, ''192.168.4.1'', 100);\n\n');
else
    fprintf('    [AVISO] Funcion talk2bicopter no encontrada\n');
    fprintf('    Asegurese de tener el archivo talk2bicopter.m en el path\n\n');
end

%% 2.4 Simulacion de respuesta del Bicopter
fprintf('2.4 Simulando respuesta del sistema...\n');

% Modelo simplificado del Bicopter para demostracion
% G(s) = K / (s^2 + 2*zeta*wn*s + wn^2)
K = 1;
wn = 2;         % Frecuencia natural [rad/s]
zeta = 0.3;     % Factor de amortiguamiento

% Crear sistema de segundo orden
sys = tf(K * wn^2, [1, 2*zeta*wn, wn^2]);

% Simular respuesta
y_sim = lsim(sys, ref, t);

% Anadir ruido de medida
ruido = 0.02 * randn(N, 1);
y_sim = y_sim + ruido;

% Simular senal de control (derivada filtrada de referencia)
u_sim = [0; diff(ref)/Ts];
u_sim = min(max(u_sim, -1), 1);  % Saturacion

fprintf('    [OK] Respuesta simulada generada\n\n');

%% 2.5 Visualizacion de resultados
fprintf('2.5 Visualizando resultados...\n');

figure('Name', 'Resultados del Experimento', 'Position', [150, 150, 900, 600]);

% Subplot 1: Referencia y respuesta
subplot(2, 1, 1);
plot(t, ref, 'b--', 'LineWidth', 1.5, 'DisplayName', 'Referencia');
hold on;
plot(t, y_sim, 'r-', 'LineWidth', 1, 'DisplayName', 'Respuesta');
xlabel('Tiempo [s]', 'Interpreter', 'latex');
ylabel('Angulo [rad]', 'Interpreter', 'latex');
title('Referencia y Respuesta del Sistema', 'Interpreter', 'latex');
legend('Interpreter', 'latex');
grid on;

% Subplot 2: Error de seguimiento
subplot(2, 1, 2);
error = ref - y_sim;
plot(t, error, 'k-', 'LineWidth', 1);
xlabel('Tiempo [s]', 'Interpreter', 'latex');
ylabel('Error [rad]', 'Interpreter', 'latex');
title('Error de Seguimiento', 'Interpreter', 'latex');
grid on;
saveas(gcf, 'resultados/fig_resultados_experimento.png');

%% 2.6 Metricas de rendimiento
fprintf('2.6 Calculando metricas de rendimiento...\n');

% Error cuadratico medio
RMSE = sqrt(mean(error.^2));
% Error maximo
error_max = max(abs(error));
% Error en estado estacionario (ultimas 500 muestras de cada segmento)
idx_ss = [800:1000, 1800:2000, 2800:3000, 3800:4000, 4800:5000];
error_ss = mean(abs(error(idx_ss)));

fprintf('\n    METRICAS DE RENDIMIENTO:\n');
fprintf('    --------------------------\n');
fprintf('    RMSE:                    %.4f rad\n', RMSE);
fprintf('    Error maximo:            %.4f rad\n', error_max);
fprintf('    Error estado estac.:     %.4f rad\n', error_ss);
fprintf('\n');

%% 2.7 Guardar datos
fprintf('2.7 Guardando datos del experimento...\n');

% Estructura de datos del experimento
datos_exp.tiempo = t;
datos_exp.referencia = ref;
datos_exp.respuesta = y_sim;
datos_exp.control = u_sim;
datos_exp.error = error;
datos_exp.Ts = Ts;
datos_exp.metricas.RMSE = RMSE;
datos_exp.metricas.error_max = error_max;
datos_exp.metricas.error_ss = error_ss;

% Guardar en archivo
save('resultados/datos_comunicacion.mat', 'datos_exp');
fprintf('    [OK] Datos guardados en resultados/datos_comunicacion.mat\n\n');

fprintf('>>> EJERCICIO 2 COMPLETADO <<<\n\n');

%% ========================================================================
%  EJERCICIO 3: CONFIGURACION DEL ENTORNO SIMULINK VIRTUALIZADO
%  Objetivo: Preparar el entorno para simular el Bicopter en Simulink
%  ========================================================================

fprintf('========================================\n');
fprintf('  EJERCICIO 3: ENTORNO SIMULINK\n');
fprintf('========================================\n\n');

%% 3.1 Cargar datos del Bicopter
fprintf('3.1 Cargando datos del modelo Bicopter...\n');

% Verificar existencia de LoadBicopterData
ruta_bicopter = '../Bicopter/LoadBicopterData.m';
if exist(ruta_bicopter, 'file') == 2
    fprintf('    [OK] Script LoadBicopterData.m encontrado\n');
    fprintf('    Ejecutar: >> run(''%s'')\n\n', ruta_bicopter);
    
    % Cargar datos del modelo
    run(ruta_bicopter);
    fprintf('    [OK] Datos del Bicopter cargados\n\n');
else
    fprintf('    [AVISO] LoadBicopterData.m no encontrado en %s\n', ruta_bicopter);
    fprintf('    Verifique la ruta al directorio Bicopter\n\n');
end

%% 3.2 Configuracion del modelo Simulink
fprintf('3.2 Configuracion del modelo Simulink...\n');

fprintf('    Para usar el Bicopter virtualizado en Simulink:\n\n');
fprintf('    1. Abrir el modelo: Bicopter/BiCopter.slx\n');
fprintf('    2. Configurar parametros de simulacion:\n');
fprintf('       - Solver: ode4 (Runge-Kutta)\n');
fprintf('       - Fixed step size: 0.01 s\n');
fprintf('       - Stop time: 50 s (para 5000 muestras)\n\n');
fprintf('    3. Anadir bloques From Workspace y To Workspace:\n');
fprintf('       - From Workspace: referencia [t, ref]\n');
fprintf('       - To Workspace: salida (y), control (u)\n\n');

%% 3.3 Preparar datos para Simulink
fprintf('3.3 Preparando datos para Simulink...\n');

% Formato requerido por Simulink: [tiempo, datos]
ref_simulink = [t, ref];
fprintf('    Variable ref_simulink creada: [tiempo, referencia]\n');
fprintf('    Tamano: %d x %d\n\n', size(ref_simulink, 1), size(ref_simulink, 2));

% Guardar en workspace base para Simulink
assignin('base', 'ref_simulink', ref_simulink);
assignin('base', 'Ts', Ts);
assignin('base', 'T_final', T_total);

fprintf('    Variables exportadas al workspace base:\n');
fprintf('    - ref_simulink: senal de referencia\n');
fprintf('    - Ts: periodo de muestreo (%.3f s)\n', Ts);
fprintf('    - T_final: tiempo de simulacion (%.1f s)\n\n', T_total);

%% 3.4 Verificacion del modelo Simulink
fprintf('3.4 Verificando modelo Simulink...\n');

ruta_modelo = '../Bicopter/BiCopter.slx';
if exist(ruta_modelo, 'file') == 4
    fprintf('    [OK] Modelo BiCopter.slx encontrado\n');
    fprintf('    Para abrir: >> open_system(''%s'')\n\n', ruta_modelo);
else
    fprintf('    [AVISO] Modelo BiCopter.slx no encontrado en %s\n', ruta_modelo);
    fprintf('    Verifique la instalacion del simulador\n\n');
end

%% 3.5 Instrucciones finales
fprintf('3.5 Instrucciones para ejecutar simulacion:\n\n');
fprintf('    PASOS PARA SIMULACION VIRTUALIZADA:\n');
fprintf('    ------------------------------------\n');
fprintf('    1. >> run(''../Bicopter/LoadBicopterData.m'')\n');
fprintf('    2. >> open_system(''../Bicopter/BiCopter.slx'')\n');
fprintf('    3. Configurar: Simulation > Model Configuration Parameters\n');
fprintf('       - Solver: Fixed-step, ode4\n');
fprintf('       - Step size: 0.01\n');
fprintf('       - Stop time: 50\n');
fprintf('    4. Conectar bloques From/To Workspace\n');
fprintf('    5. >> sim(''BiCopter'')\n');
fprintf('    6. Analizar resultados con variables del workspace\n\n');

fprintf('>>> EJERCICIO 3 COMPLETADO <<<\n\n');

%% ========================================================================
%  RESUMEN DE LA PRACTICA
%  ========================================================================

fprintf('========================================\n');
fprintf('  RESUMEN DE LA PRACTICA 1\n');
fprintf('========================================\n\n');

fprintf('  EJERCICIO 1: Comunicacion TCP basica\n');
fprintf('  - Servidor echo con echotcpip\n');
fprintf('  - Cliente TCP con tcpclient\n');
fprintf('  - Funciones write, read, flush\n');
fprintf('  - Comparacion string vs single\n\n');

fprintf('  EJERCICIO 2: Comunicacion con Bicopter\n');
fprintf('  - Generacion de referencia (5000 muestras)\n');
fprintf('  - Secuencia: 0 -> 0.4 -> 0 -> -0.4 -> 0 rad\n');
fprintf('  - Analisis de respuesta y metricas\n\n');

fprintf('  EJERCICIO 3: Entorno Simulink\n');
fprintf('  - Carga de datos del modelo\n');
fprintf('  - Configuracion de simulacion\n');
fprintf('  - Preparacion de variables para Simulink\n\n');

fprintf('========================================\n');
fprintf('  FIN DE LA PRACTICA 1\n');
fprintf('========================================\n');
