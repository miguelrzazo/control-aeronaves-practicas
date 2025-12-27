% =========================================================================
% PRÁCTICA 1: SCRIPT DE PRUEBA RÁPIDA
% =========================================================================
% Script simplificado para verificar rápidamente la comunicación
% Útil para depuración y pruebas iniciales
% =========================================================================

clear all; close all; clc;

%% Configuración
IP = '192.168.137.133';  % Cambiar si es necesario
N_OUT = 3;

fprintf('=== PRUEBA RÁPIDA DE COMUNICACIÓN ===\n\n');

%% Test de conexión
fprintf('1. Probando conexión TCP...\n');
try
    t = tcpclient(IP, 25000, 'Timeout', 5);
    fprintf('   ✓ Conexión OK\n');
    clear t;
catch
    fprintf('   ✗ Error: No se puede conectar\n');
    fprintf('   Verifica IP y que el bicóptero esté encendido\n');
    return;
end

%% Enviar señal simple
fprintf('2. Enviando señal de prueba...\n');
u = ones(200, 1) * 0.2;  % 2 segundos, amplitud 0.2

try
    data = talk2bicopter(IP, N_OUT, u);
    fprintf('   ✓ Datos recibidos: %d muestras\n', size(data, 1));
catch ME
    fprintf('   ✗ Error: %s\n', ME.message);
    return;
end

%% Mostrar resultados
fprintf('3. Mostrando resultados...\n');

t = (0:length(data)-1) * 0.01;

figure('Name', 'Test Rápido');
subplot(2,1,1);
plot(t, u, 'b-', t, data(:,1), 'r-');
legend('Entrada', 'Posicion', 'Interpreter', 'latex');
xlabel('', 'Interpreter', 'latex'); ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

subplot(2,1,2);
plot(t, data(:,2), 'g-');
xlabel('', 'Interpreter', 'latex'); ylabel('', 'Interpreter', 'latex');
title('', 'Interpreter', 'latex');
grid on;

fprintf('\n=== PRUEBA COMPLETADA ===\n');
fprintf('El sistema está listo para las prácticas.\n');
