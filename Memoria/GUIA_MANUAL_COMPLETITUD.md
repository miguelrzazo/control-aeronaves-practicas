# GUÍA PASO A PASO PARA COMPLETAR LA MEMORIA

## 📋 ÍNDICE
1. [Práctica 1](#práctica-1---comunicaciones)

---

## ⚠️ PRÁCTICA 1 - Comunicaciones

### Estado Actual
Hay **3 PLACEHOLDERs** que necesitan ser reemplazados:
- Línea 147: Captura Command Window (TCP)
- Línea 339: Gráfica resultados simulación


#### **PASO 2: Crear Script MATLAB para Generar Referencia**

Crea archivo `practica1_experimento.m`:

```matlab
% ========================================
% PRACTICA 1: Simulación Virtualizada
% ========================================

clear; clc; close all;

% Cargar datos del bicóptero
LoadBicopterData;

% Generar señal de referencia
dur = 5000;  % 50 segundos con Ts=0.01
sim_ref = zeros(dur, 1);

% Referencias: cambios cada 10 segundos
sim_ref(1:1000) = 0;        % 0-10s: neutral
sim_ref(1001:2000) = 0.3;   % 10-20s: +0.3 rad
sim_ref(2001:3000) = 0;     % 20-30s: neutral
sim_ref(3001:4000) = -0.3;  % 30-40s: -0.3 rad
sim_ref(4001:5000) = 0;     % 40-50s: neutral

% Crear estructura para From Workspace
sim_ref_ts = timeseries(sim_ref, (0:dur-1)*0.01);

% Ejecutar simulación Simulink
virtual_model = sim('nombre_tu_modelo.slx');

% Extraer datos
tiempo = out_theta.time;
theta = out_theta.data;
ref = sim_ref(1:length(theta));

% Graficar resultados
figure('Position', [100 100 1000 600]);
plot(tiempo, ref, 'b--', 'LineWidth', 2, 'DisplayName', 'Referencia');
hold on;
plot(tiempo, theta, 'r-', 'LineWidth', 1.5, 'DisplayName', 'Θ simulada');
xlabel('Tiempo [s]', 'Interpreter', 'latex');
ylabel('Ángulo [rad]', 'Interpreter', 'latex');
title('Simulación Virtual del Bicóptero - Práctica 1', 'Interpreter', 'latex');
legend('Location', 'best');
grid on;
xlim([0 50]);

% Guardar figura
saveas(gcf, 'practica1_resultados_virtuales.png');

% Mostrar métricas
RMSE = sqrt(mean((theta - ref).^2));
Error_max = max(abs(theta - ref));
fprintf('RMSE: %.4f rad\n', RMSE);
fprintf('Error máximo: %.4f rad\n', Error_max);
```

**CAPTURA DE PANTALLA #2**: Command Window
- Ejecuta: `practica1_experimento.m`
- Presiona PrntScr mostrando:
  - El código ejecutándose
  - Los valores RMSE y Error max al final
- Guarda como: `practica1_command_window.png`

#### **PASO 3: Obtener Gráfica de Resultados**

Ya la tienes si seguiste el paso 2:
- El script genera automáticamente `practica1_resultados_virtuales.png`
- Esta gráfica muestra referencia vs respuesta simulada

### 🎯 Resultado Final

Tendrás 3 archivos listos:
1. ✅ `practica1_simulink_modelo.png` → Reemplaza PLACEHOLDER línea 305
2. ✅ `practica1_command_window.png` → Reemplaza PLACEHOLDER línea 147
3. ✅ `practica1_resultados_virtuales.png` → Reemplaza PLACEHOLDER línea 339

**Inserción en LaTeX:**
```latex
\includegraphics[width=0.9\textwidth]{../1. Comunicaion/resultados/practica1_simulink_modelo.png}
```

---

## 📊 CHECKLIST FINAL

```
PRÁCTICA 1 - COMUNICACIONES (PENDIENTE)
☐ Instalada librería Bicopter desde Moodle
☐ Ejecutado LoadBicopterData
☐ Creado modelo Simulink virtual
☐ Captura de pantalla del modelo (línea 305)
☐ Captura Command Window (línea 147)
☐ Gráfica de resultados (línea 339)
☐ Imágenes guardadas en carpeta de resultados

PRÁCTICA 2 - IDENTIFICACIÓN ✅ COMPLETA
PRÁCTICA 3 - PID ✅ COMPLETA
PRÁCTICA 4 - ANÁLISIS EN FRECUENCIA ✅ COMPLETA
PRÁCTICA 5 - ESPACIO DE ESTADOS ✅ COMPLETA
PRÁCTICA 6 - LQR Y KALMAN ✅ COMPLETA
PRÁCTICA 7 - SISTEMAS DISCRETOS ✅ COMPLETA
```

---

## 🔧 COMANDO FINAL PARA COMPILAR

Una vez completados todos los pasos:

```bash
cd Memoria
pdflatex main.tex
pdflatex main.tex  # Ejecutar dos veces para referencias cruzadas
```

Verificar que **NO aparecen PLACEHOLDER** en el PDF final.

