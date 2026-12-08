# altitude-control-drone
This work presents the dynamic model of a specific drone, the discretization of the proposed controllers, and the implementation of a Kalman filter to observe two variables.
# MSP DRON — Altitude Control & Discrete Kalman Observer

Modelado, discretización, control en cascada y estimación de estados mediante filtro de Kalman discreto para el control de altitud (ascenso/descenso alrededor de *hover*) de un cuadricóptero en configuración **X** (`m = 0.953 kg`, `SOC = 60%`, `PWM_hover = 1288.59 µs`, saturación `±100 µs`).

## Etapas del proyecto

1. **Etapa 1 — Modelado, linealización y discretización ZOH:** Modelo no lineal de **22 variables de estado** (corrientes y velocidades de 4 motores, batería LiPo 3S 1RC, posición, velocidad, actitud y velocidades angulares), linealización en *hover*, análisis del canal colectivo (`ΔPWM -> ΔT`) y discretización exacta por retenedor de orden cero (`T = 5 ms` para el canal colectivo).
2. **Etapa 2 — Control en cascada y comparación temporal:** Lazo interno de velocidad de rotores (`PI`) y lazo externo de altitud (`PD` con filtro derivativo) ejecutados a `T = 0.01 s` (`100 Hz`). Comparación entre **control continuo**, **aproximación por Tustin** y **diseño directo discreto**, evaluados sobre la planta lineal, la planta no lineal de 22 estados, variación de masa (`+15%`) y retardo (`5 ms`).
3. **Etapa 3 — Observador con filtro de Kalman discreto:** Estimador discreto (`T_s = 0.01 s`) para altura incremental y velocidad vertical a partir de medición barométrica ruidosa (BMP280) y velocidad colectiva de rotores, validado en lazo cerrado con el controlador en cascada frente a ruido, perturbaciones verticales y cambio de masa.

## Cómo ejecutar el código

Requisitos: **MATLAB** y **Simulink** (con *Control System Toolbox* para diseño/análisis de sistemas lineales y discretos).

1. Abrí **MATLAB** y establecé como *Current Folder* la carpeta del proyecto (o de la etapa correspondiente) donde se encuentren los scripts `.m` y modelos `.slx`.
2. Ejecutá primero los **scripts de inicialización** correspondientes a cada etapa para cargar parámetros, punto de operación y matrices en el *Workspace* (por ejemplo, los scripts de inicialización lineal y no lineal de la Etapa 1).
3. Corré los **scripts principales de simulación/análisis** en MATLAB para generar las comparaciones y archivos `.mat`, o abrí los **archivos `.slx` en Simulink** y presioná **Run** (asegurándote de tener cargadas previamente las variables de inicialización).
