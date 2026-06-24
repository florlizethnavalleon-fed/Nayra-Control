% =========================================================================
% VALIDACIÓN Y DEMOSTRACIÓN DINÁMICA DE 2 GDL PARA EL GLIDER
% Modelo simplificado: profundidad z + cabeceo theta
% Proyecto: Underwater Glider - Simulación dinámica con control PID/PD
% =========================================================================

clear; clc; close all;

%% 1. DEFINICIÓN DE PARÁMETROS FÍSICOS Y GEOMÉTRICOS

g = 9.81;               % Aceleración de la gravedad (m/s^2)
rho = 997;              % Densidad del agua dulce (kg/m^3)

% Geometría actualizada del prototipo
radio = 0.0508;         % Radio del cuerpo cilíndrico (m) - diámetro de 4 pulgadas
longitud = 0.90;        % Longitud total actualizada del planeador (m)
L = longitud;           % Longitud característica para cálculo de momento

% Volumen desplazado y área proyectada
Volumen_total = pi * (radio^2) * longitud; 
Area_z = 2 * radio * longitud;   % Área proyectada para movimiento vertical

% Masa real y masa neutra
m_real = 5.00;                         % Masa actual del prototipo (kg)
m_neutra = rho * Volumen_total;        % Masa requerida para flotabilidad neutra (kg)

% Masa añadida hidrodinámica aproximada en eje vertical
m_asociada = rho * Volumen_total;      % Aproximación inicial de masa añadida (kg)

% Límites físicos del sistema de lastre
m_min = 5.00;       % Masa mínima: prototipo actual sin lastre adicional
m_max = 8.50;       % Masa máxima estimada con lastre

% Parámetros de inercia y masa móvil
Iy_total = 0.45;        % Inercia rotacional efectiva aproximada (kg*m^2)
m_movil = 0.5;          % Masa interna deslizable (kg)
dx = 0.02;              % Desfase geométrico de acoplamiento inercial (m)

% Coeficientes de arrastre del fluido
Cd_z = 0.8;             % Coeficiente de arrastre vertical
Cm_theta = 0.5;         % Coeficiente de momento amortiguador

% Límites físicos de cabeceo
theta_max = deg2rad(35);
theta_min = deg2rad(-35);

% Mostrar parámetros principales en consola
fprintf('=====================================================\n');
fprintf(' PARÁMETROS ACTUALIZADOS DEL PROTOTIPO\n');
fprintf('=====================================================\n');
fprintf('Radio del cuerpo: %.4f m\n', radio);
fprintf('Longitud total: %.2f m\n', longitud);
fprintf('Volumen desplazado: %.6f m^3\n', Volumen_total);
fprintf('Masa real del prototipo: %.3f kg\n', m_real);
fprintf('Masa neutra estimada: %.3f kg\n', m_neutra);
fprintf('Margen hasta flotabilidad neutra: %.3f kg\n', m_neutra - m_real);
fprintf('Masa añadida aproximada: %.3f kg\n', m_asociada);
fprintf('=====================================================\n\n');

%% 2. CONFIGURACIÓN TEMPORAL DE INTEGRACIÓN

dt = 0.01;              % Paso de integración (s)
t_final = 60;           % Tiempo total de simulación (s)
t = 0:dt:t_final;
N = length(t);

%% 3. ASIGNACIÓN DE VECTORES DE ESTADO

z = zeros(1, N);        % Profundidad / posición vertical (m)
w = zeros(1, N);        % Velocidad vertical (m/s)
theta = zeros(1, N);    % Ángulo de cabeceo (rad)
q = zeros(1, N);        % Velocidad angular de cabeceo (rad/s)

% Condiciones iniciales de la maniobra
z(1) = -10.0;           % Profundidad inicial: 10 m bajo la superficie
theta(1) = deg2rad(0);  % Ángulo inicial: horizontal

% Restricciones físicas del entorno
z_superficie = 0.0;     % Superficie del agua
z_fondo = -12.0;        % Fondo simulado del lago somero

% Consignas de control
z_ref = -5.0;               % Profundidad deseada (m)
theta_ref = deg2rad(-20);   % Cabeceo deseado (rad)

%% 4. GANANCIAS DE LOS CONTROLADORES EN LAZO CERRADO

% Control PID de profundidad
Kp_z = 0.7805;  
Ki_z = 0.01135;  
Kd_z = 13.42;

err_acum_z = 0;  
err_ant_z = 0;

% Control PD de cabeceo corregido y suavizado
Kp_th = 0.45;    
Kd_th = 0.25;

% Históricos para graficar actuadores y fuerzas
m_hist = zeros(1, N);        % Masa equivalente del sistema de lastre
rx_hist = zeros(1, N);       % Posición de la masa móvil
F_hist = zeros(1, N);        % Fuerza neta vertical
T_hist = zeros(1, N);        % Torque neto

%% 5. BUCLE DE RESOLUCIÓN DINÁMICA MATRICIAL

for k = 1:(N-1)
    
    %% A. CONTROL AUTOMÁTICO DE PROFUNDIDAD
    
    % Error de profundidad
    error_z = z_ref - z(k);
    err_acum_z = err_acum_z + error_z * dt;
    deriv_z = (error_z - err_ant_z) / dt;
    
    % Señal de control PID expresada como fuerza equivalente
    F_control = (Kp_z * error_z) + ...
                (Ki_z * err_acum_z) + ...
                (Kd_z * deriv_z);
    
    % Conversión de fuerza de control a masa equivalente
    m = m_neutra - (F_control / g);
    
    % Saturación física del sistema de lastre
    if m < m_min
        m = m_min;
    end
    
    if m > m_max
        m = m_max;
    end
    
    m_hist(k) = m;
    
    %% B. CONTROL AUTOMÁTICO DE CABECEO
    
    % Error de cabeceo
    error_th = theta_ref - theta(k);
    
    % Término derivativo para amortiguar la velocidad angular q
    deriv_th = 0 - q(k);
    
    % Posición requerida de la masa móvil
    rx = (Kp_th * error_th) + (Kd_th * deriv_th);
    
    % Saturación física del riel interno
    if rx < -0.1
        rx = -0.1;
    end
    
    if rx > 0.1
        rx = 0.1;
    end
    
    rx_hist(k) = rx;
    
    %% C. CÁLCULO DE FUERZAS E HIDRODINÁMICA EXTERNA
    
    % Peso y flotabilidad
    W = m * g;
    B = rho * g * Volumen_total;
    
    % Arrastre hidrodinámico vertical
    F_drag = 0.5 * rho * Cd_z * Area_z * w(k) * abs(w(k));
    
    % Fuerza neta vertical
    F_neta = B - W - F_drag;
    
    % Momento amortiguador hidrodinámico
    Tau_drag = 0.5 * rho * Cm_theta * Area_z * (L^3) * q(k) * abs(q(k));
    
    % Torque generado por la masa móvil
    % SIGNO CORREGIDO:
    % Si rx es negativo, el torque también será negativo y el pitch tenderá a bajar.
    Torque_neto = (m_movil * g * rx) - Tau_drag;
    
    F_hist(k) = F_neta;
    T_hist(k) = Torque_neto;
    
    %% D. RESOLUCIÓN DEL ACOPLAMIENTO INERCIAL
    
    % Masa traslacional efectiva actualizada
    Mt = m + m_asociada;
    
    % Matriz de masa acoplada
    M_sistema = [  Mt,             -m_movil * dx ; 
                  -m_movil * dx,    Iy_total     ];
              
    F_sistema = [ F_neta ; 
                  Torque_neto ];
              
    % Despeje numérico de aceleraciones
    aceleraciones = M_sistema \ F_sistema;
    
    a_z = aceleraciones(1);       % Aceleración vertical
    alpha_th = aceleraciones(2);  % Aceleración angular de cabeceo
    
    %% E. INTEGRACIÓN NUMÉRICA DE EULER
    
    % Actualización de velocidad y profundidad
    w(k+1) = w(k) + a_z * dt;
    z(k+1) = z(k) + w(k+1) * dt;
    
    % Actualización de velocidad angular y pitch
    q(k+1) = q(k) + alpha_th * dt;
    theta(k+1) = theta(k) + q(k+1) * dt;
    
    %% F. RESTRICCIONES FÍSICAS
    
    % No puede superar la superficie
    if z(k+1) > z_superficie
        z(k+1) = z_superficie;
        w(k+1) = 0;
    end
    
    % No puede atravesar el fondo del lago/tanque simulado
    if z(k+1) < z_fondo
        z(k+1) = z_fondo;
        w(k+1) = 0;
    end
    
    % Restricción física del ángulo de cabeceo
    if theta(k+1) > theta_max
        theta(k+1) = theta_max;
        q(k+1) = 0;
    end
    
    if theta(k+1) < theta_min
        theta(k+1) = theta_min;
        q(k+1) = 0;
    end
    
    % Actualizar error anterior
    err_ant_z = error_z;
end

% Completar últimos valores históricos
m_hist(N) = m_hist(N-1);
rx_hist(N) = rx_hist(N-1);
F_hist(N) = F_hist(N-1);
T_hist(N) = T_hist(N-1);

%% 6. GRÁFICAS PRINCIPALES DE LA SIMULACIÓN 2 GDL

figure('Name', 'Demostración Matemática del Modelo de 2 GDL', 'Color', 'w');

% Subplot 1: Respuesta de profundidad
subplot(2,2,1);
plot(t, z, 'b', 'LineWidth', 2); hold on;
plot(t, ones(size(t))*z_ref, 'r--', 'LineWidth', 1.5);
plot(t, ones(size(t))*z_fondo, 'k:', 'LineWidth', 1.2);
grid on;
title('Respuesta Temporal de Profundidad (Z)');
xlabel('Tiempo (s)');
ylabel('Profundidad (m)');
legend({'Trayectoria simulada', 'Consigna deseada', 'Fondo simulado'}, ...
       'Location', 'southeast');

% Subplot 2: Respuesta de cabeceo
subplot(2,2,2);
plot(t, rad2deg(theta), 'g', 'LineWidth', 2); hold on;
plot(t, ones(size(t))*rad2deg(theta_ref), 'r--', 'LineWidth', 1.5);
plot(t, ones(size(t))*rad2deg(theta_max), 'k:', 'LineWidth', 1.0);
plot(t, ones(size(t))*rad2deg(theta_min), 'k:', 'LineWidth', 1.0);
grid on;
title('Respuesta Temporal de Cabeceo (\theta)');
xlabel('Tiempo (s)');
ylabel('Ángulo de pitch (grados)');
legend({'Ángulo simulado', 'Consigna deseada', 'Límites físicos'}, ...
       'Location', 'southeast');

% Subplot 3: Evolución de la masa equivalente
subplot(2,2,3);
plot(t, m_hist, 'k', 'LineWidth', 2); hold on;
plot(t, ones(size(t))*m_neutra, 'r--', 'LineWidth', 1.2);
plot(t, ones(size(t))*m_real, 'b:', 'LineWidth', 1.2);
grid on;
title('Evolución de la Masa Equivalente del Lastre');
xlabel('Tiempo (s)');
ylabel('Masa (kg)');
legend({'Masa controlada', 'Masa neutra', 'Masa real'}, ...
       'Location', 'best');

% Subplot 4: Posición de la masa móvil
subplot(2,2,4);
plot(t, rx_hist, 'm', 'LineWidth', 2);
grid on;
title('Desplazamiento de la Masa Móvil Interna (r_x)');
xlabel('Tiempo (s)');
ylabel('Posición mecánica (m)');
ylim([-0.12 0.12]);

%% 7. GRÁFICAS COMPLEMENTARIAS DE VELOCIDADES Y ESFUERZOS

figure('Name', 'Variables Dinámicas Complementarias', 'Color', 'w');

% Velocidad vertical
subplot(2,2,1);
plot(t, w, 'b', 'LineWidth', 2);
grid on;
title('Velocidad Vertical (w)');
xlabel('Tiempo (s)');
ylabel('Velocidad (m/s)');

% Velocidad angular
subplot(2,2,2);
plot(t, rad2deg(q), 'g', 'LineWidth', 2);
grid on;
title('Velocidad Angular de Cabeceo (q)');
xlabel('Tiempo (s)');
ylabel('Velocidad angular (deg/s)');

% Fuerza neta vertical
subplot(2,2,3);
plot(t, F_hist, 'k', 'LineWidth', 2);
grid on;
title('Fuerza Neta Vertical');
xlabel('Tiempo (s)');
ylabel('Fuerza (N)');

% Torque neto
subplot(2,2,4);
plot(t, T_hist, 'm', 'LineWidth', 2);
grid on;
title('Torque Neto de Cabeceo');
xlabel('Tiempo (s)');
ylabel('Torque (N·m)');

%% 8. MENSAJE FINAL EN CONSOLA

fprintf('\n=====================================================\n');
fprintf(' RESUMEN DE SIMULACIÓN 2 GDL\n');
fprintf('=====================================================\n');
fprintf('Profundidad inicial: %.2f m\n', z(1));
fprintf('Profundidad final: %.2f m\n', z(end));
fprintf('Profundidad deseada: %.2f m\n', z_ref);
fprintf('Pitch final: %.2f grados\n', rad2deg(theta(end)));
fprintf('Pitch deseado: %.2f grados\n', rad2deg(theta_ref));
fprintf('Masa final controlada: %.3f kg\n', m_hist(end));
fprintf('Posición final masa móvil: %.3f m\n', rx_hist(end));
fprintf('=====================================================\n');