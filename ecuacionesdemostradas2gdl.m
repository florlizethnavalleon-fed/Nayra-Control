% =========================================================================
% DEDUCCIÓN ANALÍTICA Y SIMBÓLICA DEL MODELO DE 2 GDL DEL GLIDER
% =========================================================================
clear; clc;

% 1. Definir las variables físicas como elementos simbólicos
syms M11 M22 mc F_ext tau_ext real

% M11 : Masa total + Masa asociada (eje Z)
% M22 : Inercia total + Inercia asociada (eje Pitch)
% mc  : Término de acoplamiento inercial (m_movil * dx)
% F_ext  : Fuerzas externas netas (Flotabilidad - Arrastre)
% tau_ext: Torques externos netos (Gravedad masa móvil - Amortiguamiento)

fprintf('--- 1. CONFIGURACIÓN DEL SISTEMA MATRICIAL ORIGINAL ---\n\n');

% 2. Construir la Matriz de Masa (M) y el Vector de Fuerzas (F)
M = [ M11, -mc ; 
     -mc,   M22 ]

F = [F_ext ; 
     tau_ext]

fprintf('\n--- 2. CÁLCULO DEL DETERMINANTE DEL SISTEMA (Delta) ---\n');
Delta = det(M)

fprintf('\n--- 3. CÁLCULO DE LA MATRIZ INVERSA DE MASA (M^-1) ---\n');
M_inversa = inv(M)

fprintf('\n--- 4. DESPEJE ANALÍTICO DE LAS ACELERACIONES PÚRAS ---\n');
% Se calcula: Aceleraciones = M^-1 * F
Aceleraciones = M_inversa * F;

% Aislar las respuestas para mostrarlas de forma elegante
z_dos_puntos = Aceleraciones(1);
theta_dos_puntos = Aceleraciones(2);

% Mostrar el resultado simplificado en la ventana de comandos
fprintf('\n=================================================================\n');
fprintf('ECUACIÓN FINAL DESACOPLADA PARA LA ACELERACIÓN VERTICAL (z):\n');
fprintf('=================================================================\n');
disp(simplify(z_dos_puntos));

fprintf('\n=================================================================\n');
fprintf('ECUACIÓN FINAL DESACOPLADA PARA LA ACELERACIÓN DE CABECEO (theta):\n');
fprintf('=================================================================\n');
disp(simplify(theta_dos_puntos));