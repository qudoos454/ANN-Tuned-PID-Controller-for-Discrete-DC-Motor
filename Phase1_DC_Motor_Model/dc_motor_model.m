
clear; clc; close all;

Ra = 1.0;       % Armature resistance (Ohm)
La = 0.5;       % Armature inductance (H)
Kb = 0.01;      % Back-EMF constant (V·s/rad)
Km = 0.01;      % Motor torque constant (N·m/A)
J  = 0.01;      % Moment of inertia (kg·m²)
B  = 0.1;       % Damping coefficient (N·m·s/rad)


% G(s) = Km / [(La*s + Ra)(J*s + B) + Km*Kb]

num = [Km];
den = [La*J,  (La*B + Ra*J),  (Ra*B + Km*Kb)];

G = tf(num, den);

disp('=== DC Motor Transfer Function ===');
disp(G);


figure('Name','Phase 1 - DC Motor Open Loop');
step(G);
title('DC Motor - Open Loop Step Response');
xlabel('Time (s)'); ylabel('Angular Speed (rad/s)');
grid on;


figure('Name','Pole-Zero Map');
pzmap(G);
title('Pole-Zero Map of DC Motor');
grid on;


figure('Name','Bode Plot');
bode(G);
title('Bode Plot - DC Motor');
grid on;

save('dc_motor_params.mat', 'Ra','La','Kb','Km','J','B','G');
disp('Parameters saved to dc_motor_params.mat');