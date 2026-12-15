clear; clc; close all;


Ra = 1.0;   La = 0.5;   Kb = 0.01;
Km = 0.01;  J  = 0.01;  B  = 0.1;

num = [Km];
den = [La*J, (La*B + Ra*J), (Ra*B + Km*Kb)];
G = tf(num, den);

C_pid = pidtune(G, 'PID');
Kp = C_pid.Kp;
Ki = C_pid.Ki;
Kd = C_pid.Kd;

fprintf('=== Auto-Tuned PID Gains ===\n');
fprintf('Kp = %.4f\n', Kp);
fprintf('Ki = %.4f\n', Ki);
fprintf('Kd = %.4f\n', Kd);


CL = feedback(C_pid * G, 1);


figure('Name','P2 - Open vs Closed Loop');
subplot(2,1,1);
step(G);
title('Open Loop Step Response');
xlabel('Time (s)'); ylabel('Speed (rad/s)'); grid on;

subplot(2,1,2);
step(CL);
title('PID Closed Loop Step Response');
xlabel('Time (s)'); ylabel('Speed (rad/s)'); grid on;


figure('Name','P2 - Root Locus');
rlocus(G);
title('Root Locus - DC Motor');
grid on;


figure('Name','P2 - Bode');
bode(CL);
title('Bode Plot - Closed Loop PID');
grid on;


info = stepinfo(CL);
fprintf('\n=== PID Step Response Performance ===\n');
fprintf('Rise Time    : %.4f s\n', info.RiseTime);
fprintf('Settling Time: %.4f s\n', info.SettlingTime);
fprintf('Overshoot    : %.2f %%\n', info.Overshoot);
fprintf('Peak Value   : %.4f\n',   info.Peak);


save('pid_params.mat', 'Kp','Ki','Kd','CL','G');
disp('? pid_params.mat saved!');
