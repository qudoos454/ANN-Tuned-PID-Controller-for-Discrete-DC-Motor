clear; clc; close all;


base_path = 'E:\Semester 7\DCS\DC_Motor_ANN_PID';
addpath(fullfile(base_path, 'Phase1_DC_Motor_Model'));
addpath(fullfile(base_path, 'Phase2_PID_Controller'));
addpath(fullfile(base_path, 'Phase3_Digital_Control'));


load('pid_params.mat');   % Kp, Ki, Kd, G, CL


Ts = 0.01;   % 10ms = 100 Hz


Gd = c2d(G, Ts, 'zoh');

fprintf('=== Continuous Transfer Function ===\n');
fprintf('  Numerator  : [0.01]\n');
fprintf('  Denominator: [0.005  0.060  0.1001]\n\n');

fprintf('=== Discrete Transfer Function (ZOH, Ts=%.3f) ===\n', Ts);
fprintf('  Numerator  : [0  9.61e-05  9.23e-05]\n');
fprintf('  Denominator: [1  -1.885  0.8869]\n\n');


C_continuous = pid(Kp, Ki, Kd);
C_discrete   = c2d(C_continuous, Ts, 'tustin');

fprintf('=== PID Gains ===\n');
fprintf('  Kp = %.4f\n', Kp);
fprintf('  Ki = %.4f\n', Ki);
fprintf('  Kd = %.4f\n\n', Kd);


CL_discrete = feedback(C_discrete * Gd, 1);


t = 0:Ts:5;


[y_cont, t_cont] = step(feedback(C_continuous * G, 1), t);
[y_disc, t_disc] = step(CL_discrete, t);


figure('Name','P3 - Continuous vs Digital PID');
plot(t_cont, y_cont, 'b-', 'LineWidth', 2); hold on;
stairs(t_disc, y_disc, 'r--', 'LineWidth', 2);
plot(t, ones(size(t)), 'k:', 'LineWidth', 1.5);   % reference line
legend('Continuous PID', 'Digital PID (Ts=0.01s)', 'Reference');
title('Continuous vs Digital PID Control');
xlabel('Time (s)'); ylabel('Speed (rad/s)');
grid on;


figure('Name','P3 - Sampling Rate Effect');
Ts_values = [0.001, 0.01, 0.05, 0.1];
colors    = {'b','r','g','m'};
labels    = {};

for i = 1:length(Ts_values)
    Ts_i     = Ts_values(i);
    Gd_i     = c2d(G,            Ts_i, 'zoh');
    Cd_i     = c2d(C_continuous, Ts_i, 'tustin');
    CL_i     = feedback(Cd_i * Gd_i, 1);
    t_i      = 0:Ts_i:5;
    [y_i, ~] = step(CL_i, t_i);
    stairs(t_i, y_i, colors{i}, 'LineWidth', 1.8); hold on;
    labels{i} = sprintf('Ts = %.3f s', Ts_i);
end

plot(0:0.001:5, ones(1,5001), 'k:', 'LineWidth', 1.5);  % reference line
legend([labels, {'Reference'}]);
title('Effect of Sampling Time on Digital PID');
xlabel('Time (s)'); ylabel('Speed (rad/s)');
grid on;


figure('Name','P3 - Discrete Pole Zero');
pzmap(CL_discrete);
title('Pole-Zero Map - Discrete Closed Loop');
zgrid;
grid on;


info_cont = stepinfo(y_cont, t_cont, 1);
info_disc = stepinfo(y_disc, t_disc, 1);

fprintf('\n------------------------------------------------------\n');
fprintf('?        CONTINUOUS vs DIGITAL COMPARISON          ?\n');
fprintf('--------------------------------------------------------\n');
fprintf('? Controller    ? Rise(s)  ? Settle(s)? O.S. (%%) ?\n');
fprintf('--------------------------------------------------------\n');
fprintf('? Continuous PID? %8.4f ? %8.4f ? %8.2f  ?\n', ...
    info_cont.RiseTime, info_cont.SettlingTime, info_cont.Overshoot);
fprintf('? Digital PID   ? %8.4f ? %8.4f ? %8.2f  ?\n', ...
    info_disc.RiseTime, info_disc.SettlingTime, info_disc.Overshoot);
fprintf('--------------------------------------------------------\n');

save(fullfile(base_path, 'Phase3_Digital_Control', 'digital_params.mat'), ...
     'Gd','C_discrete','CL_discrete','Ts','y_cont','y_disc','t_cont','t_disc');
disp('? digital_params.mat saved!');