clear; clc; close all;

base_path = 'E:\Semester 7\DCS\DC_Motor_ANN_PID';
addpath(fullfile(base_path, 'Phase4_ANN_Model'));
addpath(fullfile(base_path, 'Phase5_Adaptive_ANN_PID'));

load('trained_ann.mat');
load('training_data.mat');

Ra=1.0; La=0.5; Kb=0.01; Km=0.01; J=0.01; B=0.1;
A  = [-B/J, Km/J; -Kb/La, -Ra/La];
Bu = [0; 1/La];
C  = [1, 0];
Ts = 0.01;

fprintf('========================================\n');
fprintf('   ANN-PID LIVE DEMO - DC Motor         \n');
fprintf('========================================\n\n');

fprintf('Enter Target Speed (rad/s) [0.1 to 2.0]:\n');
ref_speed = input('>> ');
if isempty(ref_speed) || ref_speed <= 0
    ref_speed = 1.0;
end
fprintf('Speed set to: %.2f rad/s\n\n', ref_speed);

fprintf('Add Disturbance?  1=Yes  0=No\n');
dist_on = input('>> ');
if isempty(dist_on), dist_on = 0; end

dist_time = 0;
dist_mag  = 0;

if dist_on == 1
    fprintf('Disturbance Time? (seconds) [1 to 8]:\n');
    dist_time = input('>> ');
    if isempty(dist_time), dist_time = 3; end

    fprintf('Disturbance Strength? [1 to 5]:\n');
    dist_mag = input('>> ');
    if isempty(dist_mag), dist_mag = 2; end
    fprintf('Set! Time=%.1fs  Strength=%.1f\n\n', dist_time, dist_mag);
end

fprintf('Simulation Duration? (seconds) [5 to 15]:\n');
t_end = input('>> ');
if isempty(t_end), t_end = 10; end

fprintf('\nStarting...\n\n');
pause(1);

N         = length(0:Ts:t_end);
t_out     = (0:N-1) * Ts;
x         = [0; 0];
y_out     = zeros(1, N);
Kp_arr    = zeros(1, N);
Ki_arr    = zeros(1, N);
Kd_arr    = zeros(1, N);
u_arr     = zeros(1, N);
error_arr = zeros(1, N);
error_int = 0;
prev_err  = 0;

figure('Name','LIVE: ANN-PID Made By Qudoos','Position',[100,100,900,650]);

ax1 = subplot(4,1,1);
h_ref = plot(0, ref_speed, 'k--', 'LineWidth', 1.5); hold on;
h_spd = plot(0, 0, 'b-', 'LineWidth', 2);
title(sprintf('Motor Speed (Qudoos) |  Target = %.2f rad/s', ref_speed));
ylabel('Speed (rad/s)');
legend('Reference','Motor Speed','Location','southeast');
grid on;

ax2 = subplot(4,1,2);
h_kp = plot(0, 0, 'r-', 'LineWidth', 1.5); hold on;
h_ki = plot(0, 0, 'g-', 'LineWidth', 1.5);
h_kd = plot(0, 0, 'b-', 'LineWidth', 1.5);
title('Adaptive PID Gains (ANN Output)- Qudoos');
ylabel('Gain Value');
legend('Kp','Ki','Kd','Location','northeast');
grid on;

ax3 = subplot(4,1,3);
h_volt = plot(0, 0, 'm-', 'LineWidth', 1.5);
title('Control Voltage');
ylabel('Voltage (V)');
grid on;

ax4 = subplot(4,1,4);
h_err = plot(0, 0, 'r-', 'LineWidth', 1.5);
title('Error Signal (Qudoos)');
ylabel('Error');
xlabel('Time (s)');
grid on;

update_every = 50;

for k = 1:N
    y_out(k)     = C * x;
    error        = ref_speed - y_out(k);
    error_int    = error_int + error * Ts;
    d_error      = (error - prev_err) / Ts;
    error_arr(k) = error;

    ann_in      = [error, d_error, error_int, ref_speed];
    ann_in_norm = (ann_in - inp_mean) ./ inp_std;
    gains_norm  = net(ann_in_norm');
    gains       = gains_norm' .* out_std + out_mean;

    Kp_k = max(0.5,  gains(1));
    Ki_k = max(0.01, gains(2));
    Kd_k = max(0.01, gains(3));

    Kp_arr(k) = Kp_k;
    Ki_arr(k) = Ki_k;
    Kd_arr(k) = Kd_k;

    u        = Kp_k*error + Ki_k*error_int + Kd_k*d_error;
    u        = max(-24, min(24, u));
    u_arr(k) = u;

    u_final = u;
    if dist_on == 1
        t_now = (k-1) * Ts;
        if t_now >= dist_time && t_now <= (dist_time + 1.0)
            u_final = u - dist_mag * 3;
        end
    end

    x        = x + Ts * (A*x + Bu*u_final);
    prev_err = error;

    if mod(k, update_every) == 0
        t_vec = t_out(1:k);

        set(h_ref,  'XData', [0 t_out(k)], 'YData', [ref_speed ref_speed]);
        set(h_spd,  'XData', t_vec, 'YData', y_out(1:k));
        set(h_kp,   'XData', t_vec, 'YData', Kp_arr(1:k));
        set(h_ki,   'XData', t_vec, 'YData', Ki_arr(1:k));
        set(h_kd,   'XData', t_vec, 'YData', Kd_arr(1:k));
        set(h_volt, 'XData', t_vec, 'YData', u_arr(1:k));
        set(h_err,  'XData', t_vec, 'YData', error_arr(1:k));

        xlim(ax1, [0 t_end]); xlim(ax2, [0 t_end]);
        xlim(ax3, [0 t_end]); xlim(ax4, [0 t_end]);
        ylim(ax1, [0, ref_speed * 1.4]);

        drawnow limitrate;
    end
end

fprintf('            FINAL RESULTS               \n');
fprintf('========================================\n');
fprintf(' Target Speed  : %.4f rad/s\n', ref_speed);
fprintf(' Final Speed   : %.4f rad/s\n', y_out(end));
fprintf(' Final Error   : %.6f\n',       abs(ref_speed - y_out(end)));
fprintf(' Max Voltage   : %.4f V\n',     max(abs(u_arr)));
fprintf(' Max Kp        : %.4f\n',       max(Kp_arr));
fprintf(' Max Ki        : %.4f\n',       max(Ki_arr));

info = stepinfo(y_out, t_out, ref_speed);
fprintf(' Rise Time     : %.4f s\n',  info.RiseTime);
fprintf(' Settling Time : %.4f s\n',  info.SettlingTime);
fprintf(' Overshoot     : %.2f %%\n', info.Overshoot);
fprintf('========================================\n');

fprintf('\nRun Again?  1=Yes  0=No\n');
again = input('>> ');
if again == 1
    run('live_demo.m');
end