clear; clc; close all;

%% ?? Paths Setup ??
base_path = 'E:\Semester 7\DCS\DC_Motor_ANN_PID';
addpath(fullfile(base_path, 'Phase1_DC_Motor_Model'));
addpath(fullfile(base_path, 'Phase2_PID_Controller'));
addpath(fullfile(base_path, 'Phase3_Digital_Control'));
addpath(fullfile(base_path, 'Phase4_ANN_Model'));
addpath(fullfile(base_path, 'Phase5_Adaptive_ANN_PID'));

%% ?? Load All Data ??
load('pid_params.mat');
load('digital_params.mat');
load('trained_ann.mat');
load('training_data.mat');

%% ?? DC Motor Parameters ??
Ra=1.0; La=0.5; Kb=0.01; Km=0.01; J=0.01; B=0.1;

A  = [-B/J,   Km/J;
      -Kb/La, -Ra/La];
Bu = [0; 1/La];
C  = [1, 0];

%% ?? Simulation Setup ??
t_end     = 10;       % 10s simulation
ref_speed = 1.0;
N         = length(0:Ts:t_end);
t_out     = (0:N-1) * Ts;

%% ?? Initialize ??
x         = [0; 0];
y_out     = zeros(1, N);
Kp_arr    = zeros(1, N);
Ki_arr    = zeros(1, N);
Kd_arr    = zeros(1, N);
u_arr     = zeros(1, N);
error_int = 0;
prev_err  = 0;

%% ??????????????????????????????????????
%  MAIN LOOP
%% ??????????????????????????????????????
for k = 1:N
    y_out(k)  = C * x;
    error     = ref_speed - y_out(k);
    error_int = error_int + error * Ts;
    d_error   = (error - prev_err) / Ts;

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
    u        = max(-24, min(24, u));   % ? 24V limit (12 ki jagah)
    u_arr(k) = u;

    x        = x + Ts*(A*x + Bu*u);
    prev_err = error;
end

%% ?? PLOT 1: Speed + Gains + Voltage ??
figure('Name','P5 - ANN-PID Response');

subplot(3,1,1);
plot(t_out, ref_speed*ones(1,N), 'k--', 'LineWidth',1.5); hold on;
plot(t_out, y_out, 'b-', 'LineWidth', 2);
title('ANN-PID Speed Control');
ylabel('Speed (rad/s)');
legend('Reference','ANN-PID Output');
grid on;

subplot(3,1,2);
plot(t_out, Kp_arr, 'r-', 'LineWidth',1.5); hold on;
plot(t_out, Ki_arr, 'g-', 'LineWidth',1.5);
plot(t_out, Kd_arr, 'b-', 'LineWidth',1.5);
title('Adaptive PID Gains');
ylabel('Gain Value');
legend('Kp','Ki','Kd');
grid on;

subplot(3,1,3);
plot(t_out, u_arr, 'm-', 'LineWidth',1.5);
title('Control Voltage');
ylabel('Voltage (V)');
xlabel('Time (s)');
grid on;

%% ?? PLOT 2: Multiple References ??
figure('Name','P5 - Multiple References');
ref_tests = [0.5, 1.0, 1.5, 2.0];
colors    = {'b','r','g','m'};

for i = 1:length(ref_tests)
    ref_i    = ref_tests(i);
    x_i      = [0;0];
    y_i      = zeros(1,N);
    ei_int   = 0;
    ei_prev  = 0;

    for k = 1:N
        y_i(k) = C * x_i;
        e      = ref_i - y_i(k);
        ei_int = ei_int + e*Ts;
        de     = (e - ei_prev)/Ts;

        ain    = (([e,de,ei_int,ref_i] - inp_mean)./inp_std)';
        g      = net(ain)' .* out_std + out_mean;
        Kp_i   = max(0.5,  g(1));
        Ki_i   = max(0.01, g(2));
        Kd_i   = max(0.01, g(3));

        u_i    = max(-24, min(24, Kp_i*e + Ki_i*ei_int + Kd_i*de));
        x_i    = x_i + Ts*(A*x_i + Bu*u_i);
        ei_prev = e;
    end

    plot(t_out, y_i, colors{i}, 'LineWidth',1.8); hold on;
    plot(t_out, ref_i*ones(1,N), [colors{i} ':'], 'LineWidth',1);
end

title('ANN-PID: Multiple Reference Tracking');
xlabel('Time (s)'); ylabel('Speed (rad/s)');
legend('0.5','ref','1.0','ref','1.5','ref','2.0','ref');
grid on;

%% ?? PLOT 3: Disturbance Rejection ??
figure('Name','P5 - Disturbance Rejection');

x_d     = [0;0];
y_dist  = zeros(1,N);
u_dist  = zeros(1,N);
ei_int  = 0;
ei_prev = 0;
d_start = round(0.4*N);
d_end   = round(0.6*N);

for k = 1:N
    y_dist(k) = C * x_d;
    e         = 1.0 - y_dist(k);
    ei_int    = ei_int + e*Ts;
    de        = (e - ei_prev)/Ts;

    ain       = (([e,de,ei_int,1.0] - inp_mean)./inp_std)';
    g         = net(ain)' .* out_std + out_mean;
    Kp_d      = max(0.5,  g(1));
    Ki_d      = max(0.01, g(2));
    Kd_d      = max(0.01, g(3));

    u_d       = max(-24, min(24, Kp_d*e + Ki_d*ei_int + Kd_d*de));
    u_dist(k) = u_d;

    if k >= d_start && k <= d_end
        u_d = u_d - 2.0;
    end

    x_d     = x_d + Ts*(A*x_d + Bu*u_d);
    ei_prev = e;
end

subplot(2,1,1);
plot(t_out, ones(1,N), 'k--', 'LineWidth',1.5); hold on;
plot(t_out, y_dist, 'b-', 'LineWidth',2);
title('Disturbance Rejection (2s to 6s)');
ylabel('Speed (rad/s)');
legend('Reference','ANN-PID Output');
grid on;

subplot(2,1,2);
plot(t_out, u_dist, 'm-', 'LineWidth',1.5);
title('Control Voltage during Disturbance');
ylabel('Voltage (V)'); xlabel('Time (s)');
grid on;

%% ?? Performance ??
info = stepinfo(y_out, t_out, ref_speed);

fprintf('\n????????????????????????????????????????\n');
fprintf('?      ANN-PID PERFORMANCE             ?\n');
fprintf('????????????????????????????????????????\n');
fprintf('? Rise Time     : %-18.4f  ?\n', info.RiseTime);
fprintf('? Settling Time : %-18.4f  ?\n', info.SettlingTime);
fprintf('? Overshoot     : %-16.2f%%  ?\n', info.Overshoot);
fprintf('? Peak Value    : %-18.4f  ?\n', info.Peak);
fprintf('? Steady State  : %-18.4f  ?\n', y_out(end));
fprintf('? SS Error      : %-18.4f  ?\n', abs(ref_speed - y_out(end)));
fprintf('????????????????????????????????????????\n');

%% ?? Save ??
save(fullfile(base_path,'Phase5_Adaptive_ANN_PID','ann_pid_results.mat'), ...
     't_out','y_out','Kp_arr','Ki_arr','Kd_arr','u_arr');
disp('? ann_pid_results.mat saved!');