clear; clc; close all;

% ?? Paths Setup ??
base_path = 'E:\Semester 7\DCS\DC_Motor_ANN_PID';
addpath(fullfile(base_path, 'Phase1_DC_Motor_Model'));
addpath(fullfile(base_path, 'Phase2_PID_Controller'));
addpath(fullfile(base_path, 'Phase3_Digital_Control'));
addpath(fullfile(base_path, 'Phase4_ANN_Model'));

% ?? Load Previous Results ??
load('pid_params.mat');      % Kp, Ki, Kd, G
load('digital_params.mat'); % Ts

% ?? Simulation Parameters ??
t = 0:Ts:5;
N = length(t);

% ?? Initialize Storage ??
inputs  = [];   % Features  : [error, d_error, int_error, ref_speed]
outputs = [];   % Targets   : [Kp_adj, Ki_adj, Kd_adj]

% ?? Generate Data for Different Reference Speeds ??
ref_speeds = 0.1:0.1:2.0;   % 20 different speeds

fprintf('Generating training data...\n');

for ref = ref_speeds
    % Simulate closed loop response
    CL_temp = feedback(pid(Kp, Ki, Kd) * G, 1);
    [y, ~]  = step(ref * CL_temp, t);

    % Calculate error signals
    error     = ref - y;
    d_error   = [0; diff(error)/Ts];
    int_error = cumsum(error) * Ts;

    % Features (ANN Inputs)
    feat = [error, d_error, int_error, ref*ones(N,1)];

    % Adaptive Gain Targets (ANN Outputs)
    %  Gains vary based on error magnitude
    kp_adj = Kp * (1 + 0.3 * tanh(error));
    ki_adj = Ki * (1 + 0.1 * tanh(int_error));
    kd_adj = Kd * (1 + 0.2 * tanh(d_error));

    tgt = [kp_adj, ki_adj, kd_adj];

    inputs  = [inputs;  feat];
    outputs = [outputs; tgt];
end

fprintf('Total samples generated: %d\n', size(inputs,1));
fprintf('Input  dimensions: %d x %d\n', size(inputs,1),  size(inputs,2));
fprintf('Output dimensions: %d x %d\n', size(outputs,1), size(outputs,2));

% ?? Normalize Data ??
inp_mean = mean(inputs);
inp_std  = std(inputs) + 1e-8;   % avoid division by zero
out_mean = mean(outputs);
out_std  = std(outputs) + 1e-8;

inputs_norm  = (inputs  - inp_mean) ./ inp_std;
outputs_norm = (outputs - out_mean) ./ out_std;

% ?? Plot Training Data ??
figure('Name','P4a - Training Data');

subplot(2,2,1);
plot(inputs(:,1), 'b.', 'MarkerSize', 2);
title('Error Signal (Training)');
xlabel('Sample'); ylabel('Error'); grid on;

subplot(2,2,2);
plot(inputs(:,2), 'r.', 'MarkerSize', 2);
title('Derivative of Error');
xlabel('Sample'); ylabel('d\_error'); grid on;

subplot(2,2,3);
plot(outputs(:,1), 'g.', 'MarkerSize', 2);
title('Target Kp Values');
xlabel('Sample'); ylabel('Kp'); grid on;

subplot(2,2,4);
plot(outputs(:,2), 'm.', 'MarkerSize', 2);
title('Target Ki Values');
xlabel('Sample'); ylabel('Ki'); grid on;

% ?? Save ??
save(fullfile(base_path, 'Phase4_ANN_Model', 'training_data.mat'), ...
     'inputs','outputs','inputs_norm','outputs_norm', ...
     'inp_mean','inp_std','out_mean','out_std');

disp('? training_data.mat saved!');