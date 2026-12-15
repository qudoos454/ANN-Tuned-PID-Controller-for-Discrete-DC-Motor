clear; clc; close all;

% ?? Paths Setup ??
base_path = 'E:\Semester 7\DCS\DC_Motor_ANN_PID';
addpath(fullfile(base_path, 'Phase1_DC_Motor_Model'));
addpath(fullfile(base_path, 'Phase2_PID_Controller'));
addpath(fullfile(base_path, 'Phase3_Digital_Control'));
addpath(fullfile(base_path, 'Phase4_ANN_Model'));

% ?? Load Training Data ??
load('training_data.mat');

% ?? Prepare Data ??
X = inputs_norm';    % 4 x N
Y = outputs_norm';   % 3 x N

fprintf('Training samples : %d\n', size(X,2));
fprintf('Input  features  : %d\n', size(X,1));
fprintf('Output targets   : %d\n', size(Y,1));

% ?? Create Neural Network ??
hiddenLayers = [15, 10];
net = feedforwardnet(hiddenLayers);

% ?? Activation Functions ??
net.layers{1}.transferFcn = 'tansig';
net.layers{2}.transferFcn = 'tansig';
net.layers{3}.transferFcn = 'purelin';

% ?? Training Algorithm ??
net.trainFcn   = 'trainlm';
net.performFcn = 'mse';

% ?? Training Parameters ??
net.trainParam.epochs   = 1000;
net.trainParam.goal     = 1e-5;
net.trainParam.lr       = 0.01;
net.trainParam.show     = 25;
net.trainParam.min_grad = 1e-7;
net.trainParam.max_fail = 10;

% ?? Data Division ??
net.divideParam.trainRatio = 0.70;
net.divideParam.valRatio   = 0.15;
net.divideParam.testRatio  = 0.15;

% ?? Train Network ??
fprintf('\nTraining ANN... please wait\n');
[net, tr] = train(net, X, Y);
fprintf('Training complete!\n');

% ?? Training Performance Plots ??
figure('Name','P4b - ANN Training Performance');

subplot(2,2,1);
plotperform(tr);
title('Training Performance (MSE)');

subplot(2,2,2);
plottrainstate(tr);
title('Training State');

subplot(2,2,3);
plotregression(Y, net(X));
title('Regression (Target vs Output)');

subplot(2,2,4);
ploterrhist(Y - net(X));
title('Error Histogram');

% ?? Test ANN ??
Y_pred   = net(X);
Y_actual = Y;

% ?? Performance Metrics 
diff_sq   = (Y_actual - Y_pred).^2;
mse_train = mean(diff_sq(:));
rmse      = sqrt(mse_train);

diff_num  = (Y_actual - Y_pred).^2;
diff_den  = (Y_actual - mean(Y_actual(:))).^2;
r_squared = 1 - sum(diff_num(:)) / sum(diff_den(:));

fprintf('-------------------------------------------\n');
fprintf('?     ANN TRAINING RESULTS         ?\n');
fprintf('-------------------------------------------\n');
fprintf('? MSE        : %-20.6f  ?\n', mse_train);
fprintf('? RMSE       : %-20.6f  ?\n', rmse);
fprintf('? R-squared  : %-20.6f  ?\n', r_squared);
fprintf('? Epochs     : %-20d  ?\n', tr.num_epochs);
fprintf('? Best Epoch : %-20d  ?\n', tr.best_epoch);
fprintf('-------------------------------------------\n');

% ?? Prediction vs Actual Plot ??
figure('Name','P4b - ANN Prediction vs Actual');

gain_names = {'Kp', 'Ki', 'Kd'};
for i = 1:3
    subplot(3,1,i);
    plot(Y_actual(i,1:200), 'b-',  'LineWidth', 1.5); hold on;
    plot(Y_pred(i,1:200),   'r--', 'LineWidth', 1.5);
    legend(['Actual ' gain_names{i}], ['Predicted ' gain_names{i}]);
    title(['ANN Prediction: ' gain_names{i}]);
    xlabel('Sample'); ylabel('Normalized Value');
    grid on;
end

% ?? Save ??
save(fullfile(base_path, 'Phase4_ANN_Model', 'trained_ann.mat'), ...
     'net', 'tr');
disp('? trained_ann.mat saved!');