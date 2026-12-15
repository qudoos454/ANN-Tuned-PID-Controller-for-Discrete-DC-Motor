function ann_pid_sfunc(block)
setup(block);

function setup(block)
block.NumInputPorts  = 1;
block.NumOutputPorts = 4;

block.InputPort(1).Dimensions        = 1;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode      = 'Sample';

block.OutputPort(1).Dimensions   = 1;
block.OutputPort(1).SamplingMode = 'Sample';
block.OutputPort(2).Dimensions   = 1;
block.OutputPort(2).SamplingMode = 'Sample';
block.OutputPort(3).Dimensions   = 1;
block.OutputPort(3).SamplingMode = 'Sample';
block.OutputPort(4).Dimensions   = 1;
block.OutputPort(4).SamplingMode = 'Sample';

block.SampleTimes = [0.01 0];

block.RegBlockMethod('Outputs',   @Outputs);
block.RegBlockMethod('Terminate', @Terminate);

function Outputs(block)
persistent net_p inp_mean_p inp_std_p out_mean_p out_std_p
persistent int_err prev_err

if isempty(net_p)
    base_path = 'E:\Semester 7\DCS\DC_Motor_ANN_PID';
    addpath(fullfile(base_path,'Phase4_ANN_Model'));
    data       = load('trained_ann.mat');
    td         = load('training_data.mat');
    net_p      = data.net;
    inp_mean_p = td.inp_mean;
    inp_std_p  = td.inp_std;
    out_mean_p = td.out_mean;
    out_std_p  = td.out_std;
    int_err    = 0;
    prev_err   = 0;
end

Ts  = 0.01;
err = block.InputPort(1).Data;

int_err = int_err + err * Ts;
d_err   = (err - prev_err) / Ts;

ain      = [err, d_err, int_err, 1.0];
ain_norm = (ain - inp_mean_p) ./ inp_std_p;

g     = net_p(ain_norm');
gains = g' .* out_std_p + out_mean_p;

Kp = max(0.5,  gains(1));
Ki = max(0.01, gains(2));
Kd = max(0.01, gains(3));

u  = Kp*err + Ki*int_err + Kd*d_err;
u  = max(-24, min(24, u));

block.OutputPort(1).Data = u;
block.OutputPort(2).Data = Kp;
block.OutputPort(3).Data = Ki;
block.OutputPort(4).Data = Kd;

prev_err = err;

function Terminate(block)