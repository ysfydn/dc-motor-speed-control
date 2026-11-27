%% step1_open_loop.m
% STAGE 1: Builds the open-loop DC motor model from its physical equations,
% simulates a 1 V step input and verifies the result against the transfer function.
%
% Equations:
%   Electrical:  L*di/dt = V - R*i - K*w      (back-EMF = K*w)
%   Mechanical:  J*dw/dt = K*i - b*w          (torque   = K*i)
%
% Outputs: models/dc_motor_open_loop.slx
%          results/01_open_loop.png, results/model_open_loop.png

clear; clc; close all;
motor_params;

mdl     = 'dc_motor_open_loop';
mdlFile = fullfile('models', [mdl '.slx']);
if ~exist('models', 'dir'), mkdir('models'); end
if ~exist('results', 'dir'), mkdir('results'); end
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(mdlFile, 'file'), delete(mdlFile); end
new_system(mdl);
open_system(mdl);

%% --- Blocks ------------------------------------------------------------
G  = 'simulink/Math Operations/Gain';
S  = 'simulink/Math Operations/Sum';
I  = 'simulink/Continuous/Integrator';

% Input
add_block('simulink/Sources/Step', [mdl '/V'], ...
    'Time','0', 'Before','0', 'After','1', 'Position',[30 95 60 125]);

% Electrical loop:  V - R*i - K*w  ->  1/L  ->  integrator  ->  i
add_block(S, [mdl '/SumE'], 'Inputs','+--', 'IconShape','rectangular', ...
    'Position',[110 85 140 135]);
add_block(G, [mdl '/invL'], 'Gain','1/L', 'Position',[180 95 220 125]);
add_block(I, [mdl '/Int_i'], 'Position',[260 95 290 125]);
add_block(G, [mdl '/R_gain'], 'Gain','R', 'Orientation','left', ...
    'Position',[240 170 280 200]);

% Current to torque:  i -> K -> torque
add_block(G, [mdl '/Kt'], 'Gain','K', 'Position',[340 95 380 125]);

% Mechanical loop:  K*i - b*w  ->  1/J  ->  integrator  ->  w
add_block(S, [mdl '/SumM'], 'Inputs','+-', 'IconShape','rectangular', ...
    'Position',[430 90 460 130]);
add_block(G, [mdl '/invJ'], 'Gain','1/J', 'Position',[500 95 540 125]);
add_block(I, [mdl '/Int_w'], 'Position',[580 95 610 125]);
add_block(G, [mdl '/b_gain'], 'Gain','b', 'Orientation','left', ...
    'Position',[560 170 600 200]);

% Back-EMF:  w -> K -> electrical sum (negative)
add_block(G, [mdl '/Ke'], 'Gain','K', 'Orientation','left', ...
    'Position',[380 250 420 280]);

% Outputs
add_block('simulink/Sinks/Scope', [mdl '/Scope_w'], 'Position',[700 95 730 125]);
add_block('simulink/Sinks/To Workspace', [mdl '/ToWs_w'], ...
    'VariableName','omega', 'SaveFormat','Timeseries', ...
    'Position',[690 160 760 190]);

%% --- Connections -------------------------------------------------------
c = @(a,bb) add_line(mdl, a, bb, 'autorouting','on');
c('V/1',      'SumE/1');
c('SumE/1',   'invL/1');
c('invL/1',   'Int_i/1');
c('Int_i/1',  'R_gain/1');   c('R_gain/1', 'SumE/2');   % resistive drop
c('Int_i/1',  'Kt/1');
c('Kt/1',     'SumM/1');
c('SumM/1',   'invJ/1');
c('invJ/1',   'Int_w/1');
c('Int_w/1',  'b_gain/1');   c('b_gain/1', 'SumM/2');   % friction
c('Int_w/1',  'Ke/1');       c('Ke/1',     'SumE/3');   % back-EMF
c('Int_w/1',  'Scope_w/1');
c('Int_w/1',  'ToWs_w/1');

set_param(mdl, 'StopTime','3', 'MaxStep','0.01');
save_system(mdl, mdlFile);
print(['-s' mdl], '-dpng', fullfile('results', 'model_open_loop.png'));

%% --- Simulation --------------------------------------------------------
out = sim(mdl);
w   = out.get('omega');
t   = w.Time;
y   = squeeze(w.Data);

%% --- Verification against the transfer function -----------------------
s    = tf('s');
Gtf  = K / ((J*s + b)*(L*s + R) + K^2);
tTF  = linspace(0, 3, 301)';
yTF  = step(Gtf, tTF);
ySim = interp1(t, y, tTF);
info = stepinfo(Gtf);

fprintf('\n===== STAGE 1: Open loop =====\n');
fprintf('Poles                     : %s\n', mat2str(pole(Gtf).', 4));
fprintf('Speed at t=3 s (Simulink) : %.4f rad/s\n', y(end));
fprintf('Steady-state speed (TF)   : %.4f rad/s   (expected ~0.0999)\n', dcgain(Gtf));
fprintf('Settling time (2%%)        : %.2f s       (expected ~2.07)\n', info.SettlingTime);
fprintf('Overshoot                 : %.1f %%\n', info.Overshoot);
fprintf('Max |Simulink - TF|       : %.2e        (should be ~0)\n\n', max(abs(ySim - yTF)));

%% --- Plot --------------------------------------------------------------
figure('Color','w');
plot(t, y, 'LineWidth', 2); hold on;
plot(tTF, yTF, '--', 'LineWidth', 1.5);
grid on; xlabel('Time [s]'); ylabel('\omega [rad/s]');
title('Open loop: speed response to a 1 V step');
legend('Simulink (physical model)', 'Transfer function', 'Location','southeast');
exportgraphics(gcf, fullfile('results', '01_open_loop.png'), 'Resolution', 150);
