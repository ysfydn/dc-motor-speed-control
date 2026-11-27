%% step3_saturation_aw.m
% STAGE 3: Control under a realistic voltage limit (±12 V).
%
% Design requirements (1 rad/s step):
%   settling time < 2 s,  overshoot < 5 %,  steady-state error < 1 %,  |u| <= 12 V
%
% Cases compared:
%   1) Textbook PID (100, 200, 10) + ±12 V limit, NO anti-windup
%   2) Same PID + ±12 V limit + clamping anti-windup
%   3) Our design: PI (Kp = 10, Ki = 20), ±12 V + clamping
%      - Ki/Kp = 2 -> the PI zero cancels the motor's slow pole (-2)
%      - Closed loop: s^2 + 10 s + 2*Kp = 0 -> Kp = 10: poles -2.76, -7.24
%      - u(0) = Kp * 1 = 10 V, peak 11.5 V -> never touches the limit by design
%
% The "physical limit" is also plotted: if the full 12 V were applied from
% t = 0, how fast could the motor reach 1 rad/s? No controller can beat it.
%
% Outputs: models/dc_motor_saturation.slx
%          results/03_saturation_aw.png, results/03_results.csv
%          results/model_closed_loop.png, results/model_motor_subsystem.png

clear; clc; close all;
motor_params;
Umax = 12;   % maximum voltage the motor driver can supply [V]

%% --- Model (same structure as Stage 2, output limit enabled in the PID) --
mdl     = 'dc_motor_saturation';
mdlFile = fullfile('models', [mdl '.slx']);
if ~exist('models', 'dir'), mkdir('models'); end
if ~exist('results','dir'), mkdir('results'); end
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(mdlFile, 'file'), delete(mdlFile); end
new_system(mdl);
open_system(mdl);

Kp = 0; Ki = 0; Kd = 0; Nf = 100;

add_block('simulink/Sources/Step', [mdl '/ref'], ...
    'Time','0', 'Before','0', 'After','1', 'Position',[30 95 60 125]);
add_block('simulink/Math Operations/Sum', [mdl '/err'], 'Inputs','+-', ...
    'IconShape','round', 'Position',[110 95 140 125]);
add_block('simulink/Continuous/PID Controller', [mdl '/PID'], ...
    'P','Kp', 'I','Ki', 'D','Kd', 'N','Nf', ...
    'LimitOutput','on', 'UpperSaturationLimit','Umax', 'LowerSaturationLimit','-Umax', ...
    'AntiWindupMode','clamping', 'Position',[190 90 260 130]);
add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Motor'], 'Position',[340 85 420 145]);
add_motor_plant([mdl '/Motor']);
add_block('simulink/Sources/Constant', [mdl '/TL'], 'Value','0', 'Position',[270 160 300 180]);
add_block('simulink/Sinks/Scope', [mdl '/Scope_w'], 'Position',[560 90 590 120]);
add_block('simulink/Sinks/To Workspace', [mdl '/log_w'], 'VariableName','w_log', ...
    'SaveFormat','Timeseries', 'Position',[540 150 610 175]);
add_block('simulink/Sinks/To Workspace', [mdl '/log_u'], 'VariableName','u_log', ...
    'SaveFormat','Timeseries', 'Position',[300 20 370 45]);
add_block('simulink/Sinks/To Workspace', [mdl '/log_i'], 'VariableName','i_log', ...
    'SaveFormat','Timeseries', 'Position',[470 200 540 225]);

c = @(a,bb) add_line(mdl, a, bb, 'autorouting','on');
c('ref/1','err/1');  c('err/1','PID/1');  c('PID/1','Motor/1');  c('PID/1','log_u/1');
c('TL/1','Motor/2'); c('Motor/1','Scope_w/1'); c('Motor/1','log_w/1'); c('Motor/1','err/2');
c('Motor/2','log_i/1');

% Tidy the layout and export pictures of the block diagrams
Simulink.BlockDiagram.arrangeSystem(mdl);
Simulink.BlockDiagram.arrangeSystem([mdl '/Motor']);
set_param(mdl, 'StopTime','6', 'MaxStep','1e-3');
save_system(mdl, mdlFile);
print(['-s' mdl],          '-dpng', fullfile('results','model_closed_loop.png'));
print(['-s' mdl '/Motor'], '-dpng', fullfile('results','model_motor_subsystem.png'));

%% --- Cases ---------------------------------------------------------------
%         name                          Kp   Ki   Kd  anti-windup
cfg = { 'Textbook PID, no anti-windup', 100, 200, 10, 'none';
        'Textbook PID + clamping AW',   100, 200, 10, 'clamping';
        'Our PI (10, 20) + clamping AW', 10,  20,  0, 'clamping' };
n = size(cfg,1);

T = table('Size',[n 8], 'VariableTypes',[{'string'} repmat({'double'},1,6) {'string'}], ...
    'VariableNames',{'Case','Overshoot_pct','SettlingTime_s','SteadyStateError_pct', ...
                     'MaxVoltage_V','MaxCurrent_A','FinalVoltage_V','Requirements'});
res = struct('t',{}, 'w',{}, 'tu',{}, 'u',{});

for k = 1:n
    Kp = cfg{k,2}; Ki = cfg{k,3}; Kd = cfg{k,4};
    set_param([mdl '/PID'], 'AntiWindupMode', cfg{k,5});
    out = sim(mdl);
    w = out.get('w_log'); u = out.get('u_log'); ia = out.get('i_log');
    t = w.Time; y = squeeze(w.Data);
    res(k).t = t; res(k).w = y; res(k).tu = u.Time; res(k).u = squeeze(u.Data);

    info = stepinfo(y, t, 1);            % reference = 1 rad/s
    ess  = 100*abs(1 - y(end));
    umx  = max(abs(res(k).u));
    ok   = info.SettlingTime < 2 && info.Overshoot < 5 && ess < 1 && umx <= Umax + 1e-6;
    if ok, verdict = "all met"; else, verdict = "NOT met"; end
    T(k,:) = {cfg{k,1}, info.Overshoot, info.SettlingTime, ess, umx, ...
              max(abs(squeeze(ia.Data))), res(k).u(end), verdict};
end
set_param([mdl '/PID'], 'AntiWindupMode', 'clamping');   % leave the saved model in its final form
save_system(mdl, mdlFile);

% Physical limit: full 12 V from t = 0
s   = tf('s');
Gtf = K / ((J*s + b)*(L*s + R) + K^2);
tq  = linspace(0, 6, 6001)';
wmax = Umax * step(Gtf, tq);
t_reach = tq(find(wmax >= 0.98, 1));

fprintf('\n===== STAGE 3: control with a ±%g V limit =====\n', Umax);
disp(T);
fprintf('Physical limit: with a constant %g V the motor reaches 98%% at %.2f s at the earliest.\n', Umax, t_reach);
fprintf('Expected (Python): 1) overshoot ~19.4 %%, settling ~3.9 s  2) 0 %%, ~1.24 s  3) 0 %%, ~1.59 s, max u ~11.5 V\n\n');

writetable(T, fullfile('results','03_results.csv'));

%% --- Plot ----------------------------------------------------------------
col = [0.75 0.22 0.17; 0.12 0.31 0.55; 0.12 0.52 0.29];
figure('Color','w', 'Position',[100 100 950 680]);

subplot(2,1,1); hold on; grid on;
fill([0 6 6 0], [0.98 0.98 1.02 1.02], [0.9 0.9 0.9], 'EdgeColor','none', 'HandleVisibility','off');
for k = 1:n, plot(res(k).t, res(k).w, 'LineWidth', 2, 'Color', col(k,:)); end
plot(tq, wmax, ':k', 'LineWidth', 1.5);
yline(1, '--k', 'HandleVisibility','off');
xlim([0 5]); ylim([0 1.3]); ylabel('\omega [rad/s]');
title(sprintf('Speed response with the motor voltage limited to ±%g V (grey band: ±2%%)', Umax));
legend([cfg(:,1); {sprintf('Physical limit (constant %g V)', Umax)}], 'Location','southeast');

subplot(2,1,2); hold on; grid on;
for k = 1:n, plot(res(k).tu, res(k).u, 'LineWidth', 1.6, 'Color', col(k,:)); end
yline(Umax, '--k', '+12 V');
xlim([0 5]); ylim([0 13.5]);
xlabel('Time [s]'); ylabel('u = V [V]');
title('Voltage applied to the motor');
legend(cfg(:,1), 'Location','southeast');
exportgraphics(gcf, fullfile('results','03_saturation_aw.png'), 'Resolution', 150);
