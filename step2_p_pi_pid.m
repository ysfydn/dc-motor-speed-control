%% step2_p_pi_pid.m
% STAGE 2: Closed-loop speed control. Compares P, PI and PID controllers on
% the same motor. Reference: 1 rad/s step.
%
%   ref --> (+) --> [PID] --u--> [Motor] --w--> output
%            ^-                              |
%            |_______________________________|
%
% Controller gains are the textbook values from the CTMS DC Motor Speed example.
% Every Simulink result is verified against the transfer function (as in Stage 1).
% The control signal u(t), i.e. the voltage applied to the motor, is logged too:
% a controller that looks good on paper may ask for a voltage no driver can supply.
%
% Outputs: models/dc_motor_closed_loop.slx
%          results/02_p_pi_pid.png, results/02_kp_sweep.png, results/02_results.csv

clear; clc; close all;
motor_params;

%% --- Model ------------------------------------------------------------
mdl     = 'dc_motor_closed_loop';
mdlFile = fullfile('models', [mdl '.slx']);
if ~exist('models', 'dir'), mkdir('models'); end
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(mdlFile, 'file'), delete(mdlFile); end
new_system(mdl);
open_system(mdl);

% Controller gains are workspace variables, changed before each run
Kp = 0; Ki = 0; Kd = 0;
Nf = 100;   % derivative filter coefficient (Simulink default): D*N*s/(s+N)

add_block('simulink/Sources/Step', [mdl '/ref'], ...
    'Time','0', 'Before','0', 'After','1', 'Position',[30 95 60 125]);
add_block('simulink/Math Operations/Sum', [mdl '/err'], 'Inputs','+-', ...
    'IconShape','round', 'Position',[110 95 140 125]);
add_block('simulink/Continuous/PID Controller', [mdl '/PID'], ...
    'P','Kp', 'I','Ki', 'D','Kd', 'N','Nf', 'Position',[190 90 260 130]);
add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Motor'], 'Position',[340 85 420 145]);
add_motor_plant([mdl '/Motor']);
add_block('simulink/Sources/Constant', [mdl '/TL'], 'Value','0', 'Position',[270 160 300 180]);

add_block('simulink/Sinks/Scope', [mdl '/Scope_w'], 'Position',[560 90 590 120]);
add_block('simulink/Sinks/To Workspace', [mdl '/log_w'], 'VariableName','w_log', ...
    'SaveFormat','Timeseries', 'Position',[540 150 610 175]);
add_block('simulink/Sinks/To Workspace', [mdl '/log_u'], 'VariableName','u_log', ...
    'SaveFormat','Timeseries', 'Position',[300 20 370 45]);
add_block('simulink/Sinks/Terminator', [mdl '/Term_i'], 'Position',[470 130 490 150]);

c = @(a,bb) add_line(mdl, a, bb, 'autorouting','on');
c('ref/1',   'err/1');
c('err/1',   'PID/1');
c('PID/1',   'Motor/1');
c('PID/1',   'log_u/1');
c('TL/1',    'Motor/2');
c('Motor/1', 'Scope_w/1');
c('Motor/1', 'log_w/1');
c('Motor/1', 'err/2');        % feedback
c('Motor/2', 'Term_i/1');     % current output not used in this stage

set_param(mdl, 'StopTime','3', 'MaxStep','1e-3');
save_system(mdl, mdlFile);

%% --- Controllers to compare -------------------------------------------
%          name    Kp   Ki   Kd
cfg = {   'P',    100,   0,   0;
          'PI',   100, 200,   0;
          'PID',  100, 200,  10 };

s   = tf('s');
Gtf = K / ((J*s + b)*(L*s + R) + K^2);
n   = size(cfg, 1);
res = struct('w',{}, 'u',{}, 't',{}, 'tu',{});
T   = table('Size',[n 8], 'VariableTypes',[{'string'} repmat({'double'},1,7)], ...
    'VariableNames',{'Controller','Overshoot_pct','SettlingTime_s','RiseTime_s', ...
                     'FinalValue','SteadyStateError_pct','MaxVoltage_V','MaxDiff_SimVsTF'});

for k = 1:n
    Kp = cfg{k,2}; Ki = cfg{k,3}; Kd = cfg{k,4};
    out = sim(mdl);
    w = out.get('w_log');  u = out.get('u_log');
    t = w.Time;  y = squeeze(w.Data);
    res(k).t = t;  res(k).w = y;  res(k).tu = u.Time;  res(k).u = squeeze(u.Data);

    info = stepinfo(y, t, y(end));     % relative to its own final value

    % Verification: same closed loop computed with transfer functions
    if Kd == 0, C = pid(Kp, Ki); else, C = pid(Kp, Ki, Kd, 1/Nf); end
    Tcl = feedback(C*Gtf, 1);
    tq  = linspace(0, 3, 601)';
    d   = max(abs(interp1(t, y, tq) - step(Tcl, tq)));

    T(k,:) = {cfg{k,1}, info.Overshoot, info.SettlingTime, info.RiseTime, ...
              y(end), 100*(1 - y(end)), max(abs(res(k).u)), d};
end

fprintf('\n===== STAGE 2: P / PI / PID comparison (reference 1 rad/s) =====\n');
disp(T);
fprintf('Expected (computed independently in Python):\n');
fprintf('  P  : overshoot ~24.9 %%, settling ~0.57 s, final 0.909, max u = 100 V\n');
fprintf('  PI : overshoot ~30.5 %%, settling ~0.77 s, final 1.000, max u ~ 101 V\n');
fprintf('  PID: overshoot ~0.9 %%,  settling ~0.27 s, final 1.000, max u ~ 1100 V\n');
fprintf('MaxDiff_SimVsTF should be ~0 (Simulink and transfer function agree).\n\n');

if ~exist('results', 'dir'), mkdir('results'); end
writetable(T, fullfile('results', '02_results.csv'));

%% --- Plot 1: speed and control signal ----------------------------------
col = [0.12 0.31 0.55; 0.75 0.22 0.17; 0.12 0.52 0.29];
figure('Color','w', 'Position',[100 100 900 650]);

subplot(2,1,1); hold on; grid on;
for k = 1:n, plot(res(k).t, res(k).w, 'LineWidth', 2, 'Color', col(k,:)); end
yline(1, '--k', 'Reference');
xlim([0 1.5]); ylabel('\omega [rad/s]');
title('Closed-loop speed response (reference: 1 rad/s)');
legend(cfg(:,1), 'Location','southeast');

subplot(2,1,2); hold on; grid on;
for k = 1:n, plot(res(k).tu, res(k).u, 'LineWidth', 1.6, 'Color', col(k,:)); end
xlim([0 1.5]); ylim([-20 120]);
xlabel('Time [s]'); ylabel('u = V [V]');
title('Voltage applied to the motor (control signal)');
text(0.03, 112, sprintf('PID peak: %.0f V (off the axis)', T.MaxVoltage_V(3)), ...
    'Color', col(3,:), 'FontWeight','bold');
legend(cfg(:,1), 'Location','northeast');
exportgraphics(gcf, fullfile('results','02_p_pi_pid.png'), 'Resolution',150);

%% --- Plot 2: effect of Kp in a P controller ----------------------------
Kp_list = [10 50 100 300];
figure('Color','w', 'Position',[150 150 800 420]); hold on; grid on;
tq = linspace(0, 1.5, 1501)';
leg = strings(1, numel(Kp_list));
for k = 1:numel(Kp_list)
    Tk = feedback(Kp_list(k)*Gtf, 1);
    plot(tq, step(Tk, tq), 'LineWidth', 2);
    leg(k) = sprintf('K_p = %d  (final %.3f)', Kp_list(k), dcgain(Tk));
end
yline(1, '--k');
xlabel('Time [s]'); ylabel('\omega [rad/s]');
title('P control only: larger K_p reduces the error but increases overshoot');
legend(leg, 'Location','southeast');
exportgraphics(gcf, fullfile('results','02_kp_sweep.png'), 'Resolution',150);
