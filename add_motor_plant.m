function add_motor_plant(sys)
%ADD_MOTOR_PLANT  Builds the DC motor model inside an empty Simulink subsystem.
%
%   add_motor_plant('model/Motor')
%
%   Same physical model as Stage 1, with two additions:
%     - input 2  TL: load torque [N*m] (for disturbance tests)
%     - output 2 i : armature current [A]
%
%   Inputs : 1) V  [V]      2) TL [N*m]
%   Outputs: 1) w  [rad/s]  2) i  [A]
%   Parameters (J, b, K, R, L) are read from the base workspace (motor_params.m).
%
%   Equations:
%     L*di/dt = V - R*i - K*w
%     J*dw/dt = K*i - b*w - TL

G = 'simulink/Math Operations/Gain';
S = 'simulink/Math Operations/Sum';
I = 'simulink/Continuous/Integrator';

% A new subsystem contains In1 -> Out1 by default: remove the line, rename the ports
delete_line(sys, 'In1/1', 'Out1/1');
set_param([sys '/In1'],  'Name', 'V', 'Position', [20 98 50 112]);
set_param([sys '/Out1'], 'Name', 'w', 'Position', [760 98 790 112]);
add_block('simulink/Sources/In1', [sys '/TL'], 'Position', [400 170 430 184]);   % port 2
add_block('simulink/Sinks/Out1',  [sys '/i'],  'Position', [760 20 790 34]);     % port 2

% Electrical side
add_block(S, [sys '/SumE'], 'Inputs', '+--', 'IconShape', 'rectangular', 'Position', [100 80 130 130]);
add_block(G, [sys '/invL'], 'Gain', '1/L', 'Position', [170 90 210 120]);
add_block(I, [sys '/Int_i'], 'Position', [250 90 280 120]);
add_block(G, [sys '/R_gain'], 'Gain', 'R', 'Orientation', 'left', 'Position', [230 170 270 200]);

% Current -> torque
add_block(G, [sys '/Kt'], 'Gain', 'K', 'Position', [340 90 380 120]);

% Mechanical side (with load torque TL)
add_block(S, [sys '/SumM'], 'Inputs', '+--', 'IconShape', 'rectangular', 'Position', [460 80 490 130]);
add_block(G, [sys '/invJ'], 'Gain', '1/J', 'Position', [530 90 570 120]);
add_block(I, [sys '/Int_w'], 'Position', [610 90 640 120]);
add_block(G, [sys '/b_gain'], 'Gain', 'b', 'Orientation', 'left', 'Position', [590 170 630 200]);

% Back-EMF
add_block(G, [sys '/Ke'], 'Gain', 'K', 'Orientation', 'left', 'Position', [380 250 420 280]);

c = @(a, bb) add_line(sys, a, bb, 'autorouting', 'on');
c('V/1',     'SumE/1');
c('SumE/1',  'invL/1');
c('invL/1',  'Int_i/1');
c('Int_i/1', 'R_gain/1');  c('R_gain/1', 'SumE/2');
c('Int_i/1', 'Kt/1');
c('Int_i/1', 'i/1');
c('Kt/1',    'SumM/1');
c('TL/1',    'SumM/3');
c('SumM/1',  'invJ/1');
c('invJ/1',  'Int_w/1');
c('Int_w/1', 'b_gain/1');  c('b_gain/1', 'SumM/2');
c('Int_w/1', 'Ke/1');      c('Ke/1',     'SumE/3');
c('Int_w/1', 'w/1');
end
