%% run_all.m
% Runs every stage of the project in order and regenerates all models,
% figures and tables in models/ and results/.
%
% Requirements: MATLAB + Simulink + Control System Toolbox (tested on R2024b).

step1_open_loop;   pause(1);
step2_p_pi_pid;    pause(1);
step3_saturation_aw;
fprintf('All stages finished. See the results/ folder.\n');
