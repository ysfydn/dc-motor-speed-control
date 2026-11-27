%% motor_params.m
% DC motor parameters (standard textbook values, from the University of
% Michigan "Control Tutorials for MATLAB & Simulink" DC Motor Speed example).
% Every other script calls this file, so it is the single place to change them.

J = 0.01;   % rotor moment of inertia      [kg*m^2]
b = 0.1;    % viscous friction coefficient [N*m*s]
K = 0.01;   % torque constant = back-EMF constant [N*m/A] = [V*s/rad]
R = 1;      % armature resistance          [Ohm]
L = 0.5;    % armature inductance          [H]
