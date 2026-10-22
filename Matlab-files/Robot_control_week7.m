%%
clc
clear
close all;

load('Matlab-files\PI_controller.mat')

% Sample times for simulation
% just stable:
Ts = 0.010;

% wheel base
B = 0.145;  

%velocity controller values
Kp_v = 0.0075;
tau_v = 0.035;

% turnrate controller values
Kp_t = 0.35;
tau_t = 0.02;

% heading controller values
Kp_h = 0.35;
tau_h = 0.02;

open('Matlab-files\Robot_model_HTV_control.slx')