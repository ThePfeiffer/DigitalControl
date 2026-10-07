%%
clc
clear
close all;

load('Matlab-files\PI_controller.mat')
open('Matlab-files\Robot_model_P_Control_ZOH_2025b.slx')

% Sample times for simulation
% just stable:
Ts = 0.010;

% wheel base
B = 0.145;    
