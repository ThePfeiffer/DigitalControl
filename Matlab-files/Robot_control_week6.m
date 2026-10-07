%%
clc
clear
close all;

load('Matlab-files\PI_controller.mat')
open('Matlab-files\Robot_model_P_Control_ZOH.slx')

% Sample times for simulation
% just stable:
Ts = 0.010;
