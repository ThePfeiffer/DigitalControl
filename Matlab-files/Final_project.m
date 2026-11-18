%%
clc
clear
close all

load('PI_controller.mat')


% wheel base
B = 0.145;

%velocity controller values
Kp_v = 0.02;  %was 0.0075
tau_v = 0.04;  % was 0.035

open('Final_Prroject.slx')