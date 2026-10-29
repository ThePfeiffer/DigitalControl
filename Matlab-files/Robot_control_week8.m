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

% heading controller values
Kp_h = 0.35;

%% estimate turn model transfer function
%
model = 'Robot_model_Heading_control';
load_system(model);
open_system(model);
%
UseZOH = false;
% define points in model
ios(1) = linio(strcat(model,'/Uh'),1,'openinput');
ios(2) = linio(strcat(model, '/Robot model'),3,'openoutput');
% attach to model
setlinio(model,ios);
% Use the snapshot time(s) 0 seconds
op = [1.0];
% Linearize the model
sys = linearize(model,ios,op);
%% get transfer function
[num,den] = ss2tf(sys.A, sys.B, sys.C, sys.D);
Gheading = minreal(tf(num, den));
w = logspace(0,2,1000);
h = figure(220);
hold off
bode(Gheading, w)
grid on
%% Make P-Lead Heading controller
tr = 0.09; % rise time
gamma_M = 90; % phase margin
tau = tr/2.2; % time constant
wc = 1/tau; % cross-over frequency

[mag, phase] = bode(Gheading, wc);
phase = phase(:);

syms a % get alpha for Lead term
a = double(solve(-pi + deg2rad(gamma_M) == deg2rad(phase) + asin((1-a)/(1+a)), a));
alpha = a

td = 1/(wc*sqrt(alpha)) % get Lead-time constant from Alpha

CD_Head = minreal(tf([td, 1],[alpha*td, 1])); % transfer function for D-term of heading controller

% Evaluate the open-loop transfer function at s = j*wc
L_jwc = evalfr(CD_Head * Gheading, 1j * wc);

% Compute the proportional gain K_P
Kp_h = 1 / abs(L_jwc)