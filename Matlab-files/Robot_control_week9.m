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
% Kp_v = 0.0075;
% tau_v = 0.035;
Kp_v = 0.033;
tau_v = 0.028;

%turnrate controller values
Kp_t = 0.35;
tau_t = 0.02;

% acc limit
Kp_av = 25;
lim_av = 5;
Kp_at = 4;
lim_at = 1.4;

% heading controller values (random - they are calculated later)
Kp_h = 3.7;
alpha = 0.7;
td = 0.2;
CD_Head = minreal(tf([td, 1],[alpha*td, 1])); % transfer function for D-term of heading controller

%% estimate turn model transfer function
%
model = 'Robot_model_Heading_control';
load_system(model);
open_system(model);
%%
UseZOH = false;
useI = false;
UseHeading = true;
headRef =0;
velRef = 0.5;
step_time = 0.1;
stop_time = 1;
turnRef = 0.5;

% define points in model
ios(1) = linio(strcat(model,'/Heading controller'),1,'openinput');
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
% h = figure(220);
% hold off
% bode(Gheading, w)
% grid on
%% Make P-Lead Heading controller
tr = 0.1; % rise time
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

UseZOH = true;
useI = false;

Ts < alpha*td

%%
% tr = 0.2;
% gamma_M = 90;
% tau = tr/2.2;
% N_i = 1;
% 
% wc = 1/tau;
% 
% [mag, phase] = bode(Gheading, wc);
% phase = phase(:);
% 
% syms a
% a = double(solve(-pi + deg2rad(gamma_M) == deg2rad(phase) - atan(1/N_i) + asin((1-a)/(1+a)), a));
% alpha = a
% 
% ti = N_i/wc
% td = 1/(wc*sqrt(alpha))
% 
% CI_Head = (tf([ti,1],[ti,0]));
% CD_Head = (tf([td, 1],[alpha*td, 1]));
% 
% % Evaluate the open-loop transfer function at s = j*wc
% L_jwc = evalfr(CI_Head * CD_Head * Gheading, 1j * wc);
% 
% % Compute the proportional gain K_P
% Kp_h = 1 / abs(L_jwc)
% 
% UseZOH = true;
% useI = true;
%% Acc limit

Kp_av = 4;
Kp_at = 1;
%%
alpha = 0.2
Kp_h = 2.8
td = 0.41

alpha = 0.2
Kp_h = 2.8
td = 0.41
%%

td = 0.005
alp = 1/(wc*td)^2

%% Plot robot movement

B = 0.145;  

% 1 time (sec)
% 2 state
% 3   Desired value
% 4-5 motor voltage (left,right) (V)
% 6-7 Encoder count (left, right)
% 8-9 motor vel (left, right) (rad/s)
% 10  Battery voltage (V)
% 11-13 Gyro (x,y,z)(x, tilt, turnrate) (deg/s)
% 14-15 Motor current (left, right) (A)
% 16-19 Pose (X,Y,Z,H) (m,m,m,rad)
% 20-21 Pose velocity (linear, turnrate) (m/s, rad/s)
% 22  Desired turnrate (rad/s)
% 23  Desired heading (rad)
% 24-25 Controller Kp_v, TauI_v
% 26-27 Controller Kp_t, TauI_t
% 28-30 Controller Kp_h, alpha, TauI_h
% 31-32 Controller Kp_av, lim_av
% 33-34 Controller Kp_at, lim_at
% 35-36  velRef,turnRef after Acceleration limit (m/s), (rad/s)
% 37-38  Acceleration velocity, turnrate (m/s)


% close all;
% Square
% dd = load('logs\device-monitor-261106-120711.log'); % use the filename and directory of your logfile.
% dd = load('logs\device-monitor-261105-164026.log'); % use the filename and directory of your logfile.
% dd = load('logs\device-monitor-261111-105951.log'); % use the filename and directory of your logfile. % best heading controller
% dd = load('logs\device-monitor-261111-120025.log');
% dd = load('logs\device-monitor-261118-115631.log'); % velocity controller

% filename = '261122-121309.log' % Good run on the track 
% filename = '261125-092330.log'
filename = '261202-103513.log'
dd = load(strcat('logs\device-monitor-',filename));

t = dd(:,1);
gyroTurnrate = dd(:,21);
Fs = 1/median(diff(t));
windowTime = 0.10;                    % seconds
windowSamples = round(Fs*windowTime);
% Remove short spikes, then apply moving average
gyroDespiked = movmedian(gyroTurnrate, windowSamples, 'omitnan');
gyroSmooth = movmean(gyroDespiked, windowSamples, 'omitnan');

Kp_v = dd(end, 24);Tau_v = dd(end, 25);Kp_t = dd(end, 26);
Tau_t = dd(end, 27);Kp_h = dd(end, 28);alpha_h = dd(end, 29);
Tau_h = dd(end, 30);Kp_av = dd(end, 31);lim_av = dd(end, 32);
Kp_at = dd(end, 33);lim_at = dd(end, 34);

h = figure;
hold on
plot(dd(:,1), dd(:, 3), 'LineWidth', 1.5) % vel ref
plot(dd(:,1), dd(:, 23), 'LineWidth', 1.5) % heading ref
plot(dd(:,1), dd(:,20), 'LineWidth', 1.5) % vel linear
plot(dd(:,1), dd(:,21), 'LineWidth', 1.5) % turnrate
plot(dd(:,1), (dd(:,9)-dd(:,8))*r2m/B, 'LineWidth', 1.5) %turnrate odometry
plot(t, gyroSmooth, 'b', 'LineWidth', 1.5);
plot(dd(:,1), dd(:, 19), 'LineWidth', 1.5) % heading
plot(dd(:,1), dd(:, 22),'LineWidth', 1.5) % turnrate ref
plot(dd(:,1), dd(:, 35),'LineWidth', 1.5) % vel ref after acclim
plot(dd(:,1), dd(:, 36)*2/B,'LineWidth', 1.5) % turn ref after acclim
plot(dd(:,1), dd(:, 37)/10,'LineWidth', 1.5) % accVel
plot(dd(:,1), dd(:, 38)/10,'LineWidth', 1.5) % accTurn


hold off
grid on
legend('velRef (m/s)', 'headingRef (rad)', 'vel(m/s)', 'turnrate gyro(rad/s)', 'turnrate odometry(rad/s)','turnrate gyro smooth', 'heading (rad)', 'turn ref (rad/s)', 'velRef accLim', 'turnRef acclim', 'accVel / 10', 'accTurn/ 10')  

xlabel('Time (sec)')
title(strcat(filename,sprintf('\nHeading controller: K_p = %.4f, \\alpha_h = %.4f, \\tau_{d,h} = %.4f s, Kp_a = %.2f, lim_a = %.2f, battery = %.2f', Kp_h, alpha_h, Tau_h, Kp_at, lim_at,dd(1,10))));
% title(sprintf('Turnrate controller: K_p = %.3f, \\tau_{i,t} = %.3f s, Kp_a = %.2f, lim_a = %.2f, battery = %.2f', Kp_t, Tau_t, Kp_at, lim_at,dd(1,10)));
% title(sprintf('Velocity controller: K_p = %.4f, \\tau_{i,v} = %.4f s, Kp_v = %.2f, lim_v = %.2f, battery = %.2f', Kp_v, Tau_v, Kp_av, lim_av,dd(1,10)));
xlim([dd(1, 1), dd(end, 1)])
% 
h = figure;
plot(dd(:,16), dd(:, 17)) % x, y
grid on
xlabel('X')
ylabel('Y')
title('pose X, Y')
% xlim([-0.6, 0.8])
% ylim([-0.2, 1.4])
%%
filename = '261202-103513.log'
dd = load(strcat('logs\device-monitor-',filename));

t = dd(:,1);
gyroTurnrate = dd(:,21);
Fs = 1/median(diff(t));
% windowTime = 0.10;                    % seconds
% windowSamples = round(Fs*windowTime);
% Remove short spikes, then apply moving average
% gyroDespiked = movmedian(gyroTurnrate, windowSamples, 'omitnan');
% gyroSmooth = movmean(gyroDespiked, windowSamples, 'omitnan');

Kp_v = dd(end, 24);Tau_v = dd(end, 25);Kp_t = dd(end, 26);
Tau_t = dd(end, 27);Kp_h = dd(end, 28);alpha_h = dd(end, 29);
Tau_h = dd(end, 30);Kp_av = dd(end, 31);lim_av = dd(end, 32);
Kp_at = dd(end, 33);lim_at = dd(end, 34);

h = figure;
hold on
plot(dd(:,1), dd(:, 3), 'LineWidth', 1.5, 'Color',[1, 0.5, 0]) % vel ref
plot(dd(:,1), dd(:, 23), 'LineWidth', 1.5) % heading ref
plot(dd(:,1), dd(:, 22),'LineWidth', 1.5) % turnrate ref
plot(dd(:,1), dd(:, 35),'LineWidth', 1.5) % vel ref after acclim
plot(dd(:,1), dd(:, 36)*2/B,'LineWidth', 1.5) % turn ref after acclim
plot(dd(:,1), dd(:,20), 'LineWidth', 1.5) % vel linear
plot(dd(:,1), dd(:,21), 'LineWidth', 1.5) % turnrate gyro
% plot(dd(:,1), (dd(:,9)-dd(:,8))*r2m/B, 'LineWidth', 1.5) %turnrate odometry
% plot(t, gyroSmooth, 'b', 'LineWidth', 1.5);
plot(dd(:,1), dd(:, 19), 'LineWidth', 1.5) % heading
plot(dd(:,1), dd(:, 37)/10,'LineWidth', 1.5, 'color', 'red') % accVel
plot(dd(:,1), dd(:, 38)/10,'LineWidth', 1.5, 'color', 'green') % accTurn


hold off
grid on
legend('Vel Ref (m/s)', 'Heading Ref (rad)', 'Turnrate Ref (rad/s)', 'Vel Ref Acc limited (m/s)', 'Turnrate Acc limited (rad/s)','Vel (m/s)', 'Turnrate gyro (rad/s)', 'Heading (rad)',  'Linear acc (m/s^2) / 10 ', 'Angular acc (rad/s^2) / 10',Location='Northwest')  

xlabel('Time (sec)')
% title(strcat(filename,sprintf('\nHeading controller: K_p = %.4f, \\alpha_h = %.4f, \\tau_{d,h} = %.4f s, Kp_a = %.2f, lim_a = %.2f, battery = %.2f', Kp_h, alpha_h, Tau_h, Kp_at, lim_at,dd(1,10))));
% title(sprintf('Turnrate controller: K_p = %.3f, \\tau_{i,t} = %.3f s, Kp_a = %.2f, lim_a = %.2f, battery = %.2f', Kp_t, Tau_t, Kp_at, lim_at,dd(1,10)));
% title(sprintf('Velocity controller: K_p = %.4f, \\tau_{i,v} = %.4f s, Kp_v = %.2f, lim_v = %.2f, battery = %.2f', Kp_v, Tau_v, Kp_av, lim_av,dd(1,10)));
title('Final run on the track')
xlim([dd(1, 1), dd(end, 1)])
% 

h = figure;
plot(dd(:,16), dd(:, 17)) % x, y
grid on
xlabel('X')
ylabel('Y')
title('Robot path during the final run on the track')
% xlim([-0.6, 0.8])
% ylim([-0.2, 1.4])
%% Velocity controller values

Kp_v = 0.02;
tau_v = 0.04;

Kp_av = 25;
lim_av = 5;

UseHeading = true;
UseZOH = true;
headRef =0;
velRef = 0.5;
step_time = 0.3;
stop_time = 1.5;

%% Heading controller values
UseHeading = true;
UseZOH = true;
headRef = -pi/2;
velRef = 0.5;
step_time = 0.3;
stop_time = 1.5;

% Kp_h = 7.5;
Kp_h = 10;
% Tau_h = 0.08;
Tau_h = 0.06;
alpha_h = Ts/Tau_h + 0.01

alpha_h*Tau_h
Ts < alpha_h*Tau_h

CD_Head = minreal(tf([Tau_h, 1],[alpha_h*Tau_h, 1])); % transfer function for D-term of heading controller

Kp_at = 25;
lim_at = 2;

%% Turnrate controller values
UseZOH = true;
UseHeading = false;
TurnRadius = 0.5;
turnRef = 2;
velRef = turnRef*TurnRadius;
step_time = 0.25;
stop_time = 1.5;

Kp_at = 25;
lim_at = 2;

Kp_t = 0.7;
tau_t = 0.035;


%%
0.81/1.1 + 0.155/0.6 + 0.5+ 0.73*2*pi/(0.9/0.49) + 0.5+1.3/1