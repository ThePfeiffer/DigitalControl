clear;
clc;
close all;

%% Motor modeling. Plots 
% 1 time (sec)
% 2 state
% 3   Desired value
% 4-5 motor voltage (left,right) (V)
% 6-7 Encoder count (left, right)
% 8-9 motor vel (left, right) (rad/s)
% 10  Battery voltage (V)
% 11-13 Gyro (x,y,z)(x, tilt, turnrate) (deg/s)
% 14-15 Motor current (left, right) (A)

close all;
% two step
dd = load('Basebot_6 project\DigitalControl\logs\device-monitor-260909-100511_StepTwo.log'); % use the filename and directory of your logfile.
h = figure;
hold off
plot(dd(:,1), dd(:,4))
hold on
plot(dd(:,1), dd(:,8)/100)
plot(dd(:,1), dd(:,14))
grid on
legend('motor voltage (V)', 'motor velocity (rad/s) / 100', 'motor current (A)', Location='northwest')
xlabel('Time (sec)')
title('Left motor, TwoStep')
xlim([dd(1, 1), dd(end, 1)])
ylim([-1, 7])
% saveas(gcf, 'test_run.png')


dd = load('Basebot_6 project\DigitalControl\logs\device-monitor-260909-100511_StepTwo.log'); % use the filename and directory of your logfile.
h = figure;
hold off
plot(dd(:,1), dd(:,5))
hold on
plot(dd(:,1), dd(:,9)/100)
plot(dd(:,1), dd(:,15))
grid on
legend('motor voltage (V)', 'motor velocity (rad/s) / 100', 'motor current (A)', Location='northwest')
xlabel('Time (sec)')
title('Right motor, TwoStep')
xlim([dd(1, 1), dd(end, 1)])
ylim([-1, 7])

% Spike
dd = load('Basebot_6 project\DigitalControl\logs\device-monitor-260909-100551_Spike.log'); % use the filename and directory of your logfile.

h = figure;
hold off
plot(dd(:,1), dd(:,4))
hold on
plot(dd(:,1), dd(:,8)/100)
plot(dd(:,1), dd(:,14))
plot(dd(:,1), [0; diff(dd(:, 6))])
grid on
legend('motor voltage (V)', 'motor velocity (rad/s) / 100', 'motor current (A)', 'change in encoder count')
xlabel('Time (sec)')
title('Left motor, Spike')
% xlim([0.015, 0.05])
xlim([dd(1, 1), dd(end, 1)])
ylim([-2, 7])

h = figure;
hold off
plot(dd(:,1), dd(:,4))
hold on
plot(dd(:,1), dd(:,8)/100)
plot(dd(:,1), dd(:,14))
plot(dd(:,1), [0; diff(dd(:, 6))])
grid on
legend('motor voltage (V)', 'motor velocity (rad/s) / 100', 'motor current (A)', 'change in encoder count')
xlabel('Time (sec)')
title('Left motor, First Spike')
xlim([0.015, 0.05])
% xlim([dd(1, 1), dd(end, 1)])
ylim([-2, 7])

dd = load('Basebot_6 project\DigitalControl\logs\device-monitor-260909-100551_Spike.log'); % use the filename and directory of your logfile.
h = figure;
hold off
plot(dd(:,1), dd(:,5))
hold on
plot(dd(:,1), dd(:,9)/100)
plot(dd(:,1), dd(:,15))
plot(dd(:,1), [0; diff(dd(:, 7))])
grid on
legend('motor voltage', 'motor velocity / 100', 'motor current', 'change in encoder count')
xlabel('Time (sec)')
title('Right motor, Spike')
xlim([dd(1, 1), dd(end, 1)])
ylim([-2, 7])

%% Calculate motor values (from left motor)
% from spike:
Iss = 1.3;
It = Iss*0.632;
tau = 0.02111 - 0.0204;

R = 6/Iss
L = tau * R

% from two step:
dd = load('Basebot_6 project\DigitalControl\logs\device-monitor-260909-100511_StepTwo.log'); % use the filename and directory of your logfile.

dV = 3;
dIss = mean(dd((3376:3501), 14)) - mean(dd((2251:2476), 14));
dVr_ss = R * dIss;

dV_bemf = dV - dVr_ss;

dWss = mean(dd((3376:3501), 8)) - mean(dd((2251:2476), 8));

Kb = dV_bemf/dWss
Kt = Kb

dTss = dIss * Kt;
D = dTss/dWss
%% Get J from transfer function
syms('J');

s1 = (-(D*L + J*R) - sqrt(D^2*L^2 - 2*D*J*L*R + J^2*R^2-4*J*Kb*Kt*L))/(2*J*L);
s2 = (-(D*L + J*R) + sqrt(D^2*L^2 - 2*D*J*L*R + J^2*R^2-4*J*Kb*Kt*L))/(2*J*L);

dWss*0.632/100 + mean(dd((2251:2476), 8))/100

tau1 = 1.0317-1.002;
w1 = 1/tau1;

J1 = double(vpa(solve(s1 == -w1, J)));
J2 = double(vpa(solve(s2 == -w1, J)));
J = J2(2)


%% Robot Transfer function Velocity controller

open("motor_model_PI_Control.slx")

% robot mass
Robot_mass = 0.911; % kg Saga
wheel_r = 0.03; % m
gear = 9.68;
r2m = wheel_r/gear; % (radian/s to meter/s)

Jr = Robot_mass/2 * (wheel_r/gear)^2

mesDelay = 0.01; % 10 ms delay

s = tf('s');
Gs = Kt/(J*L*s^2 + (D*L+J*R)*s + D*R + Kt*Kb) % transfer function of robot (no delay)
[num, den] = pade(mesDelay, 2)
Gd = tf(num, den); % transfer function for the delay

G = Gs*Gd % transfer function of system

figure()
bode(G)
grid on
title('Bode plot of motor voltage to motor velocity, Left')

%% PI Velocity controller design

[mag, phase, wout] = bode(G);

mag = squeeze(mag);                % linear magnitude
wout = squeeze(wout);  
phase = squeeze(phase);

magdB = 20*log10(mag);

Ni = 3;
phi_i = rad2deg(-atan(1/Ni))
phi_margin = 60;

phi_c = -180+phi_margin-phi_i

% get frequency at margin
w_c = interp1(phase, wout, phi_c)

% magnitude at w_c in dB
mag_c = interp1(wout, magdB, w_c)

Kp = 10^(-mag_c/20)

ti = Ni/w_c

C = Kp * (1/(ti*s) + 1); % Pi controller

LS = C*G; % full system
[GM, PM, Wcg, Wcp] = margin(LS); % get margins

fprintf('Phase Margin = %.2f deg\n', PM); % phase margin
fprintf('Gain Crossover Frequency = %.2f rad/s\n', Wcp); % gain


%% Sampling time
open('Matlab-files\motor_model_P_Control_ZOH.slx')
%%
% Sample times for simulation
% just stable:
% Ts = 0.063;

% good enough
% Ts = 0.042;

% normal
% Ts = 0.001;

% chosen
Ts = 0.010;
%% Sample time Implemented on robot
% plot code written mainly by AI
bb = load('logs\device-monitor-260930-115500_w5_Ts_1ms.log'); % use the filename and directory of your logfile.
bc = load('logs\device-monitor-261204-091944.log')
cc = load('logs\device-monitor-260930-115550_w5_Ts_42ms.log'); % use the filename and directory of your logfile.
dd = load('logs\device-monitor-260930-115703_w5_Ts_62ms.log'); % use the filename and directory of your logfile.
ee = load('logs\device-monitor-260930-115731_w5_Ts_100ms.log'); % use the filename and directory of your logfile.
ff = load('logs\device-monitor-260930-120105_w5_Ts_500ms.log'); % use the filename and directory of your logfile.
plots = {bb,bc, cc, dd, ee};
labels = {'1 ms', '10ms','42 ms', '62 ms', '100 ms'};

% Match the response colors in the reference figure:
% orange, yellow, purple, green
colors = [
    0.8500 0.3250 0.0980
    0.1000 0.1500 0.8000
    0.9290 0.6940 0.1250
    0.4940 0.1840 0.5560
    0.4660 0.6740 0.1880
    ];

figure;
hold on;

h = gobjects(2 * numel(plots), 1);
legendText = cell(2 * numel(plots), 1);

for i = 1:numel(plots)
    data = plots{i};
    color = colors(i,:);

    % Dashed step reference and solid measured velocity, same color
    h(2*i-1) = plot(data(:,1), data(:,3), '--', ...
        'Color', color, 'LineWidth', 1.5);
    h(2*i) = plot(data(:,1), data(:,8) * r2m, '-', ...
        'Color', color, 'LineWidth', 1.3);

    legendText{2*i-1} = ['Step - ' labels{i}];
    legendText{2*i} = ['Velocity - ' labels{i}];
end

grid on;
xlabel('Time (seconds)');
ylabel('Motor velocity (m/s)');
title('Motor velocity response for different sampling times');
legend(h, legendText, 'Location', 'best');
xlim([0, max(cellfun(@(data) data(end,1), plots))]);
hold off;

%% Heading controller creation

% Sample times for simulation
% just stable:
Ts = 0.010;

% wheel base
B = 0.145;  

%Controller values for linearization
%velocity controller values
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

model = 'Robot_model_Heading_control';
load_system(model);
open_system(model);
%% Linearize and get transfer function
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

[num,den] = ss2tf(sys.A, sys.B, sys.C, sys.D);
Gheading = minreal(tf(num, den));

w = logspace(0,2,1000);
h = figure(220);
hold off
bode(Gheading, w)
grid on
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

Ts < alpha*td

%% Final controller values for simulations:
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
step_time = 0.35;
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
tau_t = 0.029;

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
%% Plots for final run on track
filename = '261202-103513.log'
dd = load(strcat('logs\device-monitor-',filename));

B = 0.145;  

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
plot(dd(:,1), dd(:,21), 'LineWidth', 1) % turnrate gyro
plot(dd(:,1), (dd(:,9)-dd(:,8))*r2m/B, 'LineWidth', 0.75, 'color', [0.5, 0.7, 0.5]) %turnrate odometry
plot(dd(:,1), dd(:, 19), 'LineWidth', 1.5, 'color', [0.5, 0.5, 1]) % heading
plot(dd(:,1), dd(:, 37)/10,'LineWidth', 1.5, 'color', 'red') % accVel
plot(dd(:,1), dd(:, 38)/10,'LineWidth', 1.5, 'color', 'green') % accTurn


hold off
grid on
legend('Vel Ref (m/s)', 'Heading Ref (rad)', 'Turnrate Ref (rad/s)', 'Vel Ref Acc limited (m/s)', 'Turnrate Acc limited (rad/s)','Vel (m/s)', 'Turnrate IMU (rad/s)', 'Turnrate Odometry (rad/s)','Heading (rad)',  'Linear acc (m/s^2) / 10 ', 'Angular acc (rad/s^2) / 10',Location='Northwest')  

xlabel('Time (sec)')
title('Final run on the track')
xlim([dd(1, 1), dd(end, 1)])
ylim([-5, 5])

h = figure;
plot(dd(:,16), dd(:, 17)) % x, y
grid on
xlabel('X')
ylabel('Y')
title('Robot path during the final run on the track')


