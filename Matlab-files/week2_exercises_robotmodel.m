clear;
clc;
close all;
%%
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

%%
% Calculate motor values (from left motor)

% from spike:
Iss = 1.3;
It = Iss*0.632;
tau = 0.02111 - 0.0204;

R = 6/Iss
L = tau * R

% from two step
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
%%
syms('J');

s1 = (-(D*L + J*R) - sqrt(D^2*L^2 - 2*D*J*L*R + J^2*R^2-4*J*Kb*Kt*L))/(2*J*L);
s2 = (-(D*L + J*R) + sqrt(D^2*L^2 - 2*D*J*L*R + J^2*R^2-4*J*Kb*Kt*L))/(2*J*L);

dWss*0.632/100 + mean(dd((2251:2476), 8))/100

tau1 = 1.0317-1.002;
w1 = 1/tau1;

J1 = double(vpa(solve(s1 == -w1, J)));
J2 = double(vpa(solve(s2 == -w1, J)));
J = J2(2)
%%





%% Exercise 2 - Transfer function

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
%%
figure()
bode(G)
grid on
title('Bode plot of motor voltage to motor velocity, Left')

%% PI frequency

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

%%
% Hand tune to reduce overshoot
% J = J
% calculated values:
% ti = 0.0468
% Kp = 0.0203



Kp = 0.0203
ti = 0.0468

%%
C = Kp * (1/(ti*s) + 1); % Pi controller

L = C*G; % full system
[GM, PM, Wcg, Wcp] = margin(L); % get margins

fprintf('Phase Margin = %.2f deg\n', PM); % phase margin
fprintf('Gain Crossover Frequency = %.2f rad/s\n', Wcp); % gain


%%

T = feedback(L,1)
info = stepinfo(T)

%%


1/tau

1/tau1