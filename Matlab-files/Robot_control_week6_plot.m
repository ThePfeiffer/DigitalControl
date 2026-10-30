%%
clc
clear
close all;

load('Matlab-files\PI_controller.mat')
%open('Matlab-files\Robot_model_P_Control_ZOH.slx')

% Sample times for simulation
% just stable:
Ts = 0.010;


%% Plot robot movement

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
% 22    desired turnrate (rad/s)


close all;
% One step, 0.33 for 3s
% dd = load('logs\device-monitor-261021-081706.log'); % use the filename and directory of your logfile.
% dd = load('logs\device-monitor-261021-080422_w6_PI_straight.log'); % use the filename and directory of your logfile.
% dd = load('logs\device-monitor-261021-105057_PI_straight.log'); % use the filename and directory of your logfile.
% dd = load('logs\device-monitor-261021-111340.log'); % use the filename and directory of your logfile.
dd = load('logs\device-monitor-261021-113816.log'); % use the filename and directory of your logfile.
h = figure;
hold on
plot(dd(:,1), dd(:, 3))
plot(dd(:,1), dd(:,8)*r2m) % vel Left
plot(dd(:,1), dd(:,20)) % vel linear
plot(dd(:,1), dd(:,21)) % vel angular
plot(dd(:,1), dd(:, 16)) % x
plot(dd(:,1), dd(:, 17)) % y
plot(dd(:,1), dd(:, 19)) % h
plot(dd(:,1), dd(:, 22)) % h
plot(dd(:,1), dd(:, 13)/180 * pi) % h
hold off
grid on
legend('desired','velLeft (m/s)', 'vel(m/s)', 'turnrate (rad/s)', 'x (m)', 'y(m)', 'h (rad)', 'turnRef', 'gyro turn')
% legend('linvel','turnref')

xlabel('Time (sec)')
title('One Step')
xlim([dd(1, 1), dd(end, 1)])

h = figure;
plot(dd(:,16), dd(:, 17)) % x, y
grid on
xlabel('X')
ylabel('Y')
title('pose X, Y')
xlim([-1, 1.1])
ylim([-1, 1])




