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
dd = load('logs\device-monitor-260930-104058_w5_normal.log'); % use the filename and directory of your logfile.
h = figure;
hold off
plot(dd(:,1), dd(:,4)/10)
hold on
plot(dd(:,1), dd(:,8)/1000)
plot(dd(:,1), dd(:,14))
plot(dd(:,1), dd(:, 15))
grid on
legend('motor voltage /10', 'motor velocity / 1000', 'motor current Left', 'motor current right')
xlabel('Time (sec)')
title('Left motor, TwoStep')
xlim([dd(1, 1), dd(end, 1)])
ylim([-0.2, 1.2])

%%

% two step
dd = load('logs\device-monitor-260930-104658_w5_slowPWM.log'); % use the filename and directory of your logfile.
h = figure;
hold off
plot(dd(:,1), dd(:,4)/10)
hold on
plot(dd(:,1), dd(:,8)/1000)
plot(dd(:,1), dd(:,14))
plot(dd(:,1), dd(:, 15))
grid on
legend('motor voltage /10', 'motor velocity / 1000', 'motor current Left', 'motor current right')
xlabel('Time (sec)')
title('Left motor, TwoStep')
xlim([dd(1, 1), dd(end, 1)])
ylim([-0.2, 1.2])


%%

dd = load('logs\device-monitor-260930-104058_w5_normal.log'); % use the filename and directory of your logfile.
cc = load('logs\device-monitor-260930-104658.log'); % use the filename and directory of your logfile.

T = 0.001;
Fs = 1/T;

L = length(dd);

figure;
plot(Fs/L*(0:L-1), abs(fft(dd(:,14))))
hold on
plot(Fs/L*(0:L-1), abs(fft(cc(:,14))))
legend('original', 'slow PWM')

%%
clc
close all
clear

%%
load('Matlab-files\PI_controller.mat')
open('Matlab-files\motor_model_P_Control_ZOH.slx')
%%
% just stable:
Ts = 0.063;

% good enough
Ts = 0.042;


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

% two step
dd = load('logs\device-monitor-260930-114653.log'); % use the filename and directory of your logfile.
dd = load('logs\device-monitor-260930-115328.log'); % use the filename and directory of your logfile.
dd = load('logs\device-monitor-260930-115550_w5_42000.log'); % use the filename and directory of your logfile.
dd = load('logs\device-monitor-260930-115703_w5_62.log'); % use the filename and directory of your logfile.
dd = load('logs\device-monitor-260930-115731.log'); % use the filename and directory of your logfile.
dd = load('logs\device-monitor-260930-120105.log'); % use the filename and directory of your logfile.
h = figure;
hold off
plot(dd(:,1), dd(:,3))
hold on
plot(dd(:,1), dd(:,4)/10)
plot(dd(:,1), dd(:,8)*r2m)
% plot(dd(:,1), dd(:,14))
% plot(dd(:,1), dd(:, 15))
grid on
legend('desired','motor voltage /10', 'motor velocity (m/s)')%, 'motor current Left', 'motor current right')
xlabel('Time (sec)')
title('Left motor, TwoStep')
xlim([dd(1, 1), dd(end, 1)])
% ylim([-0.2, 1.2])
