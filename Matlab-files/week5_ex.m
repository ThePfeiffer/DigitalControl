%% Part 1 - PWM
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
dd = load('logs\device-monitor-260930-104058_w5_normalPWM.log'); % use the filename and directory of your logfile.
h = figure;
hold off
plot(dd(:,1), dd(:,4)/10)
hold on
plot(dd(:,1), dd(:,8)/1000)
plot(dd(:,1), dd(:,14))
plot(dd(:,1), dd(:, 15))
grid on
legend('motor voltage /10', 'motor velocity (rad/s) / 1000', 'motor current Left', 'motor current right')
xlabel('Time (sec)')
title('Two Step sequence, PWM=80,000')
xlim([dd(1, 1), dd(end, 1)])
ylim([-0.2, 1.2])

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
legend('motor voltage / 10', 'motor velocity (rad/s)/ 1000', 'motor current Left', 'motor current right')
xlabel('Time (sec)')
title('Two Step sequence, PWM=1,990')
xlim([dd(1, 1), dd(end, 1)])
ylim([-0.2, 1.2])

% fourier transform
dd = load('logs\device-monitor-260930-104058_w5_normalPWM.log'); % use the filename and directory of your logfile.
cc = load('logs\device-monitor-260930-104658_w5_slowPWM.log'); % use the filename and directory of your logfile.

Ts = 0.001; % sample time 
Fs = 1/Ts; % sample frequency

L = length(dd); % number of samples

figure;
plot(Fs/L*(0:L-1), 20*log10(abs(fft(dd(:,14))))) % 
hold on
plot(Fs/L*(0:L-1), 20*log10(abs(fft(cc(:,14)))))
legend('PWM=80,000', 'PWM=1,990')
title('Frequency spectrum of Two Step sequence')
xlabel('Frequency (Hz)')
ylabel('Magnitude (dB)')



%% Part 2 - Sample time
clc
close all
clear

load('Matlab-files\PI_controller.mat')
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



%%
% implemented on Robot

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
% aa = load('logs\device-monitor-260930-114653.log'); % use the filename and directory of your logfile.
bb = load('logs\device-monitor-260930-115500_w5_Ts_1ms.log'); % use the filename and directory of your logfile.
cc = load('logs\device-monitor-260930-115550_w5_Ts_42ms.log'); % use the filename and directory of your logfile.
dd = load('logs\device-monitor-260930-115703_w5_Ts_62ms.log'); % use the filename and directory of your logfile.
ee = load('logs\device-monitor-260930-115731_w5_Ts_100ms.log'); % use the filename and directory of your logfile.
ff = load('logs\device-monitor-260930-120105_w5_Ts_500ms.log'); % use the filename and directory of your logfile.

plots = {bb, cc, dd, ee, ff};
labels = {'1 ms', '42 ms', '62 ms', '100 ms', '500 ms'};

for i = 1:length(plots)

    data = plots{i};

    figure;
    hold on

    plot(data(:,1), data(:,3));
    plot(data(:,1), data(:,4)/10);
    plot(data(:,1), data(:,8)*r2m);

    grid on
    legend('Desired', 'motor voltage / 10', 'motor velocity (m/s)')
    xlabel('Time (sec)')
    title(sprintf('Two Step Sequency Ts=%s', labels{i}))

    xlim([data(1,1), data(end,1)])

    hold off

end

%%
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

%%
length(bb(:, 1))
bb(end, 1)
length(bb(:, 1))/bb(end, 1)