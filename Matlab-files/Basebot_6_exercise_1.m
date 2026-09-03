
% Basebot log for Saga
% Sample time 10000 us, Gear 9.60, Wheels 0.03 m, PPR 48
% maximum log samples 3571 each sized 112 bytes
% 1 time (sec)
% 2 state
% 3   Desired value
% 4-5 motor voltage (left,right) (V)
% 6-7 Encoder count (left, right)
% 8-9 motor vel (left, right) (rad/s)
% 10  Battery voltage (V)
% 11-13 Gyro (x,y,z)(x, tilt, turnrate) (deg/s)

dd = load('Basebot_6 project\DigitalControl\logs\device-monitor-260902-112614.log'); % use the filename and directory of your logfile.

h = figure(1000);
hold off
plot(dd(:,1), dd(:,8))
hold on
plot(dd(:,1), dd(:,9))
plot(dd(:,1), dd(:,12))
plot(dd(:,1), dd(:,13))  % column with (most) vertical gyro data
grid on
legend('Velocity left (rad/s)', 'Velocity right (rad/s)', 'Tilt (deg/s)','Turnrate (deg/s)')
xlabel('Time (sec)')

saveas(gcf, 'test_run.png')