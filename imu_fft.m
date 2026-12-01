% imu_fft.m - Doc imu_data.csv va chuyen sang mien tan so (FFT)
% Cot trong file: sample_index, elapsed_time_s, ros_timestamp_ns,
%                 receive_timestamp_ns, ax, ay, az, gx, gy, gz
clc; clear; close all;

%% ====== CAU HINH ======
filename   = 'imu_data.csv';
use_window = true;    % cua so Hann giam ro ri pho
remove_dc  = true;    % tru trung binh (bo DC, vd. trong luc cua gia toc)

%% ====== DOC FILE (bo qua dong tieu de) ======
data = dlmread(filename, ',', 1, 0);
data = data(~any(isnan(data), 2), :);

ros_ns = data(:, 3);                 % timestamp tu IMU/ROS (deu dan ~20 ms)
acc    = data(:, 5:7);               % ax ay az  (m/s^2)
gyro   = data(:, 8:10);              % gx gy gz  (rad/s)

% Tan so lay mau: dung ros_timestamp (on dinh), KHONG dung elapsed_time_s
% vi cot do la thoi diem nhan nen bi nhieu (jitter) lon.
dt = median(diff(ros_ns)) * 1e-9;
fs = 1 / dt;
N  = size(data, 1);
t  = (0:N-1)' * dt;
printf('So mau: %d | fs = %.2f Hz | Thoi gian: %.1f s\n', N, fs, t(end));

%% ====== HAM FFT MOT PHIA ======
function [f, P1] = onesided_fft(x, fs, use_window, remove_dc)
  N = size(x, 1);
  if remove_dc, x = x - mean(x, 1); end
  if use_window
    w = 0.5 - 0.5 * cos(2 * pi * (0:N-1)' / (N - 1));
  else
    w = ones(N, 1);
  end
  cg = sum(w) / N;
  X  = fft(x .* w, [], 1);
  P2 = abs(X / N) / cg;
  P1 = P2(1:floor(N/2) + 1, :);
  P1(2:end-1, :) = 2 * P1(2:end-1, :);
  f  = fs * (0:floor(N/2))' / N;
end

[f, Pa] = onesided_fft(acc,  fs, use_window, remove_dc);
[~, Pg] = onesided_fft(gyro, fs, use_window, remove_dc);

%% ====== VE DO THI ======
acc_names  = {'ax (m/s^2)', 'ay (m/s^2)', 'az (m/s^2)'};
gyro_names = {'gx (rad/s)', 'gy (rad/s)', 'gz (rad/s)'};

figure('Name', 'Mien thoi gian', 'Position', [50 50 1000 650]);
for k = 1:3
  subplot(3, 2, 2*k-1); plot(t, acc(:, k));  ylabel(acc_names{k});  grid on;
  if k == 1, title('Gia toc'); end
  subplot(3, 2, 2*k);   plot(t, gyro(:, k)); ylabel(gyro_names{k}); grid on;
  if k == 1, title('Van toc goc'); end
end
subplot(3, 2, 5); xlabel('Thoi gian (s)');
subplot(3, 2, 6); xlabel('Thoi gian (s)');

figure('Name', 'Mien tan so', 'Position', [100 50 1000 650]);
for k = 1:3
  subplot(3, 2, 2*k-1); plot(f, Pa(:, k)); ylabel(acc_names{k});  grid on;
  if k == 1, title('Pho bien do - Gia toc'); end
  subplot(3, 2, 2*k);   plot(f, Pg(:, k)); ylabel(gyro_names{k}); grid on;
  if k == 1, title('Pho bien do - Van toc goc'); end
end
subplot(3, 2, 5); xlabel('Tan so (Hz)');
subplot(3, 2, 6); xlabel('Tan so (Hz)');

%% ====== TAN SO TROI NHAT ======
printf('\nTan so troi nhat (bo qua DC):\n');
allP = [Pa, Pg];
names = [acc_names, gyro_names];
for k = 1:6
  [pk, idx] = max(allP(2:end, k));
  printf('  %-12s: %6.3f Hz (bien do %.4f)\n', names{k}, f(idx+1), pk);
end
