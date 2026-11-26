
% SYNTHETIC SURFACE EMG - FOREARM MUSCLE
% No additional signal-processing toolbox required

clearvars;
rng(7);

fs = 4000;             % Sampling frequency (Hz)
duration = 4;          % Simulation duration (seconds)
t = (0:1/fs:duration)';
N = length(t);

% 1. Create band-limited random muscle activity
noise = randn(N,1);
F = fft(noise);
f = (0:N-1)' * fs/N;

% Keep frequencies between 20 and 450 Hz
mask = (f >= 20 & f <= 450) | ...
       (f >= fs-450 & f <= fs-20);

muscle = real(ifft(F .* mask));
muscle = muscle / std(muscle);

% 2. Simulate periods of contraction and relaxation
burst = @(startT,endT,rise) ...
    0.5 * (tanh((t-startT)/rise) - ...
           tanh((t-endT)/rise));

activation = 0.07 ...
    + 0.90 * burst(0.5,1.5,0.04) ...
    + 0.55 * burst(2.1,3.1,0.05);

% Differential EMG voltage (approximately 0.35 mV
% RMS during the stronger contraction)
emg = 0.00035 * activation .* muscle;

% 3. Add disturbances
% Common-mode power-line interference at 50 Hz
mains = 0.020 * sin(2*pi*50*t);

% Low-frequency movement artifact
movement = 0.002 * sin(2*pi*1.2*t) .* ...
    (burst(0.4,1.6,0.05) + burst(2,3.2,0.05));

% 4. Generate voltages for two skin electrodes
v1 = mains + 0.5*emg + 0.5*movement + 0.0002;
v2 = mains - 0.5*emg - 0.5*movement - 0.0002;

% 5. Export for Simulink
EMG_Electrode1 = timeseries(v1,t);
EMG_Electrode2 = timeseries(v2,t);

% 6. Plot differential electrode signal
figure;
plot(t,1000*(v1-v2));
xlabel('Time (s)');
ylabel('Differential voltage (mV)');
title('Synthetic Surface EMG - Before Amplification');
grid on;
