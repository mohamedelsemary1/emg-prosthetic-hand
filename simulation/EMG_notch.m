
Fs = 2000;

% 50 Hz digital notch filter
f0 = 50;
Q = 15;
w0 = 2*pi*f0/Fs;
alpha = sin(w0)/(2*Q);

bNotch = [1, -2*cos(w0), 1] / (1+alpha);
aNotch = [1+alpha, -2*cos(w0), 1-alpha] / (1+alpha);

% 5 Hz envelope smoothing filter
fcEnv = 5;
p = exp(-2*pi*fcEnv/Fs);

bEnv = 1-p;
aEnv = [1, -p];
