%% ================================
% EMG vs OpenSim Moco comparison
% =================================

clear; clc;

%% -------------------------------
% USER INPUT
% --------------------------------
emg_file = 'EMG.ASC';        % EMG raw (time, emg)

fs_emg = 2000;      % Sampling frequency EMG (Hz)
low_cut = 20;       % Bandpass low cutoff
high_cut = 450;     % Bandpass high cutoff
env_cut = 4;        % Envelope low-pass cutoff

%% -------------------------------
% LOAD DATA
% --------------------------------
emg_data = readmatrix(emg_file);

emg_raw = emg_data(25:end,2);
N=length(emg_raw);
B = N / fs_emg;  % Calculate total duration of the EMG signal
t_emg = linspace(0,B, length(emg_raw));

%% -------------------------------
% 1. BANDPASS FILTER
% --------------------------------
[b,a] = butter(4, [low_cut high_cut]/(fs_emg/2), 'bandpass');
emg_filt = filtfilt(b,a, emg_raw);

%% -------------------------------
% 2. RECTIFICATION
% --------------------------------
emg_rect = abs(emg_filt);

%% -------------------------------
% 3. LINEAR ENVELOPE
% --------------------------------
[b_env,a_env] = butter(4, env_cut/(fs_emg/2), 'low');
emg_env = filtfilt(b_env,a_env, emg_rect);

%% -------------------------------
% 4. NORMALIZATION
% --------------------------------
emg_norm = emg_env / max(emg_env);   % Peak normalization

figure(1)
plot(t_emg,emg_norm)

%% 
load("Muscle_driven_control.mat")
t= table2array(T(:,1));
VM = table2array(T(:,30));

figure(2)
plot(t_emg,emg_norm)
hold on
plot(t,VM)
hold off