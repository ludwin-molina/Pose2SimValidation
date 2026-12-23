function compare_emg(mode)
% Align recorded EMG with the video trial and compare it with Moco excitations.

if nargin < 1
    mode = 'compare';
end

paths = study_paths();
if ~isfolder(paths.results)
    mkdir(paths.results);
end

alignment = alignOnly(paths);
if strcmpi(mode, 'align')
    writeEnvelopeFigure(paths, alignment);
    return
end

controlsFile = fullfile(paths.work, 'opensim', 'muscle_controls.csv');
assert(isfile(controlsFile), 'Missing muscle controls: %s', controlsFile);

[raw, ~, fs, firstSample] = readMegawin(paths.emgFile);
env = envelopes(raw, fs);
emgTime = firstSample + (0:size(env, 1)-1)' / fs;
controls = readtable(controlsFile);
[controlTime, uniqueIdx] = unique(controls.time, 'stable');
controls = controls(uniqueIdx, :);

metricsFile = fullfile(paths.results, 'emg_comparison.csv');
fid = fopen(metricsFile, 'w');
fprintf(fid, 'muscle,model_control,pearson_r,rmse,peak_timing_error_s\n');

figure('Color', 'w', 'Position', [100 100 1000 900]);
for i = 1:size(paths.muscles, 1)
    muscle = paths.muscles{i, 1};
    controlName = paths.muscles{i, 2};
    estimate = namedControl(controls, controlName);
    window = emgTime >= alignment.offset + alignment.t0 & emgTime <= alignment.offset + alignment.tf;
    emgWindowT = emgTime(window) - alignment.offset;
    emgWindow = env(window, i);
    emgNorm = emgWindow / (max(emgWindow) + 1e-12);
    ctrlMask = controlTime >= alignment.t0 & controlTime <= alignment.tf;
    ctrlT = controlTime(ctrlMask);
    ctrlEst = estimate(ctrlMask);
    ctrlNorm = ctrlEst / (max(ctrlEst) + 1e-12);
    resampled = interp1(ctrlT, ctrlNorm, emgWindowT, 'linear', 'extrap');
    corrValue = corr(emgNorm, resampled);
    rmseValue = sqrt(mean((emgNorm - resampled).^2));
    [~, emgPeakIdx] = max(emgNorm);
    [~, modelPeakIdx] = max(ctrlNorm);
    peakError = ctrlT(modelPeakIdx) - emgWindowT(emgPeakIdx);
    fprintf(fid, '%s,%s,%.4f,%.4f,%.4f\n', muscle, controlName, corrValue, rmseValue, peakError);

    subplot(4, 1, i);
    plotStep = max(1, round(fs / 100));
    plot(emgWindowT(1:plotStep:end), emgNorm(1:plotStep:end), 'DisplayName', [muscle ' EMG']);
    hold on;
    plot(ctrlT, ctrlNorm, 'DisplayName', [controlName ' excitation']);
    ylabel('Normalized');
    legend('Location', 'northeast');
    grid on;
end
xlabel('Video time (s)');
saveas(gcf, fullfile(paths.results, 'emg_comparison.png'));
close(gcf);
fclose(fid);
fprintf('Wrote %s\n', metricsFile);
writeResultsNote(paths, alignment, metricsFile);
end

function alignment = alignOnly(paths)
[raw, ~, fs, firstSample] = readMegawin(paths.emgFile);
env = envelopes(raw, fs);
motFile = fullfile(paths.work, 'opensim', 'movement_ik.mot');
[kneeTime, kneeFlex, peakTimes] = kneeFlexionSignal(motFile);
[emgTime, emgDs] = downsampleEnvelope(env, fs, firstSample, 30);
bursts = emgBurstTimes(env, fs, firstSample);
[offset, score, second] = bestOffset(kneeTime, kneeFlex, peakTimes, emgTime, emgDs, bursts);
fprintf('Best EMG offset: %.3f s  score=%.3f  next=%.3f\n', offset, score, second);
if score < 0.30
    error('EMG alignment failed: the combined correlation and cycle-timing score is too low.');
end
if second > 0 && (score - second) < 0.02
    error('EMG alignment is not unique. Candidate windows are too similar; inspect the envelopes before comparing.');
end

windowFile = fullfile(paths.work, 'aligned_window.txt');
fid = fopen(windowFile, 'w');
fprintf(fid, '%.6f %.6f\n', kneeTime(1), kneeTime(end));
fclose(fid);

report = fullfile(paths.results, 'alignment.txt');
fid = fopen(report, 'w');
fprintf(fid, 'emg_offset_s=%.6f\n', offset);
fprintf(fid, 'alignment_score=%.6f\n', score);
fprintf(fid, 'second_score=%.6f\n', second);
fprintf(fid, 'video_start_s=%.6f\n', kneeTime(1));
fprintf(fid, 'video_end_s=%.6f\n', kneeTime(end));
fprintf(fid, 'emg_sampling_hz=%.3f\n', fs);
fprintf(fid, 'knee_peak_times_s=%s\n', strjoin(compose('%.3f', peakTimes), ','));
fprintf(fid, 'The overlapping window is the %.1f s video trial.\n', kneeTime(end) - kneeTime(1));
fprintf(fid, 'EMG outside that window is excluded.\n');
fclose(fid);

alignment.offset = offset;
alignment.score = score;
alignment.t0 = kneeTime(1);
alignment.tf = kneeTime(end);
end

function [raw, names, fs, firstSample] = readMegawin(path)
txt = fileread(path);
lines = regexp(txt, '\r\n|\n|\r', 'split');
names = {};
dataIndex = [];
section = '';
fs = NaN;
firstSample = 0;
for i = 1:numel(lines)
    stripped = strtrim(lines{i});
    if startsWith(stripped, '[') && endsWith(stripped, ']')
        section = stripped;
        if strcmp(stripped, '[DATA]')
            dataIndex = i;
            break
        end
        continue
    end
    if startsWith(stripped, 'SamplingFreq=')
        fs = sscanf(stripped, 'SamplingFreq=%f');
    elseif startsWith(stripped, 'FirstSampleTime=')
        firstSample = sscanf(stripped, 'FirstSampleTime=%f');
    end
    if strcmp(section, '[SOURCE NAMES]') && ~isempty(stripped)
        names{end+1} = stripped; %#ok<AGROW>
    end
end
assert(isfinite(fs) && fs > 0, 'No SamplingFreq in %s', path);
assert(~isempty(dataIndex), 'No [DATA] block in %s', path);
rows = [];
for i = dataIndex+1:numel(lines)
    parts = sscanf(lines{i}, '%f');
    if numel(parts) >= 4
        rows(end+1, :) = parts(1:4)'; %#ok<AGROW>
    end
end
assert(~isempty(rows), 'No EMG samples in %s', path);
raw = rows;
if numel(names) ~= 4
    names = {'vastus_medialis', 'vastus_lateralis', 'rectus_femoris', 'biceps_femoris'};
end
end

function env = envelopes(raw, fs)
centered = raw - mean(raw, 1);
useGpu = gpuDeviceCount > 0;
if useGpu
    try
        centered = gpuArray(centered);
    catch
        useGpu = false;
    end
end
[bBand, aBand] = butter(4, [20 450] / (fs/2), 'bandpass');
[bEnv, aEnv] = butter(4, 6 / (fs/2), 'low');
filtered = filtfilt(bBand, aBand, centered);
rectified = abs(filtered);
env = filtfilt(bEnv, aEnv, rectified);
if useGpu
    env = gather(env);
end
end

function [time, flexion, peakTimes] = kneeFlexionSignal(motFile)
ik = readMot(motFile);
time = column(ik, 'time');
knee = column(ik, 'knee_angle_r');
flexion = -knee;
[~, peaks] = findpeaks(flexion, 'MinPeakDistance', 20, 'MinPeakProminence', 10);
assert(numel(peaks) == 4, 'Expected 4 right-knee flexion peaks, found %d', numel(peaks));
peakTimes = time(peaks);
end

function [time, envDs] = downsampleEnvelope(env, fs, firstSample, fsOut)
emgTime = firstSample + (0:size(env, 1)-1)' / fs;
time = (emgTime(1):1/fsOut:emgTime(end))';
envDs = interp1(emgTime, env, time, 'linear');
end

function bursts = emgBurstTimes(env, fs, firstSample)
quad = mean(env(:, 1:3), 2);
fsOut = 50;
[time, quadDs] = downsampleEnvelope(quad, fs, firstSample, fsOut);
[~, peaks] = findpeaks(quadDs, 'MinPeakDistance', round(2.5 * fsOut), ...
    'MinPeakProminence', prctile(quadDs, 70) * 0.3);
bursts = time(peaks);
end

function writeEnvelopeFigure(paths, alignment)
[raw, ~, fs, firstSample] = readMegawin(paths.emgFile);
env = envelopes(raw, fs);
emgTime = firstSample + (0:size(env, 1)-1)' / fs;
window = emgTime >= alignment.offset + alignment.t0 & emgTime <= alignment.offset + alignment.tf;
emgWindowT = emgTime(window) - alignment.offset;
plotStep = max(1, round(fs / 100));
motFile = fullfile(paths.work, 'opensim', 'movement_ik.mot');
[kneeTime, kneeFlex] = kneeFlexionSignal(motFile);
kneeNorm = (kneeFlex - min(kneeFlex)) / (max(kneeFlex) - min(kneeFlex) + 1e-12);

figure('Color', 'w', 'Position', [100 100 1000 900]);
for i = 1:size(paths.muscles, 1)
    muscle = paths.muscles{i, 1};
    emgWindow = env(window, i);
    emgNorm = emgWindow / (max(emgWindow) + 1e-12);
    subplot(4, 1, i);
    plot(emgWindowT(1:plotStep:end), emgNorm(1:plotStep:end), 'DisplayName', [muscle ' EMG']);
    hold on;
    plot(kneeTime, kneeNorm, 'DisplayName', 'right knee flexion');
    ylabel('Normalized');
    legend('Location', 'northeast');
    grid on;
    title(sprintf('%s envelope at %.0f Hz', muscle, fs));
end
xlabel('Video time (s)');
saveas(gcf, fullfile(paths.results, 'emg_envelopes.png'));
close(gcf);
fprintf('Wrote %s using EMG sampling frequency %.1f Hz\n', ...
    fullfile(paths.results, 'emg_envelopes.png'), fs);
end

function [bestStart, bestScore, secondScore] = bestOffset(kneeTime, kneeFlex, peakTimes, emgTime, emgEnv, bursts)
kneeZ = (kneeFlex - mean(kneeFlex)) / (std(kneeFlex) + 1e-12);
quad = mean(emgEnv(:, 1:3), 2);
emgZ = (quad - mean(quad)) / (std(quad) + 1e-12);
duration = kneeTime(end) - kneeTime(1);
maxStart = emgTime(end) - duration;
starts = (0:1/30:maxStart)';
scores = zeros(size(starts));

for i = 1:numel(starts)
    shifted = starts(i) + (kneeTime - kneeTime(1));
    sampled = interp1(emgTime, emgZ, shifted, 'linear');
    scores(i) = corr(kneeZ, sampled);
end
for i = 1:numel(starts)
    mapped = starts(i) + peakTimes;
    timing = mean(min(abs(bursts - mapped'), [], 1));
    scores(i) = scores(i) - 0.05 * timing;
end

[peakScores, peakIdx] = findpeaks(scores, 'MinPeakDistance', 60, 'MinPeakProminence', 0.03);
if isempty(peakIdx)
    [bestScore, best] = max(scores);
    bestStart = starts(best);
    secondScore = -1;
    return
end
[~, order] = sort(peakScores, 'descend');
best = peakIdx(order(1));
bestStart = starts(best);
bestScore = scores(best);
if numel(order) > 1
    secondScore = scores(peakIdx(order(2)));
else
    secondScore = -1;
end
end

function estimate = namedControl(controls, name)
vars = controls.Properties.VariableNames;
if any(strcmp(vars, name))
    estimate = controls.(name);
    return
end
for i = 1:numel(vars)
    if endsWith(vars{i}, ['/' name]) || endsWith(vars{i}, name)
        estimate = controls.(vars{i});
        return
    end
end
error('Moco controls do not contain %s', name);
end

function writeResultsNote(paths, alignment, metricsFile)
note = fullfile(paths.results, 'results.md');
metrics = fileread(metricsFile);
fid = fopen(note, 'w');
fprintf(fid, '# Study2 results\n\n');
fprintf(fid, 'One participant, one seated trial. These values are not a population estimate.\n\n');
fprintf(fid, 'EMG offset: %.3f s. Alignment score: %.3f.\n\n', alignment.offset, alignment.score);
fprintf(fid, 'The analysed window is the 33.7 s video trial. EMG outside that window was excluded.\n\n');
fprintf(fid, '```\n%s```\n', metrics);
fclose(fid);
end

function ik = readMot(path)
txt = fileread(path);
lines = regexp(txt, '\r\n|\n|\r', 'split');
headerEnd = find(strcmpi(strtrim(lines), 'endheader'), 1);
assert(~isempty(headerEnd), 'No endheader in %s', path);
names = strsplit(strtrim(lines{headerEnd + 1}));
names = names(~cellfun(@isempty, names));
rows = {};
for i = headerEnd+2:numel(lines)
    row = strtrim(lines{i});
    if isempty(row)
        continue
    end
    rows{end+1} = sscanf(row, '%f')'; %#ok<AGROW>
end
ik.names = names;
ik.data = vertcat(rows{:});
end

function values = column(ik, name)
idx = find(strcmp(ik.names, name), 1);
assert(~isempty(idx), 'Missing column %s', name);
values = ik.data(:, idx);
end
