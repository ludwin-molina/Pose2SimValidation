function summary = check_ik()
% Accept seated IK only when sitting is hip flexion and the right knee has 4 cycles.

paths = study_paths();
motFile = fullfile(paths.work, 'opensim', 'movement_ik.mot');
assert(isfile(motFile), 'Missing movement IK: %s', motFile);

ik = readMot(motFile);
hipR = column(ik, 'hip_flexion_r');
hipL = column(ik, 'hip_flexion_l');
pelvis = column(ik, 'pelvis_tilt');
lumbar = column(ik, 'lumbar_extension');
kneeR = column(ik, 'knee_angle_r');
kneeL = column(ik, 'knee_angle_l');
flexionR = kneeR;
if mean(kneeR) < 0
    flexionR = -kneeR;
end
[~, peaks] = findpeaks(flexionR, 'MinPeakDistance', 20, 'MinPeakProminence', 10);

pelvisTy = column(ik, 'pelvis_ty');
kneeStep = abs(diff(flexionR));
[b, a] = butter(4, 4 / 15, 'low');
kneeSmooth = filtfilt(b, a, flexionR);
summary.hip_flexion_r_mean = mean(hipR);
summary.hip_flexion_l_mean = mean(hipL);
summary.pelvis_tilt_mean = mean(pelvis);
summary.pelvis_ty_mean = mean(pelvisTy);
summary.lumbar_extension_mean = mean(lumbar);
summary.knee_angle_r_min = min(kneeR);
summary.knee_angle_r_max = max(kneeR);
summary.knee_angle_l_mean = mean(kneeL);
summary.right_knee_cycles = numel(peaks);
summary.knee_step_p95_deg = prctile(kneeStep, 95);
summary.knee_vibration_rms_deg = sqrt(mean((flexionR - kneeSmooth).^2));
errorFile = fullfile(paths.work, 'opensim', '_ik_marker_errors.sto');
if isfile(errorFile)
    errorsIk = readMot(errorFile);
    summary.marker_rms_mean_m = mean(column(errorsIk, 'marker_error_RMS'));
    summary.marker_rms_max_m = max(column(errorsIk, 'marker_error_RMS'));
    summary.marker_error_max_m = max(column(errorsIk, 'marker_error_max'));
end

fprintf('Seated IK summary\n');
fields = fieldnames(summary);
for i = 1:numel(fields)
    fprintf('  %s: %.3f\n', fields{i}, summary.(fields{i}));
end

errors = {};
if summary.hip_flexion_r_mean < 70 || summary.hip_flexion_r_mean > 110
    errors{end+1} = 'mean right hip flexion is not near 90 deg'; %#ok<AGROW>
end
if summary.hip_flexion_l_mean < 70 || summary.hip_flexion_l_mean > 110
    errors{end+1} = 'mean left hip flexion is not near 90 deg'; %#ok<AGROW>
end
if abs(summary.pelvis_tilt_mean) > 25
    errors{end+1} = 'pelvis tilt still absorbs the seated pose'; %#ok<AGROW>
end
if abs(summary.lumbar_extension_mean) > 25
    errors{end+1} = 'lumbar extension still absorbs the seated pose'; %#ok<AGROW>
end
if summary.right_knee_cycles ~= 4
    errors{end+1} = sprintf('expected 4 right-knee cycles, found %d', summary.right_knee_cycles); %#ok<AGROW>
end
if abs(summary.knee_angle_l_mean) < 40
    errors{end+1} = 'left knee is not held flexed'; %#ok<AGROW>
end
if summary.pelvis_ty_mean < 0.40
    errors{end+1} = 'pelvis height is not above the floor'; %#ok<AGROW>
end
if summary.knee_step_p95_deg > 4
    errors{end+1} = 'right knee still vibrates from frame to frame'; %#ok<AGROW>
end
if summary.knee_vibration_rms_deg > 1.5
    errors{end+1} = 'right knee still contains high-frequency pose noise'; %#ok<AGROW>
end
if isfield(summary, 'marker_rms_mean_m') && summary.marker_rms_mean_m > 0.065
    errors{end+1} = 'mean marker RMS is still above 6.5 cm'; %#ok<AGROW>
end
if ~isempty(errors)
    error('Seated IK check failed: %s', strjoin(errors, '; '));
end
fprintf('Seated IK check passed\n');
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
