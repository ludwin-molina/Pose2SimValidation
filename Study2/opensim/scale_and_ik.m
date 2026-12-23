function scale_and_ik()
% Scale Gait2392 on the standing trial and solve seated inverse kinematics.

import org.opensim.modeling.*

studyDir = fileparts(fileparts(mfilename('fullpath')));
workDir = fullfile(studyDir, 'work');
opensimDir = fullfile(studyDir, 'opensim');
outDir = fullfile(workDir, 'opensim');
if ~exist(outDir, 'dir'); mkdir(outDir); end

genericModel = fullfile(opensimDir, 'gait2392.osim');
markerSet = fullfile(opensimDir, 'markers_halpe26.xml');
scaleTemplate = fullfile(opensimDir, 'scale_setup.xml');
scalingTrc = fullfile(workDir, 'scaling', 'pose-3d', 'scaling_filt_butterworth.trc');
movementTrc = fullfile(workDir, 'movement', 'pose-3d', 'movement_filt_butterworth.trc');
scaledModel = fullfile(outDir, 'gait2392_scaled.osim');
movementIk = fullfile(outDir, 'movement_ik.mot');

assert(isfile(genericModel), 'Missing generic model: %s', genericModel);
assert(isfile(scalingTrc), 'Missing scaling markers: %s', scalingTrc);
assert(isfile(movementTrc), 'Missing movement markers: %s', movementTrc);

copyfile(genericModel, fullfile(outDir, 'gait2392.osim'));
copyfile(markerSet, fullfile(outDir, 'markers_halpe26.xml'));

% Pose2Sim keeps Y upward, but the lab origin sits near the pelvis. Shift
% the standing trial so the floor is Y = 0, then drop the seated trial so
% the planted left foot matches the standing floor seen in the videos.
floorShift = standingFloorShift(scalingTrc);
writeShiftedTrc(scalingTrc, fullfile(outDir, 'scaling_filt_butterworth.trc'), floorShift);
writeShiftedTrc(movementTrc, fullfile(outDir, 'movement_filt_butterworth.trc'), floorShift);
seatDrop = seatedFootDrop( ...
    fullfile(outDir, 'scaling_filt_butterworth.trc'), ...
    fullfile(outDir, 'movement_filt_butterworth.trc'));
if abs(seatDrop) > 0.01
    writeShiftedTrc(fullfile(outDir, 'movement_filt_butterworth.trc'), ...
        fullfile(outDir, 'movement_filt_butterworth.trc'), -seatDrop);
end
writeAlignmentNote(outDir, floorShift, seatDrop);

previousDir = pwd;
cleanup = onCleanup(@() cd(previousDir));
cd(outDir);

scaleSetup = 'scale_setup.xml';
copyfile(scaleTemplate, scaleSetup);
scale = ScaleTool(scaleSetup);
scale.setSubjectMass(90);
scale.getGenericModelMaker().setModelFileName('gait2392.osim');
scale.getGenericModelMaker().setMarkerSetFileName('markers_halpe26.xml');
scale.getModelScaler().setMarkerFileName('scaling_filt_butterworth.trc');
scale.getModelScaler().setOutputModelFileName('gait2392_scaled_measured.osim');
scale.getMarkerPlacer().setApply(true);
scale.getMarkerPlacer().setMarkerFileName('scaling_filt_butterworth.trc');
scale.getMarkerPlacer().setOutputModelFileName('gait2392_scaled.osim');
scale.getMarkerPlacer().setOutputMotionFileName('scaling_ik.mot');

scalingData = MarkerData('scaling_filt_butterworth.trc');
scaleRange = quietScalingRange('scaling_filt_butterworth.trc');
setToolTimeRange(scale.getModelScaler(), scaleRange);
setToolTimeRange(scale.getMarkerPlacer(), scaleRange);

% Standing trial: keep the pelvis upright. The lab frame faces -X, so
% pelvis rotation is near 180 deg. OpenSim coordinate tasks use radians.
placerTasks = scale.getMarkerPlacer().getIKTaskSet();
setCoordTask(placerTasks, 'pelvis_tilt', true, 20, 0);
setCoordTask(placerTasks, 'pelvis_list', true, 10, 0);
setCoordTask(placerTasks, 'pelvis_rotation', true, 20, pi);
setMarkerWeight(placerTasks, 'RHip', 3);
setMarkerWeight(placerTasks, 'LHip', 3);
setMarkerWeight(placerTasks, 'Hip', 3);
setMarkerWeight(placerTasks, 'RKnee', 3);
setMarkerWeight(placerTasks, 'LKnee', 3);
setMarkerWeight(placerTasks, 'RAnkle', 2);
setMarkerWeight(placerTasks, 'LAnkle', 2);
setMarkerWeight(placerTasks, 'RHeel', 2);
setMarkerWeight(placerTasks, 'LHeel', 2);
setMarkerWeight(placerTasks, 'RShoulder', 1.5);
setMarkerWeight(placerTasks, 'LShoulder', 1.5);
setMarkerWeight(placerTasks, 'Neck', 1);
setMarkerWeight(placerTasks, 'Head', 0.2);
setMarkerWeight(placerTasks, 'Nose', 0.1);

scale.print(scaleSetup);
fprintf('Scaling Gait2392 on %.3f-%.3f s...\n', scaleRange(1), scaleRange(2));
ok = scale.run();
assert(ok, 'ScaleTool failed.');
assert(isfile(scaledModel), 'Scaled model was not written.');

trc = MarkerData('movement_filt_butterworth.trc');
t0 = trc.getStartFrameTime();
tf = trc.getLastFrameTime();

model = Model('gait2392_scaled.osim');
cs = model.updCoordinateSet();
cs.get('pelvis_rotation').setRangeMin(-pi);
cs.get('pelvis_rotation').setRangeMax(pi);
cs.get('pelvis_rotation').setDefaultValue(pi);
cs.get('hip_flexion_r').setDefaultValue(pi/2);
cs.get('hip_flexion_l').setDefaultValue(pi/2);
cs.get('knee_angle_r').setDefaultValue(-pi/3);
cs.get('knee_angle_l').setDefaultValue(-pi/3);
cs.get('knee_angle_r').set_clamped(true);
cs.get('knee_angle_l').set_clamped(true);
cs.get('ankle_angle_r').set_clamped(true);
cs.get('ankle_angle_l').set_clamped(true);
model.initSystem();
model.print('gait2392_scaled.osim');

ik = InverseKinematicsTool();
ik.setModel(Model('gait2392_scaled.osim'));
ik.setMarkerDataFileName('movement_filt_butterworth.trc');
ik.setStartTime(t0);
ik.setEndTime(tf);
ik.setOutputMotionFileName('movement_ik_unfiltered.mot');
ik.set_report_errors(true);

tasks = IKTaskSet();
markerNames = { ...
    'Nose', 'RShoulder', 'LShoulder', 'Head', 'RHip', 'LHip', 'Hip', ...
    'RKnee', 'Neck', 'RAnkle', 'RSmallToe', 'RBigToe', 'LKnee', 'LAnkle', ...
    'LSmallToe', 'LBigToe', 'LHeel', 'RHeel'};
% Hip and knee markers keep the seated cycle. Head, nose, neck and
% shoulders stay out of the solve: the seated HALPE torso is shorter than
% the standing scale, and those markers otherwise dominate the RMS.
markerApply = [ ...
    false, false, false, false, true, true, true, ...
    true, false, true, true, true, true, true, ...
    true, true, true, true];
markerWeights = [ ...
    0.05, 0.2, 0.2, 0.05, 4.0, 4.0, 4.0, ...
    4.0, 0.2, 2.0, 0.3, 0.3, 4.0, 2.0, ...
    0.3, 0.3, 2.0, 2.0];
for i = 1:numel(markerNames)
    task = IKMarkerTask();
    task.setName(markerNames{i});
    task.setApply(markerApply(i));
    task.setWeight(markerWeights(i));
    tasks.cloneAndAppend(task);
end

% Sitting is represented by hip flexion. Keep the pelvis and lumbar spine
% from absorbing that angle. Subtalar and MTP stay near neutral so foot
% jitter does not shake the shank.
coordTasks = { ...
    'pelvis_tilt', 8, 0; ...
    'pelvis_list', 5, 0; ...
    'pelvis_rotation', 15, pi; ...
    'lumbar_extension', 40, 0; ...
    'lumbar_bending', 40, 0; ...
    'lumbar_rotation', 40, 0; ...
    'subtalar_angle_r', 12, 0; ...
    'subtalar_angle_l', 12, 0; ...
    'mtp_angle_r', 8, 0; ...
    'mtp_angle_l', 8, 0};
for i = 1:size(coordTasks, 1)
    task = IKCoordinateTask();
    task.setName(coordTasks{i, 1});
    task.setApply(true);
    task.setWeight(coordTasks{i, 2});
    task.setValueType(task.StringToValueType('manual_value'));
    task.setValue(coordTasks{i, 3});
    tasks.cloneAndAppend(task);
end
ik.set_IKTaskSet(tasks);
ik.print('movement_ik_setup.xml');
fprintf('Solving seated inverse kinematics...\n');
ik.run();
assert(isfile('movement_ik_unfiltered.mot'), 'Inverse kinematics did not write movement_ik_unfiltered.mot');

% Hold the left ankle at the angle of the first seated frame so later
% plantarflexion does not drive the planted toe through the floor.
freeIk = readMot('movement_ik_unfiltered.mot');
ankleHold = deg2rad(freeIk.data(1, strcmp(freeIk.names, 'ankle_angle_l')));
ankleTask = IKCoordinateTask();
ankleTask.setName('ankle_angle_l');
ankleTask.setApply(true);
ankleTask.setWeight(12);
ankleTask.setValueType(ankleTask.StringToValueType('manual_value'));
ankleTask.setValue(ankleHold);
tasks.cloneAndAppend(ankleTask);
% A seated pelvis that drops with the pose markers drives the seat spheres
% through the table. Hold the first-frame height on the second solve.
tyHold = freeIk.data(1, strcmp(freeIk.names, 'pelvis_ty'));
tyTask = IKCoordinateTask();
tyTask.setName('pelvis_ty');
tyTask.setApply(true);
tyTask.setWeight(25);
tyTask.setValueType(tyTask.StringToValueType('manual_value'));
tyTask.setValue(tyHold);
tasks.cloneAndAppend(tyTask);
ik.set_IKTaskSet(tasks);
ik.print('movement_ik_setup.xml');
fprintf('Resolving seated inverse kinematics with the left ankle held at %.2f deg and pelvis height %.3f m...\n', ...
    rad2deg(ankleHold), tyHold);
ik.run();
assert(isfile('movement_ik_unfiltered.mot'), 'Inverse kinematics did not write movement_ik_unfiltered.mot');

filterMot('movement_ik_unfiltered.mot', 'movement_ik.mot', 30, 4);
assert(isfile(movementIk), 'Filtered inverse kinematics were not written.');
fprintf('Wrote %s after a 4 Hz coordinate filter.\n', movementIk);
end

function range = quietScalingRange(trcFile)
[names, data] = readTrc(trcFile);
time = data(:, 2);
markers = {'Hip', 'RHip', 'LHip', 'RKnee', 'LKnee', 'RAnkle', 'LAnkle'};
speed = zeros(size(data, 1)-1, 1);
for i = 1:numel(markers)
    xyz = [markerColumn(names, data, markers{i}, 1), ...
        markerColumn(names, data, markers{i}, 2), ...
        markerColumn(names, data, markers{i}, 3)];
    speed = speed + sqrt(sum(diff(xyz, 1, 1).^2, 2));
end
window = min(60, numel(speed));
best = inf;
bestStart = 1;
for start = 1:(numel(speed) - window + 1)
    score = mean(speed(start:start+window-1));
    if score < best
        best = score;
        bestStart = start;
    end
end
range = [time(bestStart), time(min(bestStart + window, numel(time)))];
fprintf('Quiet standing window %.3f-%.3f s\n', range(1), range(2));
end

function setMarkerWeight(taskSet, name, weight)
import org.opensim.modeling.*
idx = taskSet.getIndex(name);
if idx < 0
    return
end
task = IKMarkerTask.safeDownCast(taskSet.get(idx));
task.setWeight(weight);
end

function setCoordTask(taskSet, name, apply, weight, value)
import org.opensim.modeling.*
idx = taskSet.getIndex(name);
if idx < 0
    task = IKCoordinateTask();
    task.setName(name);
    taskSet.cloneAndAppend(task);
    idx = taskSet.getIndex(name);
end
task = IKCoordinateTask.safeDownCast(taskSet.get(idx));
task.setApply(apply);
task.setWeight(weight);
task.setValueType(task.StringToValueType('manual_value'));
task.setValue(value);
end

function setToolTimeRange(tool, range)
try
    tool.setTimeRange(0, range(1));
    tool.setTimeRange(1, range(2));
catch
    arr = tool.getTimeRange();
    arr.set(0, range(1));
    arr.set(1, range(2));
end
end

function shift = standingFloorShift(trcFile)
[names, data] = readTrc(trcFile);
footNames = {'LHeel', 'RHeel', 'LBigToe', 'RBigToe', 'LSmallToe', 'RSmallToe'};
mins = [];
for i = 1:numel(footNames)
    y = markerColumn(names, data, footNames{i}, 2);
    mins(end+1) = min(y); %#ok<AGROW>
end
shift = -min(mins);
end

function drop = seatedFootDrop(scalingTrc, movementTrc)
[standNames, standData] = readTrc(scalingTrc);
[sitNames, sitData] = readTrc(movementTrc);
% The left foot stays planted. Align its lowest marker with the standing
% floor so a low toe marker does not push the contact plane underground.
standFoot = min([ ...
    markerColumn(standNames, standData, 'LHeel', 2); ...
    markerColumn(standNames, standData, 'LBigToe', 2); ...
    markerColumn(standNames, standData, 'LSmallToe', 2)]);
sitFoot = min([ ...
    markerColumn(sitNames, sitData, 'LHeel', 2); ...
    markerColumn(sitNames, sitData, 'LBigToe', 2); ...
    markerColumn(sitNames, sitData, 'LSmallToe', 2)]);
drop = sitFoot - standFoot;
end

function writeShiftedTrc(src, dst, yShift)
txt = fileread(src);
lines = regexp(txt, '\r\n|\n|\r', 'split');
if isempty(lines{end})
    lines = lines(1:end-1);
end
nFrames = 0;
for i = 6:numel(lines)
    row = strtrim(lines{i});
    if isempty(row)
        continue
    end
    parts = regexp(lines{i}, '\t', 'split');
    for c = 4:3:numel(parts)
        if ~isempty(parts{c})
            parts{c} = sprintf('%.10f', str2double(parts{c}) + yShift);
        end
    end
    lines{i} = strjoin(parts, '\t');
    nFrames = nFrames + 1;
end
header = regexp(lines{3}, '\t', 'split');
if numel(header) >= 3
    header{3} = sprintf('%d', nFrames);
    lines{3} = strjoin(header, '\t');
end
if numel(header) >= 8
    header{8} = sprintf('%d', nFrames);
    lines{3} = strjoin(header, '\t');
end
fid = fopen(dst, 'w');
assert(fid > 0, 'Could not write %s', dst);
for i = 1:numel(lines)
    fprintf(fid, '%s\n', lines{i});
end
fclose(fid);
end

function writeAlignmentNote(outDir, floorShift, seatDrop)
fid = fopen(fullfile(outDir, 'marker_alignment.txt'), 'w');
fprintf(fid, 'standing_floor_shift_m=%.6f\n', floorShift);
fprintf(fid, 'seated_foot_drop_m=%.6f\n', seatDrop);
fprintf(fid, 'The standing trial is shifted so the floor is Y = 0.\n');
fprintf(fid, 'The seated trial uses the same lab shift, then a vertical correction so the lowest planted left-foot marker matches the standing floor.\n');
fclose(fid);
end

function filterMot(inFile, outFile, fs, cutoff)
ik = readMot(inFile);
[b, a] = butter(4, cutoff / (fs/2), 'low');
filtered = ik.data;
for c = 2:size(ik.data, 2)
    filtered(:, c) = filtfilt(b, a, ik.data(:, c));
end
txt = fileread(inFile);
lines = regexp(txt, '\r\n|\n|\r', 'split');
headerEnd = find(strcmpi(strtrim(lines), 'endheader'), 1);
fid = fopen(outFile, 'w');
assert(fid > 0, 'Could not write %s', outFile);
for i = 1:headerEnd+1
    fprintf(fid, '%s\n', lines{i});
end
for r = 1:size(filtered, 1)
    fprintf(fid, ' %14.8f', filtered(r, 1));
    for c = 2:size(filtered, 2)
        fprintf(fid, '\t%14.8f', filtered(r, c));
    end
    fprintf(fid, '\n');
end
fclose(fid);
end

function [names, data] = readTrc(path)
txt = fileread(path);
lines = regexp(txt, '\r\n|\n|\r', 'split');
names = regexp(lines{4}, '\t', 'split');
names = names(3:end);
names = names(~cellfun(@isempty, names));
rows = {};
for i = 6:numel(lines)
    row = strtrim(lines{i});
    if isempty(row)
        continue
    end
    rows{end+1} = sscanf(lines{i}, '%f')'; %#ok<AGROW>
end
data = vertcat(rows{:});
end

function values = markerColumn(names, data, marker, axis)
idx = find(strcmp(names, marker), 1);
assert(~isempty(idx), 'Missing marker %s', marker);
values = data(:, 2 + (idx-1)*3 + axis);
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
