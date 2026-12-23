function run_moco_track()
% Muscle-driven MocoTrack of the seated knee-flexion trial.

import org.opensim.modeling.*

studyDir = fileparts(fileparts(mfilename('fullpath')));
outDir = fullfile(studyDir, 'work', 'opensim');
modelFile = fullfile(outDir, 'seated_gait2392.osim');
ikFile = fullfile(outDir, 'movement_ik.mot');
windowFile = fullfile(studyDir, 'work', 'aligned_window.txt');
assert(isfile(modelFile), 'Missing seated model.');
assert(isfile(ikFile), 'Missing movement IK.');

previousDir = pwd;
cleanup = onCleanup(@() cd(previousDir));
cd(outDir);

[t0, tf] = readWindow(windowFile, ikFile);
statesFile = fullfile(outDir, 'movement_states_rad.sto');
writeStatesFromMot(ikFile, statesFile, t0, tf);

chunkLength = 1.0;
overlap = 0.1;
chunks = planChunks(t0, tf, chunkLength, overlap);
chunkDir = fullfile(outDir, 'moco_chunks');
if ~exist(chunkDir, 'dir'); mkdir(chunkDir); end
allTime = [];
allControls = [];
controlNames = {};

for k = 1:size(chunks, 1)
    c0 = chunks(k, 1);
    c1 = chunks(k, 2);
    chunkFile = fullfile(chunkDir, sprintf('controls_%.3f_%.3f.csv', c0, c1));
    fprintf('Solving MocoTrack chunk %d/%d from %.3f s to %.3f s...\n', ...
        k, size(chunks, 1), c0, c1);
    if isfile(chunkFile)
        [timeVec, controlsMat, names] = readChunk(chunkFile);
        fprintf('Reused %s\n', chunkFile);
    else
        [timeVec, controlsMat, names] = solveChunk(modelFile, statesFile, ikFile, c0, c1);
        writeControls(chunkFile, timeVec, controlsMat, names);
    end
    if k == 1
        keep = true(size(timeVec));
        controlNames = names;
    else
        keep = timeVec > allTime(end) + 1e-9;
    end
    allTime = [allTime; timeVec(keep)]; %#ok<AGROW>
    allControls = [allControls; controlsMat(keep, :)]; %#ok<AGROW>
end

controlsFile = fullfile(outDir, 'muscle_controls.csv');
writeControls(controlsFile, allTime, allControls, controlNames);
fprintf('Wrote muscle controls with named columns.\n');
end

function chunks = planChunks(t0, tf, chunkLength, overlap)
if tf - t0 <= chunkLength + 1e-9
    chunks = [t0, tf];
    return
end
starts = t0:chunkLength-overlap:tf;
chunks = [];
for i = 1:numel(starts)
    c0 = starts(i);
    c1 = min(tf, c0 + chunkLength);
    if c1 - c0 < 0.4
        break
    end
    chunks = [chunks; c0, c1]; %#ok<AGROW>
    if c1 >= tf - 1e-9
        break
    end
end
end

function [timeVec, controlsMat, names] = solveChunk(modelFile, statesFile, ikFile, t0, tf)
import org.opensim.modeling.*

mp = ModelProcessor(modelFile);
mp.append(ModOpIgnoreTendonCompliance());
mp.append(ModOpReplaceMusclesWithDeGrooteFregly2016());
mp.append(ModOpIgnorePassiveFiberForcesDGF());
mp.append(ModOpScaleActiveFiberForceCurveWidthDGF(1.5));
mp.append(ModOpAddReserves(50, 2.0));

track = MocoTrack();
track.setName('seated_muscle_tracking');
track.setModel(mp);
track.setStatesReference(TableProcessor(statesFile));
track.set_states_global_tracking_weight(1.0);
track.set_allow_unused_references(true);
track.set_track_reference_position_derivatives(false);
track.set_apply_tracked_states_to_guess(true);
track.set_initial_time(t0);
track.set_final_time(tf);
track.set_mesh_interval(0.05);

study = track.initialize();
problem = study.updProblem();
effort = MocoControlGoal.safeDownCast(problem.updGoal('control_effort'));
effort.setWeight(0.1);

modelBounds = mp.process();
modelBounds.initSystem();
ik = readMot(ikFile);
applyBoundsFromIk(problem, modelBounds, ik, t0, tf);

solver = MocoCasADiSolver.safeDownCast(study.updSolver());
solver.set_transcription_scheme('trapezoidal');
solver.set_optim_convergence_tolerance(1e-2);
solver.set_optim_constraint_tolerance(1e-2);
solver.set_optim_max_iterations(400);
solver.set_verbosity(2);

solution = study.solve();
solution.write(sprintf('moco_solution_%.3f_%.3f.sto', t0, tf));

controlsMat = solution.getControlsTrajectoryMat();
controlNames = solution.getControlNames();
timeVec = solution.getTimeMat();
nControls = size(controlsMat, 2);
names = cell(1, nControls);
for i = 0:nControls-1
    names{i+1} = char(controlNames.get(i));
    names{i+1} = regexprep(names{i+1}, '^/forceset/', '');
end
end

function [timeVec, controlsMat, names] = readChunk(path)
T = readtable(path);
names = T.Properties.VariableNames;
names = names(2:end);
timeVec = T.time;
controlsMat = T{:, 2:end};
end

function writeControls(path, timeVec, controlsMat, names)
nControls = size(controlsMat, 2);
varNames = cell(1, nControls + 1);
varNames{1} = 'time';
for i = 1:nControls
    varNames{i+1} = names{i};
end
T = array2table([timeVec, controlsMat], 'VariableNames', varNames);
writetable(T, path);
end

function [t0, tf] = readWindow(windowFile, ikFile)
ik = readMot(ikFile);
t0 = ik.time(1);
tf = ik.time(end);
if isfile(windowFile)
    values = sscanf(fileread(windowFile), '%f');
    if numel(values) >= 2
        t0 = max(t0, values(1));
        tf = min(tf, values(2));
    end
end
if tf <= t0
    error('The Moco time window is empty.');
end
end

function writeStatesFromMot(ikFile, statesFile, t0, tf)
ik = readMot(ikFile);
mask = ik.time >= t0 - 1e-9 & ik.time <= tf + 1e-9;
time = ik.time(mask);
data = ik.data(mask, :);
names = ik.names;
rad = data;
for i = 2:numel(names)
    if ~contains(names{i}, {'_tx', '_ty', '_tz'})
        rad(:, i) = deg2rad(data(:, i));
    end
end
fid = fopen(statesFile, 'w');
fprintf(fid, 'Coordinates\nversion=1\nnRows=%d\nnColumns=%d\ninDegrees=no\nendheader\n', size(rad, 1), size(rad, 2));
fprintf(fid, '%s\n', strjoin(names, '\t'));
for r = 1:size(rad, 1)
    fprintf(fid, '%.8f', rad(r, 1));
    fprintf(fid, '\t%.8f', rad(r, 2:end));
    fprintf(fid, '\n');
end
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
    if isempty(row); continue; end
    rows{end+1} = sscanf(row, '%f')'; %#ok<AGROW>
end
data = vertcat(rows{:});
ik.names = names;
ik.time = data(:, 1);
ik.data = data;
end

function applyBoundsFromIk(problem, model, ik, t0, tf)
mask = ik.time >= t0 - 1e-9 & ik.time <= tf + 1e-9;
for i = 2:numel(ik.names)
    name = ik.names{i};
    values = ik.data(mask, i);
    pad = 15;
    if contains(name, {'_tx', '_ty', '_tz'})
        pad = 0.08;
        lower = min(values) - pad;
        upper = max(values) + pad;
    else
        lower = deg2rad(min(values) - pad);
        upper = deg2rad(max(values) + pad);
    end
    if strcmp(name, 'knee_angle_l')
        lower = deg2rad(min(values) - 8);
        upper = deg2rad(max(values) + 8);
    end
    setStateInfoByName(problem, model, name, lower, upper);
end
end

function setStateInfoByName(problem, model, coordBaseName, lowerBound, upperBound)
cs = model.getCoordinateSet();
for i = 0:cs.getSize()-1
    cpath = char(cs.get(i).getAbsolutePathString());
    if endsWith(cpath, ['/' coordBaseName])
        problem.setStateInfo([cpath '/value'], [lowerBound, upperBound]);
        return
    end
end
end
