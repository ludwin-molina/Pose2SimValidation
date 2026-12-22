clear; clc;

% -------------------------------------------------------------------------
% Torque-driven seated MocoTrack with internal chair contacts (Hunt–Crossley)
% - Uses internal chair-ground contacts (no ExternalLoads)
% - Removes muscles and adds CoordinateActuators (reserves) per DOF
% - Tracks states from .mot/.sto (assumes angles in radians)
% - Exports torques (controls) and contact forces; both returned in memory
%
% OUTPUTS:
%   torquesTbl       : controls (torques per coordinate) as struct or TimeSeriesTable
%   contactForcesTbl : contact forces/moments at the ground as struct or TimeSeriesTable
%
% WRITES:
%   - Seated_TorqueDriven_solution.sto
%   - Seated_TorqueDriven_controls.sto
% -------------------------------------------------------------------------

import org.opensim.modeling.*;

%% ================= USER INPUTS ==========================================
modelFile          = 'Individual_Seated.osim';  % model with chair-ground contacts
statesReferenceMot = 'State_Goal.sto';         % reference states (ideally in radians)

ensureRadians  = true;     % convert if .mot/.sto is in degrees
meshInterval   = 0.01;     % finer mesh for better tracking

% Objective weights
statesWeight   = 2.0;      % high to enforce tracking
effortWeight   = 5.0;      % low for diagnostic purposes

% CoordinateActuator reserves
reserveTorque   = 300;     % Nm
reserveExponent = 1.0;

% Optional state filter
lpCutoffHz = 6;

t0 = 1;  % initial time
tf = 6;  % final time

%% ================= LOAD MODEL ===========================================
model = Model(modelFile);

% Unlock all coordinates
cs = model.getCoordinateSet();
for i = 0:cs.getSize()-1
    cs.get(i).setDefaultLocked(false);
end
disp('All model coordinates have been unlocked.');
model.print('Individual_Seated.osim');

%% ================= STATES REFERENCE =====================================
tmpStatesFile = statesReferenceMot;
tp = TableProcessor(tmpStatesFile);

% Optional: low-pass filter
if exist('lpCutoffHz','var') && ~isempty(lpCutoffHz)
    % Read original .sto file
    fid = fopen(tmpStatesFile,'r');
    if fid < 0, error('Cannot open %s', tmpStatesFile); end

    % Find end of header
    line = fgetl(fid);
    headerLines = {};
    while ischar(line)
        headerLines{end+1} = line; 
        if contains(lower(strtrim(line)), 'endheader')
            break;
        end
        line = fgetl(fid);
    end

    % Read numeric data and column labels
    labelsLine = fgetl(fid);
    labels = strsplit(strtrim(labelsLine));
    labels = labels(~cellfun(@isempty, labels));
    data = [];
    while ~feof(fid)
        row = fgetl(fid);
        if isempty(row) || all(isspace(row)), continue; end
        nums = str2double(strsplit(strtrim(row)));
        data = [data; nums]; %#ok<AGROW>
    end
    fclose(fid);

    timeVec = data(:,1);
    statesData = data(:,2:end);

    % Design low-pass Butterworth filter
    dt = mean(diff(timeVec));
    fs = 1/dt;
    [b,a] = butter(4, lpCutoffHz/(fs/2), 'low');
    statesDataFiltered = filtfilt(b,a,statesData);  % zero-phase filtering

    % Write filtered data to a new .sto file while preserving header
    filteredMotFile = 'filtered_states.sto';
    fid = fopen(filteredMotFile,'w');
    % Write header lines
    for i = 1:length(headerLines)
        fprintf(fid,'%s\n', headerLines{i});
    end
    % Write column labels
    fprintf(fid,'%s\n', strjoin(labels, '\t'));
    % Write filtered numeric data
    for i = 1:length(timeVec)
        fprintf(fid, '%f\t', timeVec(i));
        fprintf(fid, '%f\t', statesDataFiltered(i,:));
        fprintf(fid, '\n');
    end
    fclose(fid);

    % Use filtered file in TableProcessor
    tp = TableProcessor(filteredMotFile);
    disp('States have been low-pass filtered and header preserved.');
else
    tp = TableProcessor(tmpStatesFile);
end

%% ================= MODEL PROCESSOR (TORQUE DRIVEN) ======================
mp = ModelProcessor(modelFile);
mp.append(ModOpRemoveMuscles());
mp.append(ModOpAddReserves(reserveTorque, reserveExponent));

%% ================= MOCO TRACK ===========================================
track = MocoTrack();
track.setName('seated_torque_driven_tracking');
track.setModel(mp);

track.setStatesReference(tp);
track.set_allow_unused_references(true);
track.set_track_reference_position_derivatives(false);
track.set_apply_tracked_states_to_guess(true);
track.set_markers_global_tracking_weight(statesWeight);

track.set_initial_time(t0);
track.set_final_time(tf);
track.set_mesh_interval(meshInterval);

%% ================= INITIALIZE STUDY & GOALS =============================
study   = track.initialize();
problem = study.updProblem();

% Control effort goal
effort = MocoControlGoal.safeDownCast(problem.updGoal('control_effort'));
effort.setWeight(effortWeight);

%% ================= SET BOUNDS BASED ON t0 ===============================
modelBounds = mp.process();
modelBounds.initSystem();

% Set bounds ±5 degrees (0.0873 rad) around t0 positions
fid = fopen(tmpStatesFile,'r');
if fid < 0, error('Cannot open %s', tmpStatesFile); end

% Skip header
line = fgetl(fid);
while ischar(line)
    if contains(lower(strtrim(line)), 'endheader')
        break;
    end
    line = fgetl(fid);
end
labelsLine = fgetl(fid);
labels = strsplit(strtrim(labelsLine));
labels = labels(~cellfun(@isempty, labels));

data = [];
while ~feof(fid)
    row = fgetl(fid);
    if isempty(row) || all(isspace(row)), continue; end
    nums = str2double(strsplit(strtrim(row)));
    data = [data; nums]; %#ok<AGROW>
end
fclose(fid);

timeCol = data(:,1);
[~, tIdx] = min(abs(timeCol - t0));

coordNames = cell(model.getCoordinateSet().getSize(),1);
for i = 0:model.getCoordinateSet().getSize()-1
    coordNames{i+1} = char(model.getCoordinateSet().get(i).getName());
end

for i = 1:length(coordNames)
    cname = coordNames{i};
    % Skip knees and pelvis translations/rotations
    if contains(cname, {'knee_l','knee_r','pelvis_tx','pelvis_ty','pelvis_tz'})
        continue;
    end
    pattern = ['/' cname '/value'];
    colIdx = find(endsWith(labels, pattern));
    if isempty(colIdx)
        warning('Coordinate %s not found in states file.', cname);
        continue;
    end
    posAtT0 = data(tIdx, colIdx);
    setStateInfoByName(problem, modelBounds, cname, posAtT0-5*pi/180, posAtT0+5*pi/180);
end

%% ================= SOLVER SETTINGS ======================================
solver = MocoCasADiSolver.safeDownCast(study.updSolver());
solver.set_optim_convergence_tolerance(5e-2);
solver.set_optim_constraint_tolerance(5e-2);
solver.set_optim_max_iterations(150);
solver.set_verbosity(2);

%% ================= SOLVE ================================================
solution = study.solve();

%% ================= SAVE RESULTS =========================================
solutionFile = 'Seated_TorqueDriven_solution.sto';
solution.write(char(solutionFile));
fprintf('Saved solution:  %s\n', solutionFile);

%% ================= SAVE RESULTS =========================================
solutionFile = 'Seated_TorqueDriven_solution.sto';
solution.write(char(solutionFile));
fprintf('Saved solution:  %s\n', solutionFile);

% Convert controls to a MATLAB table
nControls = size(controlsMat, 2);
varNames = cell(1, nControls+1);
varNames{1} = 'time';

for i = 0:nControls-1
    varNames{i+2} = char(controlNames.get(i));
end

% Create table with time column + control columns
T = array2table([timeVec, controlsMat], 'VariableNames', varNames);

% Save as .mat file
save('Muscle_driven_control.mat', 'T');

fprintf('Controls saved as MATLAB table in Muscle_driven_control.mat\n');

%% ================= HELPER FUNCTIONS =====================================
function setStateInfoByName(problem, model, coordBaseName, lowerBound, upperBound)
    cs = model.getCoordinateSet();
    found = false;
    for i = 0:cs.getSize()-1
        cpath = char(cs.get(i).getAbsolutePathString());
        if endsWith(cpath, ['/' coordBaseName])
            problem.setStateInfo([cpath '/value'], [lowerBound, upperBound]);
            found = true;
            break;
        end
    end
    if ~found
        fprintf('WARN: coordinate "%s" not found in model (bounds not set).\n', coordBaseName);
    end
end
