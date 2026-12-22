
function MocoTrack()
% -------------------------------------------------------------------------
% Seated MocoTrack: compute muscle excitations to track known kinematics
% stored in Trial_1.mot for your seated model, following the style of
% example2DWalking (TableProcessor, filtering, states-to-guess, actuator-
% only control weights, etc.).
%
% Outputs:
%   - Seated_MocoTrack_solution.sto   (states + controls + multipliers)
%   - Seated_MocoTrack_controls.sto   (muscle excitations/controls only)
%   - Seated_MocoTrack_report.pdf     (quick plots for sanity checks)
% -------------------------------------------------------------------------

import org.opensim.modeling.*;

%% ------------------- User-configurable inputs ----------------------------
modelFile          = 'Individual_Seated.osim';   % modelo con contactos silla-ground
statesReferenceMot = 'Seated_states.sto';        % trayectoria de estados (idealmente rad)

meshInterval   = 0.025;      % mallado más fino para mejor tracking

% Weights (similar spirit to example2DWalking).
controlEffortWeight  = 2.0;   % moderate (effort goal default exists; we set its weight)
statesWeight   = 10;   % global states tracking weight

% Optional reserves (small torque actuators), as in many examples.
addSmallReserves     = true;
reserveTorque        = 150;   % [Nm]
reserveExponent      = 1.0;   % effort exponent

%% ------------------- Build ModelProcessor for muscles --------------------
mp = ModelProcessor(modelFile);
mp.append(ModOpIgnoreTendonCompliance());
mp.append(ModOpReplaceMusclesWithDeGrooteFregly2016());
mp.append(ModOpIgnorePassiveFiberForcesDGF());
mp.append(ModOpScaleActiveFiberForceCurveWidthDGF(1.5));
if addSmallReserves
    mp.append(ModOpAddReserves(reserveTorque, reserveExponent));
end

%% ------------------- Prepare states reference via TableProcessor ----------
tmpStatesFile = statesReferenceMot;
tp = TableProcessor(tmpStatesFile);

%% ================= MOCO TRACK (STATE TRACKING) ==========================
track = MocoTrack();
track.setName('seated_torque_driven_tracking');
track.setModel(mp);

% Aplica la referencia y configuración de tracking
track.setStatesReference(tp);
track.set_allow_unused_references(true);
track.set_track_reference_position_derivatives(true);
track.set_apply_tracked_states_to_guess(true);
track.set_markers_global_tracking_weight(statesWeight);

% Fija tiempos explícitamente (evita desalineaciones)
track.set_initial_time(t0);
track.set_final_time(tf);
track.set_mesh_interval(meshInterval);

% Initialize a study to customize beyond MocoTrack's interface.
study   = track.initialize();
problem = study.updProblem();

effort = MocoControlGoal.safeDownCast(problem.updGoal('control_effort'));
effort.setWeight(controlEffortWeight);

%% ------------------- Goals (effort), actuator-only weighting -------------

% SAFETY: Only set weights for ACTUATORS (Muscle, CoordinateActuator, etc.).
% Never touch contact forces (e.g., HuntCrossleyForce), which have no controls.
modelForWeights = mp.process();
modelForWeights.initSystem();
forceSet = modelForWeights.getForceSet();

fprintf('--- Actuators weighted (skipping contact forces) ---\n');
for i = 0:forceSet.getSize()-1
    f        = forceSet.get(i);
    classStr = char(f.getConcreteClassName());
    pathStr  = char(f.getAbsolutePathString());

    % Only Actuators (Muscle, CoordinateActuator, etc.).
    isActuator = contains(classStr, 'Actuator') || contains(classStr, 'Muscle');
    if ~isActuator
        continue; % skip e.g., HuntCrossleyForce
    end

    % OPTIONAL: restrict to CoordinateActuator (residuals/reserves) only
    % if ~contains(classStr, 'CoordinateActuator'); continue; end

    % Heuristic: increase cost for pelvis/residual/reserve actuators.
    if contains(lower(pathStr), 'pelvis') || contains(lower(pathStr), 'residual') || contains(lower(pathStr), 'reserve')
        try
            effort.setWeightForControl(pathStr, 10);
            fprintf('Weighted control: %s (class=%s)\n', pathStr, classStr);
        catch ME
            fprintf('Skipped (not a control?): %s (class=%s) [%s]\n', pathStr, classStr, ME.message);
        end
    end
end
fprintf('----------------------------------------------------\n');

%% ================= BOUNDS (SEATED TASK – AJUSTA A TU TRIAL) =============
modelBounds = mp.process();
modelBounds.initSystem();

% Pelvis rotations (cercanas a neutro)
setStateInfoByName(problem, modelBounds, 'pelvis_tilt',     -5*pi/180,  5*pi/180);
setStateInfoByName(problem, modelBounds, 'pelvis_list',     -5*pi/180,  5*pi/180);
setStateInfoByName(problem, modelBounds, 'pelvis_rotation', -5*pi/180,  5*pi/180);

% Pelvis translations (asiento) – AJUSTA si tu trial usa valores distintos
setStateInfoByName(problem, modelBounds, 'pelvis_ty', 0.10, 0.20);
setStateInfoByName(problem, modelBounds, 'pelvis_tx', -0.05, 0.05);
setStateInfoByName(problem, modelBounds, 'pelvis_tz', -0.05, 0.05);

% Caderas (~90° flexión)
setStateInfoByName(problem, modelBounds, 'hip_flexion_r', 80*pi/180, 100*pi/180);
setStateInfoByName(problem, modelBounds, 'hip_flexion_l', 80*pi/180, 100*pi/180);

% Rodillas: derecha libre (amplía rango si lo necesitas), izquierda fija flexionada
% setStateInfoByName(problem, modelBounds, 'knee_angle_r', -120*pi/180, 30*pi/180);
setStateInfoByName(problem, modelBounds, 'knee_angle_l', -100*pi/180, -80*pi/180);

% Tobillos cercanos a neutro
setStateInfoByName(problem, modelBounds, 'ankle_angle_r', -10*pi/180, 10*pi/180);
setStateInfoByName(problem, modelBounds, 'ankle_angle_l', -10*pi/180, 10*pi/180);

% Lumbar
setStateInfoByName(problem, modelBounds, 'lumbar_extension', -5*pi/180, 5*pi/180);
setStateInfoByName(problem, modelBounds, 'lumbar_bending', -5*pi/180, 5*pi/180);
setStateInfoByName(problem, modelBounds, 'lumbar_rotation', -5*pi/180, 5*pi/180);

%% ------------------- Solver settings ------------------------------------
solver = MocoCasADiSolver.safeDownCast(study.updSolver());
solver.set_optim_convergence_tolerance(1e-2);
solver.set_optim_constraint_tolerance(1e-2);
solver.set_verbosity(2);  % 0=quiet, 2=progress

solution = study.solve();

%% ------------------- Save solution and controls --------------------------
solutionFile = 'Seated_MocoTrack_solution.sto';
solution.write(solutionFile);

controlsTable = solution.getControlsTable();
controlsFile  = 'Seated_MocoTrack_controls.sto';
STOFileAdapter.write(controlsTable, controlsFile);

fprintf('Saved solution:    %s\n', solutionFile);
fprintf('Saved excitations: %s\n', controlsFile);

end

%% =========================================================================
% Helper: Degrees→radians converter for .mot/.sto (tab-delimited, header-safe)
% - Detects 'inDegrees=yes' in header; if so, multiplies non-time columns.
% - Preserves header; updates inDegrees, nColumns, nRows; writes with tabs.
% =========================================================================
function outFile = convertMotToRadiansIfNeeded_TabSafe(inFile)
    if ~isfile(inFile), error('States file not found: %s', inFile); end
    txt = fileread(inFile);

    hasDegrees = contains(lower(txt), 'indegrees=yes');
    if ~hasDegrees
        outFile = inFile;
        return;
    end

    % Split and locate 'endheader'.
    lines = regexp(txt, '\r\n|\n|\r', 'split');
    headerEndIdx = 0;
    for i = 1:numel(lines)
        if startsWith(strtrim(lines{i}), 'endheader', 'IgnoreCase', true)
            headerEndIdx = i;
            break;
        end
    end
    if headerEndIdx == 0, error('Cannot find "endheader" in %s.', inFile); end

    % Column labels (first line after header).
    colLabels = strsplit(strtrim(lines{headerEndIdx+1}));
    if isempty(colLabels), error('No column labels found.'); end
    if ~strcmpi(colLabels{1}, 'time')
        warning('First column label is not "time" (%s). Proceeding.', colLabels{1});
    end
    nCols = numel(colLabels);

    % Convert data rows (deg -> rad for columns 2..end).
    dataLines = lines(headerEndIdx+2:end);
    convertedRows = {};
    nRows = 0;
    for r = 1:numel(dataLines)
        rowStr = strtrim(dataLines{r});
        if rowStr == "", continue; end
        vals = str2double(strsplit(rowStr));
        if any(isnan(vals)), continue; end
        vals(2:end) = vals(2:end) * (pi/180);
        nRows = nRows + 1;
        convertedRows{nRows} = sprintf(['%.8f', repmat('\t%.8f', 1, nCols-1)], vals);
    end

    % Update header: inDegrees, nColumns, nRows.
    for i = 1:headerEndIdx
        if contains(lower(lines{i}), 'indegrees=')
            lines{i} = regexprep(lines{i}, '(?i)inDegrees\s*=\s*yes', 'inDegrees=no');
        end
        if contains(lower(lines{i}), 'ncolumns=')
            lines{i} = regexprep(lines{i}, '(?i)nColumns\s*=\s*\d+', sprintf('nColumns=%d', nCols));
        end
        if contains(lower(lines{i}), 'nrows=')
            lines{i} = regexprep(lines{i}, '(?i)nRows\s*=\s*\d+', sprintf('nRows=%d', nRows));
        end
    end

    % Write out (tab-delimited labels + data).
    [p, n, ~] = fileparts(inFile);
    outFile = fullfile(p, [n '_radians.sto']);
    fid = fopen(outFile, 'w');
    for i = 1:headerEndIdx, fprintf(fid, '%s\n', lines{i}); end
    fprintf(fid, '%s\n', strjoin(colLabels, '\t'));
    for r = 1:nRows, fprintf(fid, '%s\n', convertedRows{r}); end
    fclose(fid);

    fprintf('Converted degrees→radians: %s -> %s (tab-delimited)\n', inFile, outFile);
end

%% =========================================================================
% Helper: Parse [t0, tf] from .mot/.sto text file (no TimeSeriesTable needed)
% =========================================================================
function [t0, tf] = parseTimeRangeFromMot(inFile)
    txt = fileread(inFile);
    lines = regexp(txt, '\r\n|\n|\r', 'split');

    % Find endheader.
    headerEndIdx = 0;
    for i = 1:numel(lines)
        if startsWith(strtrim(lines{i}), 'endheader', 'IgnoreCase', true)
            headerEndIdx = i; break;
        end
    end
    if headerEndIdx == 0, error('Cannot find "endheader" in %s.', inFile); end

    % Collect times from data rows.
    dataLines = lines(headerEndIdx+2:end);
    times = [];
    for r = 1:numel(dataLines)
        rowStr = strtrim(dataLines{r});
        if rowStr == "", continue; end
        toks = strsplit(rowStr);
        t = str2double(toks{1});
        if ~isnan(t), times(end+1) = t; end %#ok<AGROW>
    end
    if isempty(times), error('No numeric time values found in %s.', inFile); end
    t0 = times(1);
    tf = times(end);
end
