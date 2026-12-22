clear
clc

% -------------------------------------------------------------------------
% Seated MocoTrack: compute muscle excitations to track known kinematics
% stored in Trial_1.mot for your seated model, following the style of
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

meshInterval   = 0.05;      % mallado más fino para mejor tracking

% Weights 
controlEffortWeight  = 1.0;   % moderate 
statesWeight   = 5.0;   % global states tracking weight

% Optional reserves 
addSmallReserves     = true;
reserveTorque        = 100;    % [Nm]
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
track.setName('seated_muscle_driven_tracking');
track.setModel(mp);

% Aplica la referencia y configuración de tracking
track.setStatesReference(tp);
track.set_allow_unused_references(true);
track.set_track_reference_position_derivatives(true);
track.set_apply_tracked_states_to_guess(true);
track.set_markers_global_tracking_weight(statesWeight);

[t0, tf] = parseTimeRangeFromMot(tmpStatesFile);

% Fija tiempos explícitamente 
track.set_initial_time(t0);
track.set_final_time(tf);
track.set_mesh_interval(meshInterval);

% Initialize a study to customize beyond MocoTrack's interface.
study   = track.initialize();
problem = study.updProblem();

effort = MocoControlGoal.safeDownCast(problem.updGoal('control_effort'));
effort.setWeight(controlEffortWeight);

%% ------------------- Goals (effort), actuator-only weighting -------------

% Penalize only Actuators (skip contact forces).
modelForWeights = mp.process();
modelForWeights.initSystem();
forceSet = modelForWeights.getForceSet();

fprintf('--- Weighting selected actuators (skipping contact forces) ---\n');
nWeighted = 0; nSkipped = 0;
for i = 0:forceSet.getSize()-1
    f        = forceSet.get(i);
    classStr = char(f.getConcreteClassName());
    pathStr  = char(f.getAbsolutePathString());
    isActuator = contains(classStr, 'Actuator') || contains(classStr, 'Muscle');
    if ~isActuator, continue; end

    if contains(lower(pathStr), 'pelvis') || contains(lower(pathStr), 'residual') || contains(lower(pathStr), 'reserve')
        try
            effort.setWeightForControl(pathStr, 30);
            nWeighted = nWeighted + 1;
            fprintf('  + %s (class=%s)\n', pathStr, classStr);
        catch ME
            nSkipped = nSkipped + 1;
            fprintf('  ~ skipped (not a control?): %s [%s]\n', pathStr, ME.message);
        end
    end
end
fprintf('Summary: weighted=%d, skipped=%d\n', nWeighted, nSkipped);
fprintf('--------------------------------------------------------------\n');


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
solver.set_optim_convergence_tolerance(5e-2);
solver.set_optim_constraint_tolerance(5e-2);
solver.set_verbosity(2);  % 0=quiet, 2=progress

solution = study.solve();

%% ------------------- Save solution and controls --------------------------
solutionFile = 'Seated_MocoTrack_solution.sto';
solution.write(solutionFile);

fprintf('Saved solution:    %s\n', solutionFile);

%% Controls

% Obtener controles y nombres
controlsMat  = solution.getControlsTrajectoryMat();  % matriz [time x nControls]
controlNames = solution.getControlNames();           % lista de nombres
timeVec      = solution.getTimeMat();               % vector de tiempo

% Convertir a tabla de MATLAB
nControls = size(controlsMat,2);
varNames = cell(1,nControls+1);
varNames{1} = 'time';

for i = 0:nControls-1
    varNames{i+2} = char(controlNames.get(i));
end

% Crear tabla con columna de tiempo + columnas de controles
T = array2table([timeVec, controlsMat], 'VariableNames', varNames);

% Guardar como .mat
save('Muscle_driven_control.mat', 'T');

fprintf('Controls saved as MATLAB table in Seated_MocoTrack_controls.mat\n');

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

function setStateInfoByName(problem, model, coordBaseName, lowerBound, upperBound)
    cs = model.getCoordinateSet();
    found = false;
    for i = 0:cs.getSize()-1
        cpath = char(cs.get(i).getAbsolutePathString()); % /jointset/.../coord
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