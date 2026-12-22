clear
clc

% -------------------------------------------------------------------------
% Torque-driven seated MocoTrack with internal chair contacts (Hunt–Crossley)
% - No añade ExternalLoads: usa los contactos del modelo (SmoothSphereHalfSpaceForce)
% - Elimina músculos y usa CoordinateActuators (reservas) por DOF
% - Rastrea estados desde .mot/.sto (conversión radianes solo en ángulos)
% - Exporta torques (controles) y fuerzas de contacto; devuelve ambos en memoria
%
% DEVUELVE:
%   torquesTbl        : controles (torques por coordenada) como struct o TimeSeriesTable
%   contactForcesTbl  : fuerzas/momentos de contacto en ground como struct o TimeSeriesTable
%
% ESCRIBE:
%   - Seated_TorqueDriven_solution.sto
%   - Seated_TorqueDriven_controls.sto
%   - (opcional) Seated_TorqueDriven_contact_forces.sto
% -------------------------------------------------------------------------

import org.opensim.modeling.*;

%% ================= USER INPUTS ==========================================
modelFile          = 'Individual_Seated.osim';   % modelo con contactos silla-ground
statesReferenceMot = 'Test1_kinematics.mot';          % trayectoria de estados (idealmente rad)

ensureRadians  = true;       % convierte si tu .mot/.sto está en grados
meshInterval   = 0.025;      % mallado más fino para mejor tracking

% Pesos del objetivo
statesWeight   = 10.0;       % peso tracking (alto para forzar seguimiento)
effortWeight   = 2.0;       % penalización de esfuerzo (baja durante diagnóstico)

% Reservas (CoordinateActuators)
reserveTorque   = 150;       % Nm
reserveExponent = 1.0;

% (opcional) filtro de estados, si tu .mot es ruidoso
% lpCutoffHz   = 6;

%%  Unlock all coordinates
% -------------------------------

for i = 0 : cs.getSize()-1
    
    coord = cs.get(i);
        
        coord.setDefaultLocked(false);
        
end

disp('All coordinates have been unlocked')

%% ================= STATES REFERENCE =====================================
tmpStatesFile = statesReferenceMot;
tp = TableProcessor(tmpStatesFile);

%% ================= MODEL PROCESSOR (TORQUE DRIVEN) ======================
mp = ModelProcessor(modelFile);
mp.append(ModOpRemoveMuscles());
mp.append(ModOpAddReserves(reserveTorque, reserveExponent));

%% ================= TIEMPOS t0 / tf (ROBUSTOS) ===========================
% Lee el rango temporal directamente del archivo de referencia
[t0, tf] = parseTimeRangeFromMot(tmpStatesFile);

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

%% ================= INITIALIZE STUDY & GOALS =============================
study   = track.initialize();
problem = study.updProblem();

% 2) Esfuerzo de control
effort = MocoControlGoal.safeDownCast(problem.updGoal('control_effort'));
effort.setWeight(effortWeight);


%% ================= BOUNDS (SEATED TASK – AJUSTA A TU TRIAL) =============
modelBounds = mp.process();
modelBounds.initSystem();

% Pelvis rotations (cercanas a neutro)
setStateInfoByName(problem, modelBounds, 'pelvis_tilt',     -5*pi/180,  5*pi/180);
setStateInfoByName(problem, modelBounds, 'pelvis_list',     -5*pi/180,  5*pi/180);
setStateInfoByName(problem, modelBounds, 'pelvis_rotation', -5*pi/180,  5*pi/180);

% Pelvis translations (asiento) – AJUSTA si tu trial usa valores distintos
setStateInfoByName(problem, modelBounds, 'pelvis_ty', -0.05, 0.05);
setStateInfoByName(problem, modelBounds, 'pelvis_tx', -0.05, 0.05);
setStateInfoByName(problem, modelBounds, 'pelvis_tz', -0.05, 0.05);

% Caderas (~90° flexión)
setStateInfoByName(problem, modelBounds, 'hip_rotation_r', 80*pi/180, 100*pi/180);
setStateInfoByName(problem, modelBounds, 'hip_rotation_l', 80*pi/180, 100*pi/180);

setStateInfoByName(problem, modelBounds, 'hip_adduction_r', 80*pi/180, 100*pi/180);
setStateInfoByName(problem, modelBounds, 'hip_adduction_l', 80*pi/180, 100*pi/180);


%% ================= SOLVER ===============================================
solver = MocoCasADiSolver.safeDownCast(study.updSolver());
solver.set_optim_convergence_tolerance(1e-2);   % tolerancias moderadas
solver.set_optim_constraint_tolerance(1e-2);
solver.set_optim_max_iterations(150);
solver.set_verbosity(2);

solution = study.solve();

%% ================= SAVE RESULTS =========================================
solutionFile = 'Seated_TorqueDriven_solution.sto';
solution.write(char(solutionFile));   % guarda la trayectoria completa

fprintf('Saved solution:  %s\n', solutionFile);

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
save('Torque_driven_control.mat', 'T');

fprintf('Controls saved as MATLAB table in Seated_MocoTrack_controls.mat\n');


%%
controls = solution.getControlsTrajectoryMat();
controlNames = solution.getControlNames();
    figure(1)
    plot(controls(:,1), 'linewidth', 2)
    xlabel('time (s)')
    title(char(controlNames.get(1-1)))


%%

% =========================================================================
% Helper: Bounds por nombre de coordenada (usa paths absolutos del modelo)
% =========================================================================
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


% =========================================================================
% Helper: Extrae t0/tf del archivo .mot/.sto (línea de etiquetas + datos)
% =========================================================================
function [t0, tf] = parseTimeRangeFromMot(inFile)
    txt = fileread(inFile);
    lines = regexp(txt, '\r\n|\n|\r', 'split');

    % encuentra endheader
    headerEndIdx = 0;
    for i = 1:numel(lines)
        if startsWith(strtrim(lines{i}), 'endheader', 'IgnoreCase', true)
            headerEndIdx = i; break;
        end
    end
    if headerEndIdx == 0, error('Cannot find "endheader" in %s.', inFile); end

    % etiquetas
    colLabelsLine = strtrim(lines{headerEndIdx+1});
    rawLabels = regexp(colLabelsLine, '\s+', 'split');
    colLabels = rawLabels(~cellfun(@isempty, rawLabels));
    if isempty(colLabels), error('No column labels found.'); end

    if ~strcmpi(colLabels{1}, 'time')
        warning('First column is not "time" (%s). Proceeding.', colLabels{1});
    end

    % datos: primer y último tiempo válidos
    t0 = NaN; tf = NaN;
    % primer tiempo
    for r = headerEndIdx+2:numel(lines)
        rowStr = strtrim(lines{r});
        if rowStr == "", continue; end
        valsStr = regexp(rowStr, '\s+', 'split');
        valsStr = valsStr(~cellfun(@isempty, valsStr));
        if isempty(valsStr), continue; end
        t0 = str2double(valsStr{1});
        if ~isnan(t0), break; end
    end
    % último tiempo
    for r = numel(lines):-1:headerEndIdx+2
        rowStr = strtrim(lines{r});
        if rowStr == "", continue; end
        valsStr = regexp(rowStr, '\s+', 'split');
        valsStr = valsStr(~cellfun(@isempty, valsStr));
        if isempty(valsStr), continue; end
        tf = str2double(valsStr{1});
        if ~isnan(tf), break; end
    end

    if isnan(t0) || isnan(tf)
        error('Could not determine time range from %s.', inFile);
    end
end
