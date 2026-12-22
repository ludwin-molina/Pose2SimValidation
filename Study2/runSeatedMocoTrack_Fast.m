
function runSeatedMocoTrack_Fast()
% -------------------------------------------------------------------------
% Seated MocoTrack (FAST): simulación más rápida
% - Conversión robusta deg→rad (tab-delimited)
% - TableProcessor + low-pass filter (6 Hz)
% - Effort sólo en actuadores (omite fuerzas de contacto)
% - Bounds de postura sentada + velocidades + activaciones
% - Malla ligeramente más gruesa para reducir el tamaño del problema
% - Guess inicial desde los bounds y tracking sin derivadas (menos restricciones)
% - Tolerancias y max iter orientados a terminar antes
%
% Outputs:
%   - Seated_MocoTrack_solution.sto
%   - Seated_MocoTrack_controls.sto
%   - Seated_MocoTrack_report.pdf
% -------------------------------------------------------------------------

import org.opensim.modeling.*;

%% ------------------- User-configurable inputs ----------------------------
modelFile            = 'Individual_Seated.osim';  % seated model
statesReferenceMot   = 'Trial_1.mot';             % known kinematics
ensureRadians        = true;                      % convert if inDegrees=yes

% Para llegar antes al final: malla un poco más gruesa
meshInterval         = 0.025;                     % ↑ (reduce tamaño del NLP)

lpCutoffHz           = 6;                         % low-pass (Hz)

% Weights (más laxos para acelerar):
statesGlobalWeight   = 0.15;                      % ↓ tracking un poco más suave
controlEffortWeight  = 0.50;                      % ↓ para no "pelear" tanto con reservas

% Reservas pequeñas para ayudar factibilidad (sin bloquear progreso)
addSmallReserves     = true;
reserveTorque        = 20;                        % [Nm] ↓ respecto a 25
reserveExponent      = 1.0;

%% ------------------- Build ModelProcessor (muscles) ----------------------
mp = ModelProcessor(modelFile);
mp.append(ModOpIgnoreTendonCompliance());
mp.append(ModOpReplaceMusclesWithDeGrooteFregly2016());
mp.append(ModOpIgnorePassiveFiberForcesDGF());
mp.append(ModOpScaleActiveFiberForceCurveWidthDGF(1.5));
if addSmallReserves
    mp.append(ModOpAddReserves(reserveTorque, reserveExponent));
end

%% ------------------- Prepare states reference (TableProcessor) -----------
if ensureRadians
    tmpStatesFile = convertMotToRadiansIfNeeded_TabSafe(statesReferenceMot);
else
    tmpStatesFile = statesReferenceMot;
end

tp = TableProcessor(tmpStatesFile);
tp.append(TabOpLowPassFilter(lpCutoffHz));

%% ------------------- Configure MocoTrack --------------------------------
track = MocoTrack();
track.setName('seated_muscle_driven_tracking_fast');
track.setModel(mp);

track.setStatesReference(tp);
track.set_states_global_tracking_weight(statesGlobalWeight);
track.set_allow_unused_references(true);

% Para acabar antes: no rastrear derivadas de posición (menos restricciones)
track.set_track_reference_position_derivatives(false);

% Usar referencia para construir el guess y aplicar bounds como punto de partida
track.set_apply_tracked_states_to_guess(true);

[t0, tf] = parseTimeRangeFromMot(tmpStatesFile);
track.set_initial_time(t0 + 0.2);
track.set_final_time(tf - 0.2);
track.set_mesh_interval(meshInterval);   % malla más gruesa => NLP más pequeño

% Inicializar estudio y problema
study   = track.initialize();
problem = study.updProblem();

% Guess rápido: partir de bounds (menos iteraciones para factibilidad)
%study.setGuess('bounds');

%% ------------------- Goals: control effort (solo actuadores) -------------
effort = MocoControlGoal.safeDownCast(problem.updGoal('control_effort'));
effort.setWeight(controlEffortWeight);

% Penalizar sólo Actuadores, omitir contacto; reservas/pelvis un poco más caras
modelForWeights = mp.process();
modelForWeights.initSystem();
forceSet = modelForWeights.getForceSet();

fprintf('--- Weighting selected actuators (skipping contact forces) ---\n');
for i = 0:forceSet.getSize()-1
    f        = forceSet.get(i);
    classStr = char(f.getConcreteClassName());
    pathStr  = char(f.getAbsolutePathString());
    isActuator = contains(classStr, 'Actuator') || contains(classStr, 'Muscle');
    if ~isActuator, continue; end
    if contains(lower(pathStr), 'pelvis') || contains(lower(pathStr), 'residual') || contains(lower(pathStr), 'reserve')
        try
            effort.setWeightForControl(pathStr, 8);  % ↓ un poco para facilitar factibilidad
            fprintf('  + %s (class=%s)\n', pathStr, classStr);
        catch ME
            fprintf('  ~ skipped (not a control?): %s [%s]\n', pathStr, ME.message);
        end
    end
end
fprintf('--------------------------------------------------------------\n');

%% ------------------- Bounds: postura, velocidades y activaciones --------
mForBounds = mp.process(); 
mForBounds.initSystem();

% Pelvis rotaciones cerca de neutro
setStateInfoByName(problem, mForBounds, 'pelvis_tilt',     -5*pi/180,  5*pi/180);
setStateInfoByName(problem, mForBounds, 'pelvis_list',     -5*pi/180,  5*pi/180);
setStateInfoByName(problem, mForBounds, 'pelvis_rotation', -5*pi/180,  5*pi/180);

% Pelvis traslaciones
setStateInfoByName(problem, mForBounds, 'pelvis_ty', 0.100, 0.125);  % ↓ rango vertical
setStateInfoByName(problem, mForBounds, 'pelvis_tx', -0.10, 0.10);
setStateInfoByName(problem, mForBounds, 'pelvis_tz', -0.10, 0.10);

% Caderas (~90° ±10°)
setStateInfoByName(problem, mForBounds, 'hip_flexion_r',  80*pi/180, 100*pi/180);
setStateInfoByName(problem, mForBounds, 'hip_flexion_l',  80*pi/180, 100*pi/180);

% Rodilla: derecha extiende; izquierda permanece flexionada
setStateInfoByName(problem, mForBounds, 'knee_angle_r', -100*pi/180,  10*pi/180);
setStateInfoByName(problem, mForBounds, 'knee_angle_l', -100*pi/180, -80*pi/180);

% Tobillos cerca de neutro (rango más estrecho)
setStateInfoByName(problem, mForBounds, 'ankle_angle_r',  -5*pi/180,  5*pi/180);
setStateInfoByName(problem, mForBounds, 'ankle_angle_l',  -5*pi/180,  5*pi/180);

% --- Velocidades (acotan derivadas, estabilizan factibilidad) ---
setSpeedInfoByName(problem, mForBounds, 'pelvis_tx', [-0.2, 0.2]);
setSpeedInfoByName(problem, mForBounds, 'pelvis_ty', [-0.2, 0.2]);
setSpeedInfoByName(problem, mForBounds, 'pelvis_tz', [-0.2, 0.2]);

setSpeedInfoByName(problem, mForBounds, 'knee_angle_r', [-4.0, 4.0]);  % rad/s aprox
setSpeedInfoByName(problem, mForBounds, 'knee_angle_l', [-4.0, 4.0]);

% --- Activaciones musculares [0,1] ---
addMuscleActivationBounds(problem, mForBounds, [0, 1]);

%% ------------------- Solver settings (rápido) ----------------------------
solver = MocoCasADiSolver.safeDownCast(study.updSolver());

% Menos verboso (evita overhead de log)
solver.set_verbosity(1);

% Tolerancias algo más laxas para terminar antes
solver.set_optim_convergence_tolerance(2e-3);
solver.set_optim_constraint_tolerance(2e-3);

% Limitar iteraciones para acortar tiempo
solver.set_optim_max_iterations(500);

% Opciones Ipopt (si tu wrapper las soporta)
try
    solver.set_ipopt_option('mu_strategy', 'adaptive');    % mejor line-search/barrier
    solver.set_ipopt_option('acceptable_tol', 5e-3);       % criterio de parada aceptable
    solver.set_ipopt_option('acceptable_iter', 8);         % parar si se mantiene aceptable
    solver.set_ipopt_option('print_level', 4);             % log moderado
    % Si dispones de MA57/Pardiso, cámbialo para más rapidez:
    solver.set_ipopt_option('linear_solver', 'ma57');     % o 'pardiso'
catch
    % Silencioso si no está disponible en tu versión
end

%% ------------------- Solve and visualize --------------------------------
solution = study.solve();
study.visualize(solution);

%% ------------------- Save solution and controls --------------------------
solutionFile = 'Seated_MocoTrack_solution.sto';
solution.write(solutionFile);

controlsTable = solution.getControlsTable();
controlsFile  = 'Seated_MocoTrack_controls.sto';
STOFileAdapter.write(controlsTable, controlsFile);

fprintf('Saved solution:    %s\n', solutionFile);
fprintf('Saved excitations: %s\n', controlsFile);

%% ------------------- Report (PDF) ----------------------------------------
report = osimMocoTrajectoryReport(modelForWeights, solutionFile);
pdfPath = report.generate();
try
    open(pdfPath);
catch
    fprintf('Trajectory report written to: %s\n', pdfPath);
end

end % runSeatedMocoTrack_Fast


%% =========================================================================
% Helper: set bounds para un Coordinate por su nombre base (aplica '/value')
% =========================================================================
function setStateInfoByName(problem, model, coordBaseName, lowerBound, upperBound)
    cs = model.getCoordinateSet();
    found = false;
    for i = 0:cs.getSize()-1
        cpath = char(cs.get(i).getAbsolutePathString()); % e.g., /jointset/groundPelvis/pelvis_tx
        if endsWith(cpath, ['/' coordBaseName])
            problem.setStateInfo([cpath '/value'], [lowerBound, upperBound]);
            found = true;
            break;
        end
    end
    if ~found
        fprintf('WARN: coordinate "%s" not found in model (value bounds not set).\n', coordBaseName);
    end
end

%% =========================================================================
% Helper: set bounds de velocidad para un Coordinate por su nombre base
% =========================================================================
function setSpeedInfoByName(problem, model, coordBaseName, speedBounds)
    cs = model.getCoordinateSet();
    found = false;
    for i = 0:cs.getSize()-1
        cpath = char(cs.get(i).getAbsolutePathString());
        if endsWith(cpath, ['/' coordBaseName])
            problem.setStateInfo([cpath '/speed'], speedBounds);
            found = true;
            break;
        end
    end
    if ~found
        fprintf('WARN: coordinate "%s" not found in model (speed bounds not set).\n', coordBaseName);
    end
end

%% =========================================================================
% Helper: Activaciones musculares [low, high] para todos los músculos
% =========================================================================
function addMuscleActivationBounds(problem, model, bounds)
    fs = model.getForceSet();
    nMuscle = 0;
    for i = 0:fs.getSize()-1
        f = fs.get(i);
        classStr = char(f.getConcreteClassName());
        if contains(classStr, 'Muscle')
            mpath = char(f.getAbsolutePathString()); % /forceset/<muscle_name>
            try
                problem.setStateInfo([mpath '/activation'], bounds);
                nMuscle = nMuscle + 1;
            catch ME
                fprintf('WARN: cannot set activation bounds for %s: %s\n', mpath, ME.message);
            end
        end
    end
    fprintf('Activation bounds set for %d muscles.\n', nMuscle);
end

%% =========================================================================
% Helper: Degrees→radians converter para .mot/.sto (tab-delimited, header-safe)
% =========================================================================
function outFile = convertMotToRadiansIfNeeded_TabSafe(inFile)
    if ~isfile(inFile), error('States file not found: %s', inFile); end
    txt = fileread(inFile);

    hasDegrees = contains(lower(txt), 'indegrees=yes');
    if ~hasDegrees
        outFile = inFile;
        return;
    end

    % Split y localizar 'endheader'
    lines = regexp(txt, '\r\n|\n|\r', 'split');
    headerEndIdx = 0;
    for i = 1:numel(lines)
        if startsWith(strtrim(lines{i}), 'endheader', 'IgnoreCase', true)
            headerEndIdx = i; break;
        end
    end
    if headerEndIdx == 0, error('Cannot find "endheader" in %s.', inFile); end

    % Column labels (línea inmediatamente después del header)
    colLabels = regexp(strtrim(lines{headerEndIdx+1}), '[^\t ]+', 'match');
    if isempty(colLabels), error('No column labels found.'); end
    if ~strcmpi(colLabels{1}, 'time')
        warning('First column is not "time" (%s). Proceeding.', colLabels{1});
    end
    nCols = numel(colLabels);

    % Convertir filas de datos (acepta científico)
    dataLines = lines(headerEndIdx+2:end);
    convertedRows = {};
    nRows = 0;
    for r = 1:numel(dataLines)
        rowStr = strtrim(dataLines{r});
        if rowStr == "", continue; end
        toks = regexp(rowStr, '[^\t ]+', 'match');
        vals = str2double(toks);
        if numel(vals) ~= nCols || any(isnan(vals)), continue; end
        vals(2:end) = vals(2:end) * (pi/180);
        nRows = nRows + 1;
        convertedRows{nRows} = sprintf(['%.8f', repmat('\t%.8f', 1, nCols-1)], vals);
    end

    % Actualizar header: inDegrees, nColumns, nRows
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

    % Escribir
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
% Helper: Parse [t0, tf] desde .mot/.sto
% =========================================================================
function [t0, tf] = parseTimeRangeFromMot(inFile)
    txt = fileread(inFile);
    lines = regexp(txt, '\r\n|\n|\r', 'split');

    % Buscar endheader
    headerEndIdx = 0;
    for i = 1:numel(lines)
        if startsWith(strtrim(lines{i}), 'endheader', 'IgnoreCase', true)
            headerEndIdx = i; break;
        end
    end
    if headerEndIdx == 0, error('Cannot find "endheader" in %s.', inFile); end

    % Data lines
    dataLines = lines(headerEndIdx+2:end);
    times = [];
    for r = 1:numel(dataLines)
        rowStr = strtrim(dataLines{r});
        if rowStr == "", continue; end
        toks = regexp(rowStr, '[^\t ]+', 'match');
        if isempty(toks), continue; end
        t = str2double(toks{1});
        if ~isnan(t), times(end+1) = t; end %#ok<AGROW>
    end
    if isempty(times), error('No numeric time values found in %s.', inFile); end
    t0 = times(1);
    tf = times(end);
end
