
function runSeatedMocoTrack_TorqueDriven()
% -------------------------------------------------------------------------
% Torque-driven seated MocoTrack with internal chair contacts (Hunt–Crossley)
% - No añade ExternalLoads: usa los contactos del modelo (SmoothSphereHalfSpaceForce)
% - Elimina músculos y usa CoordinateActuators (reservas) para cada DOF
% - Rastrea estados desde .mot (o marcadores desde .trc, ver sección opcional)
% - Exporta torques (controles) y fuerzas de contacto; devuelve ambos en memoria
%
% Returns:
%   torquesTbl         : controles (torques por coordenada) como struct o TimeSeriesTable
%   contactForcesTbl   : fuerzas/momentos de contacto en ground como struct o TimeSeriesTable
%
% Files escritos:
%   - Seated_TorqueDriven_solution.sto
%   - Seated_TorqueDriven_controls.sto
%   - Seated_TorqueDriven_contact_forces.sto
%   - Seated_TorqueDriven_report.pdf
% -------------------------------------------------------------------------

import org.opensim.modeling.*;

%% ================= USER INPUTS ==========================================
modelFile          = 'Individual_Seated.osim';  % tu modelo con contactos silla-ground
statesReferenceMot = 'Trial_1.mot';             % trayectoria de estados (radianes idealmente)

ensureRadians  = true;     % convierte si tu .mot está en grados
meshInterval   = 0.05;
% lpCutoffHz   = 6;        % si luego deseas filtrar estados

statesWeight   = 10.0;      % peso global de tracking de estados
effortWeight   = 1.0;     % penalización de esfuerzo de control

reserveTorque   = 100;     % Nm (capacidad máxima de actuadores de reserva)
reserveExponent = 1.0;     % exponente del costo de esfuerzo

%% ================= STATES REFERENCE =====================================
tmpStatesFile = statesReferenceMot;
if ensureRadians
    if exist('convertMotToRadiansIfNeeded_TabSafe', 'file')
        tmpStatesFile = convertMotToRadiansIfNeeded_TabSafe(statesReferenceMot);
    else
        warning(['No se encontró convertMotToRadiansIfNeeded_TabSafe. ' ...
                 'Se usará el .mot tal cual. Asegúrate de que está en radianes ' ...
                 'y que las columnas se llaman *.value/*.speed si procede.']);
    end
end

tp = TableProcessor(tmpStatesFile);
% Si quieres filtrar:
% tp.append(TabOpLowPassFilter(lpCutoffHz));

%% ================= MODEL PROCESSOR (TORQUE DRIVEN) ======================
mp = ModelProcessor(modelFile);
mp.append(ModOpRemoveMuscles());
mp.append(ModOpAddReserves(reserveTorque, reserveExponent));

%% ================= MOCO TRACK (STATE TRACKING) ==========================
track = MocoTrack();
track.setName('seated_torque_driven_tracking');
track.setModel(mp);

% Referencia de estados (.mot)
track.setStatesReference(tp);
track.set_states_global_tracking_weight(statesWeight);
track.set_allow_unused_references(true);                 % p.ej., si hay estados extra
track.set_track_reference_position_derivatives(true);    % trackea velocidades si están
track.set_apply_tracked_states_to_guess(true);           % buena inicialización

% Deja que Moco infiera t0/tf del .mot; si lo prefieres, fija manualmente:
% track.set_initial_time( ... );
% track.set_final_time( ... );

track.set_mesh_interval(meshInterval);

%% ================= INITIALIZE STUDY =====================================
study   = track.initialize();

problem = study.updProblem();

% Inspeccionar metas (goals) realmente presentes
nGoals = problem.getNumGoals();
fprintf('Moco problem goals (%d):\n', nGoals);
for i = 0:nGoals-1
    gi = problem.getGoal(i);
    fprintf('  - %s  (name="%s")\n', char(gi.getConcreteClassName()), char(gi.getName()));
end

% Exporta el estudio para inspección: abre y busca <MocoStateTrackingGoal>
study.print('dbg_seated.omoco');


% Control effort
effort = MocoControlGoal.safeDownCast(problem.updGoal('control_effort'));
effort.setWeight(effortWeight);

%% ================= BOUNDS (SEATED TASK, AJUSTA A TU TRIAL) ==============
modelBounds = mp.process();
modelBounds.initSystem();

% Pelvis rotations (cercanas a neutro)
setStateInfoByName(problem, modelBounds, 'pelvis_tilt',     -5*pi/180,  5*pi/180);
setStateInfoByName(problem, modelBounds, 'pelvis_list',     -5*pi/180,  5*pi/180);
setStateInfoByName(problem, modelBounds, 'pelvis_rotation', -5*pi/180,  5*pi/180);

% Pelvis translations (asiento)
setStateInfoByName(problem, modelBounds, 'pelvis_ty', 0.10, 0.20);
setStateInfoByName(problem, modelBounds, 'pelvis_tx', -0.05, 0.05);
setStateInfoByName(problem, modelBounds, 'pelvis_tz', -0.05, 0.05);

% Caderas (~90° flexión)
setStateInfoByName(problem, modelBounds, 'hip_flexion_r', 80*pi/180, 100*pi/180);
setStateInfoByName(problem, modelBounds, 'hip_flexion_l', 80*pi/180, 100*pi/180);

% Rodillas: derecha se extiende, izquierda fija flexionada
%setStateInfoByName(problem, modelBounds, 'knee_angle_r', -100*pi/180, 10*pi/180);
setStateInfoByName(problem, modelBounds, 'knee_angle_l', -100*pi/180, -80*pi/180);

% Tobillos cercanos a neutro
setStateInfoByName(problem, modelBounds, 'ankle_angle_r', -5*pi/180, 5*pi/180);
setStateInfoByName(problem, modelBounds, 'ankle_angle_l', -5*pi/180, 5*pi/180);

% Lumbar
setStateInfoByName(problem, modelBounds, 'lumbar_extension', -5*pi/180, 5*pi/180);
setStateInfoByName(problem, modelBounds, 'lumbar_bending', -5*pi/180, 5*pi/180);
setStateInfoByName(problem, modelBounds, 'lumbar_rotation', -5*pi/180, 5*pi/180);

%% ================= SOLVER ===============================================
solver = MocoCasADiSolver.safeDownCast(study.updSolver());
solver.set_optim_convergence_tolerance(0.5e-2);
solver.set_optim_constraint_tolerance(0.5e-2);
solver.set_optim_max_iterations(100);
solver.set_verbosity(2);

solution = study.solve();

%% ================= SAVE RESULTS =========================================
solutionFile = 'Seated_TorqueDriven_solution.sto';
solution.write(solutionFile);

%% ================= EXPORT CONTACT FORCES =================================
% Construye tabla de fuerzas/momentos externos (ground) a partir de los
% contactos Hunt–Crossley (SmoothSphereHalfSpaceForce) del modelo.
%modelOut = mp.process();
%modelOut.initSystem();

%contactForcesTable = opensimMocoUtilities.createExternalLoadsTableForGait( ...
                        %modelOut, solution);

%contactForcesSto = 'Seated_TorqueDriven_contact_forces.sto';
%STOFileAdapter.write(contactForcesTable, contactForcesSto);

%fprintf('Contact forces exported: %s\n', contactForcesSto);

%% ================= REPORT ===============================================
%report = osimMocoTrajectoryReport(modelOut, solutionFile);
%pdfPath = report.generate();
%try
 %   open(pdfPath);
%catch
 %   fprintf('Report saved at: %s\n', char(pdfPath));
%end

end

%% =========================================================================
% Helper: Degrees→radians converter for .mot/.sto (tab-delimited, header-safe)
% - Detects 'inDegrees=yes' in header; if so, multiplies non-time columns.
% - Preserves header; updates inDegrees, nColumns, nRows; writes with tabs.
% =========================================================================

function outFile = convertMotToRadiansIfNeeded_TabSafe(inFile)
% Convierte grados -> radianes en un .mot/.sto, EXCEPTO translaciones de pelvis (m)
% Maneja columnas 'coordinate/value' y 'coordinate/speed' de OpenSim/Moco.

    if ~isfile(inFile), error('States file not found: %s', inFile); end
    txt = fileread(inFile);

    % ¿El archivo está en grados?
    hasDegrees = contains(lower(txt), 'indegrees=yes');
    if ~hasDegrees
        outFile = inFile;
        return;
    end

    % Partir líneas y hallar 'endheader'
    lines = regexp(txt, '\r\n|\n|\r', 'split');
    headerEndIdx = 0;
    for i = 1:numel(lines)
        if startsWith(strtrim(lines{i}), 'endheader', 'IgnoreCase', true)
            headerEndIdx = i; break;
        end
    end
    if headerEndIdx == 0, error('Cannot find "endheader" in %s.', inFile); end

    % Etiquetas de columna (línea inmediatamente después del header)
    colLabelsLine = strtrim(lines{headerEndIdx+1});
    % Permitir espacios y/o tabs; quitar duplicados vacíos
    rawLabels = regexp(colLabelsLine, '\s+', 'split');
    colLabels = rawLabels(~cellfun(@isempty, rawLabels));
    if isempty(colLabels), error('No column labels found.'); end
    nCols = numel(colLabels);

    % Primera columna debería ser 'time' (no imprescindible, pero avisamos)
    if ~strcmpi(colLabels{1}, 'time')
        warning('First column is not "time" (%s). Proceeding.', colLabels{1});
    end

    % --- Detectar qué columnas convertir ---
    % Regla: convertir ángulos (value/speed) excepto translaciones pelvis tx,ty,tz.
    % Nombres típicos: 'pelvis_tx/value', 'hip_flexion_r/value', etc.
    isConvertible = false(1, nCols);

    % Coordenadas de traslación de pelvis (en metros): NO convertir ni value ni speed.
    pelvisTransBases = {'pelvis_tx','pelvis_ty','pelvis_tz'};

    % Función para saber si un label corresponde a translación de pelvis
    function tf = isPelvisTranslationLabel(lbl)
        % Acepta 'pelvis_tx', 'pelvis_tx/value', 'pelvis_tx/speed'
        pathParts = regexp(lbl, '/', 'split');
        base = pathParts{1};
        tf = any(strcmp(base, pelvisTransBases));
    end

    % Marcamos columnas convertibles (ángulos: TODO menos pelvis translaciones y 'time')
    for c = 1:nCols
        lbl = colLabels{c};
        if c == 1 && strcmpi(lbl, 'time')
            isConvertible(c) = false;  % tiempo nunca se convierte
            continue;
        end
        if isPelvisTranslationLabel(lbl)
            isConvertible(c) = false;  % metros: NO convertir
            continue;
        end
        % Si no es translación de pelvis y no es 'time', lo consideramos angular
        % (por ejemplo hip_flexion_r/value, knee_angle_r/speed, etc.)
        % También cubre columnas simples sin sufijo (p.ej. legacy .mot de IK)
        isConvertible(c) = true;
    end

    % --- Convertir filas de datos ---
    dataLines = lines(headerEndIdx+2:end);
    convertedRows = {};
    nRows = 0;

    for r = 1:numel(dataLines)
        rowStr = strtrim(dataLines{r});
        if rowStr == "", continue; end
        % Permitir espacios o tabs como separador
        valsStr = regexp(rowStr, '\s+', 'split');
        valsStr = valsStr(~cellfun(@isempty, valsStr));

        if numel(valsStr) ~= nCols
            % Si la fila no coincide en número de columnas, la ignoramos con aviso.
            % (Podría ser una línea en blanco o comentario)
            continue;
        end

        vals = str2double(valsStr);
        if any(isnan(vals)), continue; end

        % Aplicar conversión grados->radianes SOLO en columnas marcadas.
        for c = 1:nCols
            if isConvertible(c)
                vals(c) = vals(c) * (pi/180);
            end
        end

        nRows = nRows + 1;
        % Construir línea con tabuladores, precisión fija
        fmt = ['%.8f', repmat('\t%.8f', 1, nCols-1)];
        convertedRows{nRows} = sprintf(fmt, vals);
    end

    if nRows == 0
        error('No valid numeric data rows found in %s.', inFile);
    end

    % --- Actualizar header: inDegrees, nColumns, nRows ---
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

    % --- Escribir salida ---
    [p, n, ~] = fileparts(inFile);
    outFile = fullfile(p, [n '_radians.sto']);
    fid = fopen(outFile, 'w');
    if fid == -1, error('Cannot open output file: %s', outFile); end

    % Header original (hasta endheader)
    for i = 1:headerEndIdx
        fprintf(fid, '%s\n', lines{i});
    end
    % Etiquetas de columna
    fprintf(fid, '%s\n', strjoin(colLabels, '\t'));
    % Filas convertidas
    for r = 1:nRows
        fprintf(fid, '%s\n', convertedRows{r});
    end
    fclose(fid);

    fprintf('Converted degrees→radians (angular only): %s -> %s\n', inFile, outFile);
end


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
        fprintf('WARN: coordinate "%s" not found in model (bounds not set).\n', coordBaseName);
    end
end
