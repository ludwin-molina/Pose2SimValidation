function run_study(varargin)
% Run Pose2Sim kinematics in Python and the OpenSim/EMG analysis in MATLAB.

skipMoco = any(strcmp(varargin, 'skip-moco'));
skipKinematics = any(strcmp(varargin, 'skip-kinematics'));
forcePose = any(strcmp(varargin, 'force-pose'));

paths = study_paths();
assert(isfolder(paths.opensimMatlab), 'OpenSim MATLAB tools were not found: %s', paths.opensimMatlab);
addpath(paths.opensimMatlab);
addpath(paths.opensim);

if ~skipKinematics
    assert(~isempty(paths.python), 'Python interpreter for Pose2Sim was not found.');
    runPython(paths, 'prepare_session.py');
    poseArgs = 'run_pose2sim.py';
    if forcePose
        poseArgs = 'run_pose2sim.py --force';
    end
    runPython(paths, poseArgs);
end

scale_and_ik();
check_ik();
build_seated_model();
compare_emg('align');
if ~skipMoco
    run_moco_track();
    compare_emg('compare');
end
fprintf('Work: %s\n', paths.work);
fprintf('Results: %s\n', paths.results);
end

function runPython(paths, scriptAndArgs)
script = fullfile(paths.study, 'scripts', scriptAndArgs);
command = sprintf('"%s" %s', paths.python, script);
fprintf('Running %s\n', command);
[status, output] = system(command);
fprintf('%s', output);
if status ~= 0
    error('Python step failed: %s', scriptAndArgs);
end
end
