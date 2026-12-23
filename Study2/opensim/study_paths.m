function paths = study_paths()
% Paths for the seated knee-flexion OpenSim and EMG analysis.

opensimDir = fileparts(mfilename('fullpath'));
studyDir = fileparts(opensimDir);
repoDir = fileparts(studyDir);

paths.repo = repoDir;
paths.study = studyDir;
paths.opensim = opensimDir;
paths.work = fullfile(studyDir, 'work');
paths.results = fullfile(studyDir, 'results');
paths.opensimMatlab = fullfile(getenv('USERPROFILE'), 'Documents', 'OpenSim', '4.5', 'Code', 'Matlab');
paths.python = firstExisting({
    fullfile(studyDir, '.venv', 'Scripts', 'python.exe')
    fullfile(repoDir, 'Study1', '.venv', 'Scripts', 'python.exe')
    });
paths.dataRoot = resolveDataRoot(studyDir, repoDir);
paths.emgFile = fullfile(paths.dataRoot, 'emg', 'right_knee_flexion.asc');
paths.muscles = {
    'vastus_medialis', 'vas_med_r'
    'vastus_lateralis', 'vas_lat_r'
    'rectus_femoris', 'rect_fem_r'
    'biceps_femoris', 'bifemlh_r'
    };
end

function dataRoot = resolveDataRoot(studyDir, repoDir)
localFile = fullfile(studyDir, 'data_root.local');
if isfile(localFile)
    lines = strtrim(splitlines(fileread(localFile)));
    lines = lines(strlength(lines) > 0);
    if isempty(lines)
        error('%s is empty.', localFile);
    end
    dataRoot = char(lines(1));
    if ~isfolder(dataRoot)
        error('%s points to a folder that does not exist: %s', localFile, dataRoot);
    end
    return
end
dataRoot = fullfile(studyDir, 'Data');
if ~isfolder(dataRoot)
    error('Study2 data were not found. Place them in Study2/Data or set Study2/data_root.local.');
end
end

function path = firstExisting(candidates)
path = '';
for i = 1:numel(candidates)
    if isfile(candidates{i})
        path = candidates{i};
        return
    end
end
end
