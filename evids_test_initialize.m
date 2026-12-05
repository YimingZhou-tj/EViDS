function evids_test_initialize(modelName, phase)
% 模型自动调用。本机路径与运行参数由同目录的 evids_local_config.m 提供。
if nargin < 2; phase = 'run'; end
phase = validatestring(phase, {'load','run'});
root = fileparts(mfilename('fullpath'));
addpath(root);
if strcmp(phase, 'run')
    % 在读取配置前清除旧目录，避免本次初始化失败后 StopFcn 误写上一轮结果。
    evalin('base', 'clear EVIDS_TEST_RUN_FOLDER');
end
env = readLocalConfig(fullfile(root, 'evids_local_config.m'));
if isempty(env.CarSimSolvers) || ...
        ~(isfile(fullfile(env.CarSimSolvers,'Solver_SF.slx')) || ...
          isfile(fullfile(env.CarSimSolvers,'Solver_SF.mdl')))
    error('EVIDS:CarSimPath', ...
        'Set env.CarSimSolvers in evids_local_config.m to the folder containing Solver_SF.slx or Solver_SF.mdl.');
end
addpath(env.CarSimSolvers);
if isempty(env.PythonExe) || ~isfile(env.PythonExe)
    error('EVIDS:PythonPath', ...
        'Set env.PythonExe in evids_local_config.m to the 64-bit Python 3.7 executable.');
end
if strcmp(phase, 'load')
    % 在System类解析之前选择正确解释器及客户端；此处不连接/启动CARLA世界。
    evids_test_initialize_python(env.PythonExe, env.CarlaEgg);
    return;
end
evids_test_initialize_python(env.PythonExe, env.CarlaEgg);
if env.AutoStartCarla
    if isempty(env.CarlaExe) || ~isfile(env.CarlaExe)
        error('EVIDS:CarlaExePath', ...
            'Set env.CarlaExe or env.AutoStartCarla=false in evids_local_config.m.');
    end
    command = sprintf(['powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%s" ', ...
        '-CarlaExe "%s" -CarlaHost "%s" -CarlaPort %d'], ...
        fullfile(root, 'ensure_carla_for_test.ps1'), env.CarlaExe, env.CarlaHost, env.CarlaPort);
    [status, message] = system(command);
    if status ~= 0; error('EVIDS:CarlaStartup', '%s', message); end
    fprintf('%s', message);
end
% CarSim Send may change StopTime to inf; use the configured duration.
set_param(modelName, 'StopTime', num2str(env.StopTime, 17));
% Preserve the SIMFILE selected by CarSim Send to Simulink; never replace it here.
systemBlock = [modelName '/MATLAB System2'];
if ~ismember(get_param(systemBlock, 'System'), {'EVIDSClosedLoopSensors', 'EVIDSClosedLoopSensorsV2'})
    error('EVIDS:TestClass', 'The independent test class is not selected.');
end
set_param(systemBlock, 'CarlaHost', char(env.CarlaHost), 'CarlaPort', num2str(env.CarlaPort));
stamp = char(datetime('now', 'TimeZone', 'Asia/Shanghai', 'Format', 'yyyyMMdd_HHmmss_SSS'));
runFolder = fullfile(root, 'results', stamp);
mkdir(runFolder);
assignin('base', 'EVIDS_TEST_RUN_FOLDER', runFolder);
blocks = find_system(modelName, 'BlockType', 'ToWorkspace');
for k = 1:numel(blocks)
    name = get_param(blocks{k}, 'VariableName');
    if startsWith(name, 'evids_')
        evalin('base', ['clear ' name]);
    end
end
metadata = struct('Model', modelName, ...
    'ModelFile', get_param(modelName, 'FileName'), ...
    'SimFile', get_param([modelName '/CarSim S-Function'], 'SIMFILE'), ...
    'ConfiguredStopTime', get_param(modelName, 'StopTime'), ...
    'StartTimeChina', char(datetime('now', 'TimeZone', 'Asia/Shanghai')), ...
    'CarlaPort', env.CarlaPort);
save(fullfile(runFolder, 'run_configuration.mat'), 'metadata');
fprintf('EVIDS test output folder: %s\n', runFolder);
end

function env = readLocalConfig(configPath)
if ~isfile(configPath)
    error('EVIDS:LocalConfigMissing', ...
        ['Copy evids_local_config.example.m to evids_local_config.m beside the model. ', ...
         'Set env.PythonExe and env.CarSimSolvers, plus env.CarlaEgg and env.CarlaExe as needed. ', ...
         'Expected configuration: %s'], configPath);
end
env = struct();
run(configPath);
required = {'PythonExe','CarlaEgg','CarlaExe','CarSimSolvers', ...
    'CarlaHost','CarlaPort','AutoStartCarla','StopTime'};
if ~isstruct(env) || ~isscalar(env)
    error('EVIDS:LocalConfigType', 'evids_local_config.m must define a scalar env struct.');
end
missing = required(~isfield(env, required));
if ~isempty(missing)
    error('EVIDS:LocalConfigFields', ...
        'Missing fields in evids_local_config.m: env.%s', strjoin(missing, ', env.'));
end
for k = 1:5
    name = required{k};
    value = env.(name);
    if isstring(value) && isscalar(value) && ~ismissing(value)
        value = char(value);
    end
    if ~ischar(value) || ~(isrow(value) || isempty(value))
        error('EVIDS:LocalConfigType', 'env.%s must be text in evids_local_config.m.', name);
    end
    env.(name) = value;
end
if isempty(strtrim(env.CarlaHost))
    error('EVIDS:LocalConfigType', 'env.CarlaHost must name a CARLA host.');
end
validateattributes(env.CarlaPort, {'numeric'}, {'scalar','integer','>=',1,'<=',65535}, ...
    mfilename, 'env.CarlaPort');
validateattributes(env.AutoStartCarla, {'logical','numeric'}, {'scalar','binary'}, ...
    mfilename, 'env.AutoStartCarla');
validateattributes(env.StopTime, {'numeric'}, {'scalar','real','finite','positive'}, ...
    mfilename, 'env.StopTime');
end
