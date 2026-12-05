% 复制为 evids_local_config.m 并按本机安装填写。模型会自动读取副本。
env.PythonExe = '';     % 64 位 Python 3.7 的 python.exe 完整路径
env.CarlaEgg = '';      % CARLA 0.9.11 客户端 egg，已安装客户端时可留空
env.CarlaExe = '';      % CarlaUE4.exe 完整路径，AutoStartCarla=false 时可留空
env.CarSimSolvers = ''; % 包含 Solver_SF.slx 或 Solver_SF.mdl 的目录
env.CarlaHost = 'localhost';
env.CarlaPort = 2000;
env.AutoStartCarla = true;
env.StopTime = 5;       % 仿真时长，单位秒
