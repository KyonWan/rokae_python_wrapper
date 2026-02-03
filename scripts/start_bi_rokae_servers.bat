@echo off
REM 同时启动左右两个Rokae服务器
REM 注意：需要在两个不同的命令行窗口中运行，或者使用后台进程

echo 启动左臂服务器（端口5000，ZMQ端口5555）...
start "Rokae Left Arm Server" cmd /k "python -m rokae_python_wrapper.rokae_server --robot_ip=192.168.21.10 --host_ip=192.168.21.1 --port=5000 --zmq_port=5555 --zmq_transport=ipc --joint_num=7 --end_effector=linkerhand_v10"

timeout /t 2 /nobreak >nul

echo 启动右臂服务器（端口5001，ZMQ端口5556）...
start "Rokae Right Arm Server" cmd /k "python -m rokae_python_wrapper.rokae_server --robot_ip=192.168.21.11 --host_ip=192.168.21.1 --port=5001 --zmq_port=5556 --zmq_transport=ipc --joint_num=7 --end_effector=linkerhand_v10"

echo.
echo 两个服务器已启动，请查看新打开的窗口。
echo 按任意键退出此窗口（服务器将继续运行）...
pause >nul
