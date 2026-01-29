@echo off
REM 启动右臂Rokae服务器
REM 机器人IP: 192.168.21.11, 主机IP: 192.168.21.1, 端口: 5001

python -m rokae_python_wrapper.rokae_server ^
    --robot_ip=192.168.21.11 ^
    --host_ip=192.168.21.1 ^
    --port=5001 ^
    --joint_num=7 ^
    --end_effector=linkerhand_v10

pause
