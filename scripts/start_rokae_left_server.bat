@echo off
REM 启动左臂Rokae服务器
REM 机器人IP: 192.168.21.10, 主机IP: 192.168.21.1, 端口: 5000

python -m rokae_python_wrapper.rokae_server ^
    --robot_ip=192.168.21.10 ^
    --host_ip=192.168.21.1 ^
    --port=5000 ^
    --joint_num=7 ^
    --end_effector=linkerhand_v10

pause
