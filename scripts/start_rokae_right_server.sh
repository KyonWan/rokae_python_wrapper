#!/bin/bash
# 启动右臂Rokae服务器
# 机器人IP: 192.168.71.160, 主机IP: 192.168.71.230, 端口: 5001

python -m rokae_python_wrapper.rokae_server \
    --robot_ip=10.0.3.128 \
    --host_ip=10.0.40.88 \
    --port=5001 \
    --zmq_port=5556 \
    --zmq_transport=ipc \
    --joint_num=7 \
    --end_effector=none
