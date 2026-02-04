#!/bin/bash
# 启动左臂Rokae服务器
# 机器人IP: 192.168.71.161, 主机IP: 192.168.71.230, 端口: 5000

python -m rokae_python_wrapper.rokae_server \
    --robot_ip=10.0.3.129 \
    --host_ip=10.0.40.88 \
    --port=5000 \
    --zmq_port=5555 \
    --zmq_transport=ipc \
    --joint_num=7 \
    --end_effector=none
