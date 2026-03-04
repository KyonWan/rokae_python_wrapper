#!/bin/bash
# 启动左臂Rokae服务器
# 机器人IP: 192.168.71.161, 主机IP: 192.168.71.230, 端口: 5000

python -m rokae_python_wrapper.rokae_zmq_server \
    --robot_ip=192.168.71.161 \
    --host_ip=192.168.71.254 \
    --zmq_port=5555 \
    --zmq_transport=ipc \
    --joint_num=7 \
    --end_effector=linkerhand_v10 \
    --q_drag="0,65,-90,70,0,0,0" \
    --gripper_slave_addr=0x28 \
    --tool_ref_pos="0,0,0,0,0,0" \
    --tool_end_pos="0,0,0,0,0,0"
