#!/bin/bash
# 同时启动左右两个Rokae服务器
# 使用后台进程运行两个服务器

echo "启动左臂服务器（ZMQ端口5555）..."
python -m rokae_python_wrapper.rokae_zmq_server \
    --robot_ip=192.168.71.161 \
    --host_ip=192.168.71.230 \
    --zmq_port=5555 \
    --zmq_transport=ipc \
    --joint_num=7 \
    --end_effector=linkerhand_v10 \
    --q_drag="-70,34,-64,105,50,0,-10" \
    --gripper_slave_addr=0x28 \
    > rokae_left_server.log 2>&1 &

LEFT_PID=$!
echo "左臂服务器已启动，PID: $LEFT_PID"

sleep 2

echo "启动右臂服务器（ZMQ端口5556）..."
python -m rokae_python_wrapper.rokae_zmq_server \
    --robot_ip=192.168.71.160 \
    --host_ip=192.168.71.230 \
    --zmq_port=5556 \
    --zmq_transport=ipc \
    --joint_num=7 \
    --end_effector=linkerhand_v10 \
    --q_drag="30,75,-74,90,12,8,-6" \
    --gripper_slave_addr=0x27 \
    > rokae_right_server.log 2>&1 &

RIGHT_PID=$!
echo "右臂服务器已启动，PID: $RIGHT_PID"

echo ""
echo "两个服务器已启动："
echo "  左臂服务器 PID: $LEFT_PID (日志: rokae_left_server.log)"
echo "  右臂服务器 PID: $RIGHT_PID (日志: rokae_right_server.log)"
echo ""
echo "停止服务器请运行:"
echo "  kill $LEFT_PID $RIGHT_PID"
echo ""
echo "查看日志:"
echo "  tail -f rokae_left_server.log"
echo "  tail -f rokae_right_server.log"
