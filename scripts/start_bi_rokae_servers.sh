#!/bin/bash
# 同时启动左右两个Rokae服务器（含夹爪独立进程）
# 夹爪进程独立运行，避免 Modbus/RS485 阻塞主控制循环

LEFT_ROBOT_IP=192.168.71.161
LEFT_HOST_IP=192.168.71.230
RIGHT_ROBOT_IP=192.168.71.160
RIGHT_HOST_IP=192.168.71.230
JOINT_NUM=7

cleanup() {
    echo "正在停止..."
    [ -n "$LEFT_GRIPPER_PID" ] && kill $LEFT_GRIPPER_PID 2>/dev/null
    [ -n "$RIGHT_GRIPPER_PID" ] && kill $RIGHT_GRIPPER_PID 2>/dev/null
    [ -n "$LEFT_PID" ] && kill $LEFT_PID 2>/dev/null
    [ -n "$RIGHT_PID" ] && kill $RIGHT_PID 2>/dev/null
    exit 0
}
trap cleanup SIGINT SIGTERM

echo "启动左臂夹爪进程（端口5557）..."
python -m rokae_python_wrapper.rokae_gripper_server \
    --robot_ip=$LEFT_ROBOT_IP \
    --joint_num=$JOINT_NUM \
    --end_effector=linkerhand_v10 \
    --gripper_port=5557 \
    --gripper_slave_addr=0x28 \
    2>&1 | tee -a rokae_left_gripper.log &
LEFT_GRIPPER_PID=$!

echo "启动右臂夹爪进程（端口5558）..."
python -m rokae_python_wrapper.rokae_gripper_server \
    --robot_ip=$RIGHT_ROBOT_IP \
    --joint_num=$JOINT_NUM \
    --end_effector=linkerhand_v10 \
    --gripper_port=5558 \
    --gripper_slave_addr=0x27 \
    2>&1 | tee -a rokae_right_gripper.log &
RIGHT_GRIPPER_PID=$!

sleep 1

echo "启动左臂主服务器（ZMQ端口5555）..."
python -m rokae_python_wrapper.rokae_zmq_server \
    --robot_ip=$LEFT_ROBOT_IP \
    --host_ip=$LEFT_HOST_IP \
    --zmq_port=5555 \
    --zmq_transport=ipc \
    --joint_num=$JOINT_NUM \
    --q_drag="-70,34,-64,105,50,0,-10" \
    --gripper_address=ipc:///tmp/rokae_gripper_5557 \
    > rokae_left_server.log 2>&1 &
LEFT_PID=$!

sleep 2

echo "启动右臂主服务器（ZMQ端口5556）..."
python -m rokae_python_wrapper.rokae_zmq_server \
    --robot_ip=$RIGHT_ROBOT_IP \
    --host_ip=$RIGHT_HOST_IP \
    --zmq_port=5556 \
    --zmq_transport=ipc \
    --joint_num=$JOINT_NUM \
    --q_drag="30,75,-74,90,12,8,-6" \
    --gripper_address=ipc:///tmp/rokae_gripper_5558 \
    > rokae_right_server.log 2>&1 &
RIGHT_PID=$!

echo ""
echo "服务器已启动："
echo "  左臂夹爪 PID: $LEFT_GRIPPER_PID (日志: rokae_left_gripper.log)"
echo "  右臂夹爪 PID: $RIGHT_GRIPPER_PID (日志: rokae_right_gripper.log)"
echo "  左臂主服务 PID: $LEFT_PID (日志: rokae_left_server.log)"
echo "  右臂主服务 PID: $RIGHT_PID (日志: rokae_right_server.log)"
echo ""
echo "停止: Ctrl+C 或 kill $LEFT_GRIPPER_PID $RIGHT_GRIPPER_PID $LEFT_PID $RIGHT_PID"
echo ""
echo "查看日志:"
echo "  tail -f rokae_left_server.log"
echo "  tail -f rokae_right_server.log"
echo "  tail -f rokae_left_gripper.log"
echo "  tail -f rokae_right_gripper.log"

wait
