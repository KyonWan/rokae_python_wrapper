#!/bin/bash
# 启动左臂Rokae服务器
# 当 end_effector 为 dahuan_gripper 或 linkerhand_v10 时，会先启动夹爪独立进程

ROBOT_IP=192.168.2.180
HOST_IP=192.168.2.2
ZMQ_PORT=5555
GRIPPER_PORT=5557
JOINT_NUM=6
# END_EFFECTOR=linkerhand_v10  # 使用灵巧手时取消注释，并设置 gripper_slave_addr
END_EFFECTOR=dahuan_gripper  # 使用大寰夹爪时取消注释
OPEN_ANGLES="1000"
END_EFFECTOR=none

cleanup() {
    [ -n "$GRIPPER_PID" ] && kill $GRIPPER_PID 2>/dev/null
    exit 0
}

if [ "$END_EFFECTOR" != "none" ]; then
    trap cleanup SIGINT SIGTERM
    echo "启动夹爪进程（端口$GRIPPER_PORT）..."
    taskset -c 1 python -m rokae_python_wrapper.rokae_gripper_server \
        --robot_ip=$ROBOT_IP \
        --joint_num=$JOINT_NUM \
        --end_effector=$END_EFFECTOR \
        --open_angles=$OPEN_ANGLES \
        --gripper_port=$GRIPPER_PORT \
        --gripper_slave_addr=0x28 \
        > rokae_left_gripper.log 2>&1 &
    GRIPPER_PID=$!
    sleep 1
    GRIPPER_ARG="--gripper_address=ipc:///tmp/rokae_gripper_$GRIPPER_PORT"
else
    GRIPPER_ARG=""
fi
taskset -c 3 python -m rokae_python_wrapper.rokae_zmq_server \
    --robot_ip=$ROBOT_IP \
    --host_ip=$HOST_IP \
    --zmq_port=$ZMQ_PORT \
    --zmq_transport=ipc \
    --joint_num=$JOINT_NUM \
    --q_drag="-60.13,31.19,-92.39,179.99,56.37,289.86" \
    --tool_mass="1" \
    --tool_cog="-22.90,-16.34,5.75" \
    --tool_ref_pos="0,0,0,0,0,0" \
    --tool_end_pos="0,0,200,0,0,0" \
    $GRIPPER_ARG
