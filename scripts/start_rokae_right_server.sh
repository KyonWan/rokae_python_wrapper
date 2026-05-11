#!/bin/bash
# 启动右臂Rokae服务器
# 当 end_effector 为 dahuan_gripper 或 linkerhand_v10 时，会先启动夹爪独立进程

ROBOT_IP=192.168.71.160
HOST_IP=192.168.71.2
ZMQ_PORT=5556
GRIPPER_PORT=5558
END_EFFECTOR=none
# END_EFFECTOR=linkerhand_v10  # 使用灵巧手时取消注释
END_EFFECTOR=dahuan_gripper  # 使用大寰夹爪时取消注释
OPEN_ANGLES="500"

cleanup() {
    [ -n "$GRIPPER_PID" ] && kill $GRIPPER_PID 2>/dev/null
    exit 0
}

if [ "$END_EFFECTOR" != "none" ]; then
    trap cleanup SIGINT SIGTERM
    echo "启动夹爪进程（端口$GRIPPER_PORT）..."
    taskset -c 5 python -m rokae_python_wrapper.rokae_gripper_server \
        --robot_ip=$ROBOT_IP \
        --joint_num=7 \
        --end_effector=$END_EFFECTOR \
        --open_angles=$OPEN_ANGLES \
        --gripper_port=$GRIPPER_PORT \
        --gripper_slave_addr=0x27 \
        > rokae_right_gripper.log 2>&1 &
    GRIPPER_PID=$!
    sleep 1
    GRIPPER_ARG="--gripper_address=ipc:///tmp/rokae_gripper_$GRIPPER_PORT"
else
    GRIPPER_ARG=""
fi
 # --q_drag="40.603,51.568,-93.977,97.988,52.904,3.541,7.319" \
taskset -c 7 python -m rokae_python_wrapper.rokae_zmq_server \
    --robot_ip=$ROBOT_IP \
    --host_ip=$HOST_IP \
    --zmq_port=$ZMQ_PORT \
    --zmq_transport=ipc \
    --joint_num=7 \
    --q_drag="26.278,73.553,-72.769,96.190,104.614,-2.697,-1.824" \
    --tool_mass=1 \
    --tool_cog="0,0,100" \
    --tool_ref_pos="0,0,0,0,0,0" \
    --tool_end_pos="0,0,200,0,0,0" \
    $GRIPPER_ARG
