#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
双SpaceMouse测试脚本
用于测试两个SpaceMouse设备是否正常工作
在控制台打印输出，无需实际控制机器人

使用方法:
    python test_bi_spacemouse.py
    或
    test_bi_spacemouse.bat
"""

import time
import sys
import os

# 添加项目路径到sys.path（如果需要）
project_root = os.path.dirname(os.path.abspath(__file__))
if project_root not in sys.path:
    sys.path.insert(0, project_root)

try:
    import pyspacemouse
    import numpy as np
    from lerobot_teleoperator_rokae.devices.bi_spacemouse.config_bi_spacemouse import BiSpacemouseConfig
    from lerobot_teleoperator_rokae.devices.bi_spacemouse.bi_spacemouse import BiSpacemouse
    from lerobot_teleoperator_rokae.devices.spacemouse.spacemouse import Spacemouse
    from lerobot_teleoperator_rokae.devices.spacemouse.config_spacemouse import SpacemouseConfig
except ImportError as e:
    print(f"导入错误: {e}")
    print("\n请确保:")
    print("  1. lerobot_teleoperator_rokae 已正确安装")
    print("  2. 当前工作目录正确")
    sys.exit(1)


def print_action(action_dict, frame_count, left_index=None, right_index=None, clear_screen=False):
    """格式化打印动作数据"""
    if clear_screen:
        # Windows
        if os.name == 'nt':
            os.system('cls')
        # Linux/Mac
        else:
            os.system('clear')
    
    print(f"\n{'='*80}")
    print(f"帧计数: {frame_count} | 时间: {time.strftime('%H:%M:%S')}")
    print(f"{'='*80}")
    
    # 左臂数据
    left_idx_str = f"设备索引 {left_index}" if left_index is not None else "设备索引 ?"
    print(f"\n【左臂 SpaceMouse ({left_idx_str})】")
    left_trans = [action_dict.get(f'left_cart_vel{i}', 0) for i in range(3)]
    left_rot = [action_dict.get(f'left_cart_vel{i+3}', 0) for i in range(3)]
    print(f"  平移速度: x={left_trans[0]:7.4f}  y={left_trans[1]:7.4f}  z={left_trans[2]:7.4f}")
    print(f"  旋转速度: roll={left_rot[0]:7.4f}  pitch={left_rot[1]:7.4f}  yaw={left_rot[2]:7.4f}")
    
    left_buttons = action_dict.get('left_buttons', [0, 0])
    if isinstance(left_buttons, (list, tuple)):
        btn0 = left_buttons[0] if len(left_buttons) > 0 else 0
        btn1 = left_buttons[1] if len(left_buttons) > 1 else 0
        print(f"  按钮状态: [按钮0: {'按下' if btn0 else '释放'}] [按钮1: {'按下' if btn1 else '释放'}]")
    else:
        print(f"  按钮状态: {left_buttons}")
    
    # 右臂数据
    right_idx_str = f"设备索引 {right_index}" if right_index is not None else "设备索引 ?"
    print(f"\n【右臂 SpaceMouse ({right_idx_str})】")
    right_trans = [action_dict.get(f'right_cart_vel{i}', 0) for i in range(3)]
    right_rot = [action_dict.get(f'right_cart_vel{i+3}', 0) for i in range(3)]
    print(f"  平移速度: x={right_trans[0]:7.4f}  y={right_trans[1]:7.4f}  z={right_trans[2]:7.4f}")
    print(f"  旋转速度: roll={right_rot[0]:7.4f}  pitch={right_rot[1]:7.4f}  yaw={right_rot[2]:7.4f}")
    
    right_buttons = action_dict.get('right_buttons', [0, 0])
    if isinstance(right_buttons, (list, tuple)):
        btn0 = right_buttons[0] if len(right_buttons) > 0 else 0
        btn1 = right_buttons[1] if len(right_buttons) > 1 else 0
        print(f"  按钮状态: [按钮0: {'按下' if btn0 else '释放'}] [按钮1: {'按下' if btn1 else '释放'}]")
    else:
        print(f"  按钮状态: {right_buttons}")
    
    print(f"{'='*80}")


def detect_spacemouse_devices():
    """检测所有可用的SpaceMouse设备"""
    print("\n正在检测SpaceMouse设备...")
    try:
        # 尝试使用 pyspacemouse 的 API 检测设备
        try:
            connected = pyspacemouse.get_connected_devices()
            if connected:
                print(f"检测到 {len(connected)} 个已连接的SpaceMouse设备: {connected}")
        except:
            pass
        
        # 尝试打开设备索引 0-4 来检测可用设备
        available_indices = []
        for idx in range(5):  # 尝试索引 0-4
            try:
                device = pyspacemouse.open(device_index=idx, nonblocking=True)
                if device is not None:
                    available_indices.append(idx)
                    device.close()
            except:
                pass
        
        if available_indices:
            print(f"找到 {len(available_indices)} 个可用设备索引: {available_indices}")
            return available_indices
        else:
            print("未检测到任何可用的SpaceMouse设备")
            print("将尝试使用默认索引 0 和 1")
            return [0, 1]
    except Exception as e:
        print(f"检测设备时出错: {e}")
        print("将尝试使用默认索引 0 和 1")
        return [0, 1]


def test_device_independence(device_indices):
    """
    测试设备是否真正独立
    通过同时打开多个设备并读取数据，检查它们是否指向同一个物理设备
    """
    print("\n正在测试设备独立性（过滤重复设备）...")
    
    # 存储每个设备的数据读取器
    devices = {}
    device_data = {}
    
    # 打开所有设备
    for idx in device_indices:
        try:
            device = pyspacemouse.open(
                device_index=idx,
                nonblocking=True,
            )
            if device is not None:
                devices[idx] = device
                device_data[idx] = []
        except Exception as e:
            print(f"  警告: 无法打开设备 {idx}: {e}")
    
    if len(devices) < 2:
        print("  无法测试独立性：需要至少2个可打开的设备")
        for device in devices.values():
            try:
                device.close()
            except:
                pass
        return list(devices.keys())
    
    # 读取几次数据来检测设备是否独立
    print("  请保持所有SpaceMouse设备静止，正在采集数据...")
    sample_count = 10
    for i in range(sample_count):
        for idx, device in devices.items():
            try:
                state = device.read()
                if state is not None:
                    # 记录6DOF数据
                    data = [
                        state.x, state.y, state.z,
                        state.roll, state.pitch, state.yaw
                    ]
                    device_data[idx].append(data)
            except:
                pass
        time.sleep(0.05)
    
    # 分析数据，找出真正独立的设备
    # 如果两个设备的数据完全相同或高度相关，可能是同一个物理设备
    independent_devices = []
    device_signatures = {}
    
    for idx, data_list in device_data.items():
        if len(data_list) == 0:
            continue
        
        # 计算数据的"签名"（平均值和方差）
        data_array = np.array(data_list)
        mean = np.mean(data_array, axis=0)
        std = np.std(data_array, axis=0)
        signature = tuple(np.concatenate([mean, std]))
        device_signatures[idx] = signature
        
        # 检查是否与已有设备相似
        is_duplicate = False
        for existing_idx in independent_devices:
            existing_sig = device_signatures[existing_idx]
            # 计算签名差异
            diff = np.array([abs(a - b) for a, b in zip(signature, existing_sig)])
            # 如果差异很小，可能是同一个设备
            if np.all(diff < 0.01):
                print(f"  设备 {idx} 与设备 {existing_idx} 数据相同，可能是重复设备")
                is_duplicate = True
                break
        
        if not is_duplicate:
            independent_devices.append(idx)
            print(f"  ✓ 设备 {idx} 是独立设备")
    
    # 清理设备
    for device in devices.values():
        try:
            device.close()
        except:
            pass
    
    return independent_devices


def test_single_device(device_index, device_name="设备"):
    """测试单个SpaceMouse设备是否能够打开"""
    print(f"  测试{device_name} (索引 {device_index})...", end=" ")
    try:
        # 尝试打开设备
        device = pyspacemouse.open(
            device_index=device_index,
            nonblocking=True,
        )
        if device is None:
            print("✗ 无法打开")
            return False
        
        # 尝试读取一次数据
        state = device.read()
        if state is not None:
            print("✓ 可以打开并读取数据")
        else:
            print("✓ 可以打开 (但当前无数据)")
        
        # 关闭设备
        device.close()
        return True
        
    except Exception as e:
        print(f"✗ 失败: {e}")
        return False


def select_device_indices():
    """交互式选择设备索引"""
    available_indices = detect_spacemouse_devices()
    
    if len(available_indices) < 2:
        print(f"\n警告: 只检测到 {len(available_indices)} 个设备，需要至少2个设备")
        print("将使用默认索引 0 和 1")
        return 0, 1
    
    print("\n" + "="*80)
    print("设备选择")
    print("="*80)
    print(f"\n检测到 {len(available_indices)} 个设备索引")
    print("注意: Linux系统可能将同一个物理设备识别为多个逻辑设备")
    print("      我们将测试哪些设备是真正独立的")
    
    # 测试每个设备是否能打开
    print("\n步骤1: 测试设备是否可打开...")
    working_devices = []
    for idx in available_indices:
        if test_single_device(idx, f"设备{idx}"):
            working_devices.append(idx)
    
    print()  # 空行
    
    if len(working_devices) < 2:
        print(f"\n警告: 只有 {len(working_devices)} 个设备可以打开")
        if len(working_devices) == 0:
            print("将使用默认索引 0 和 1")
            return 0, 1
        elif len(working_devices) == 1:
            print(f"将使用设备 {working_devices[0]} 和默认索引 1")
            return working_devices[0], 1
    
    # 测试设备独立性（过滤重复设备）
    if len(working_devices) > 2:
        independent_devices = test_device_independence(working_devices)
        if len(independent_devices) >= 2:
            working_devices = independent_devices
            print(f"\n过滤后，找到 {len(independent_devices)} 个独立设备: {independent_devices}")
        else:
            print(f"\n警告: 独立性测试后只剩下 {len(independent_devices)} 个设备")
            if len(independent_devices) == 0:
                print("将使用默认索引 0 和 1")
                return 0, 1
            elif len(independent_devices) == 1:
                print(f"将使用设备 {independent_devices[0]} 和默认索引 1")
                return independent_devices[0], 1
    
    # 交互式选择
    print(f"\n正常工作的设备: {working_devices}")
    
    # 如果只有2个设备，直接使用
    if len(working_devices) == 2:
        print(f"\n找到2个独立设备: {working_devices}")
        print("将使用这两个设备")
        return working_devices[0], working_devices[1]
    
    # 如果有多个设备，提供交互式识别
    print(f"\n找到 {len(working_devices)} 个设备，需要选择2个")
    print("\n选项:")
    print("  1. 使用前两个设备 (索引 {} 和 {})".format(working_devices[0], working_devices[1]))
    print("  2. 交互式识别设备（通过移动设备来识别）")
    print("  3. 手动输入设备索引")
    
    choice = input("\n请选择 (1/2/3，默认1): ").strip()
    
    if choice == '2':
        # 交互式识别
        return interactive_device_identification(working_devices)
    elif choice == '3':
        # 手动选择
        return manual_device_selection(working_devices)
    else:
        # 默认使用前两个
        return working_devices[0], working_devices[1]


def interactive_device_identification(device_indices):
    """通过移动设备来识别哪个设备是哪个"""
    print("\n" + "="*80)
    print("交互式设备识别")
    print("="*80)
    print("\n我们将逐个测试每个设备，请按照提示移动设备")
    
    identified_devices = {}
    
    # 识别左臂设备
    print("\n【识别左臂设备】")
    print("请选择一个设备作为左臂，然后移动它")
    left_idx = identify_device_by_movement(device_indices, "左臂")
    identified_devices['left'] = left_idx
    remaining_devices = [idx for idx in device_indices if idx != left_idx]
    
    # 识别右臂设备
    print("\n【识别右臂设备】")
    print("请选择另一个设备作为右臂，然后移动它")
    right_idx = identify_device_by_movement(remaining_devices, "右臂")
    identified_devices['right'] = right_idx
    
    return identified_devices['left'], identified_devices['right']


def identify_device_by_movement(device_indices, device_name):
    """通过检测设备移动来识别设备"""
    print(f"\n正在检测 {device_name} 设备...")
    print("请移动您想要用作 {} 的SpaceMouse设备".format(device_name))
    print("保持其他设备静止")
    print("检测中... (3秒)")
    
    # 打开所有候选设备
    devices = {}
    for idx in device_indices:
        try:
            device = pyspacemouse.open(
                device_index=idx,
                nonblocking=True,
            )
            if device is not None:
                devices[idx] = device
        except:
            pass
    
    if len(devices) == 0:
        print("无法打开任何设备")
        return device_indices[0]
    
    # 检测哪个设备在移动
    max_movement = 0
    detected_idx = None
    sample_count = 30
    
    for i in range(sample_count):
        for idx, device in devices.items():
            try:
                state = device.read()
                if state is not None:
                    # 计算总移动量
                    movement = abs(state.x) + abs(state.y) + abs(state.z) + \
                              abs(state.roll) + abs(state.pitch) + abs(state.yaw)
                    if movement > max_movement:
                        max_movement = movement
                        detected_idx = idx
            except:
                pass
        time.sleep(0.1)
    
    # 清理设备
    for device in devices.values():
        try:
            device.close()
        except:
            pass
    
    if detected_idx is not None and max_movement > 0.1:
        print(f"✓ 检测到设备索引 {detected_idx} 正在移动")
        return detected_idx
    else:
        print(f"⚠ 未检测到明显移动，使用第一个设备索引 {device_indices[0]}")
        return device_indices[0]


def manual_device_selection(working_devices):
    """手动选择设备索引"""
    print("\n请手动选择设备索引:")
    while True:
        try:
            left_idx = input(f"左臂设备索引 (可用: {working_devices}): ").strip()
            left_idx = int(left_idx)
            if left_idx not in working_devices:
                print(f"错误: 索引 {left_idx} 不在可用列表中")
                continue
            
            right_idx = input(f"右臂设备索引 (可用: {working_devices}, 不能与左臂相同): ").strip()
            right_idx = int(right_idx)
            if right_idx not in working_devices:
                print(f"错误: 索引 {right_idx} 不在可用列表中")
                continue
            if right_idx == left_idx:
                print("错误: 右臂索引不能与左臂相同")
                continue
            
            return left_idx, right_idx
        except ValueError:
            print("错误: 请输入有效的数字")
        except KeyboardInterrupt:
            print("\n\n用户取消")
            sys.exit(0)


def main():
    print("="*80)
    print("双SpaceMouse测试脚本")
    print("="*80)
    print("\n说明:")
    print("  - 此脚本将测试两个SpaceMouse设备")
    print("  - 将自动检测可用设备并让您选择")
    print("  - 按 Ctrl+C 退出测试")
    print("="*80)
    
    bi_spacemouse = None
    try:
        # 检测并选择设备索引
        left_index, right_index = select_device_indices()
        
        print(f"\n选择的配置:")
        print(f"  左臂设备索引: {left_index}")
        print(f"  右臂设备索引: {right_index}")
        print("="*80)
        
        # 创建配置
        config = BiSpacemouseConfig(
            left_device_index=left_index,
            right_device_index=right_index
        )
        
        # 创建双SpaceMouse实例
        print("\n正在初始化双SpaceMouse...")
        bi_spacemouse = BiSpacemouse(config)
        
        # 连接设备
        print("正在连接设备...")
        bi_spacemouse.connect()
        
        if not bi_spacemouse.is_connected:
            print("错误: 无法连接到SpaceMouse设备")
            print("请检查:")
            print("  1. SpaceMouse设备是否已正确连接")
            print(f"  2. 设备索引是否正确（左臂={left_index}, 右臂={right_index}）")
            print("  3. 设备是否被其他程序占用")
            return
        
        print("✓ 双SpaceMouse连接成功!")
        print(f"\n设备配置:")
        print(f"  左臂: 设备索引 {left_index}")
        print(f"  右臂: 设备索引 {right_index}")
        print("\n开始读取数据...")
        print("提示: 分别移动两个SpaceMouse设备，观察数据变化")
        print("     如果两个设备的数据同时变化，说明设备索引配置错误")
        print("按 Ctrl+C 退出\n")
        
        # 等待一下让用户看到提示信息
        time.sleep(1)
        
        frame_count = 0
        fps_start_time = time.time()
        fps_count = 0
        last_fps = 0
        
        try:
            while True:
                # 获取动作
                action = bi_spacemouse.get_action()
                
                # 打印动作数据（不清屏，连续输出）
                print_action(action, frame_count, left_index=left_index, right_index=right_index, clear_screen=False)
                
                frame_count += 1
                fps_count += 1
                
                # 每秒打印一次FPS
                current_time = time.time()
                elapsed = current_time - fps_start_time
                if elapsed >= 1.0:
                    last_fps = fps_count / elapsed
                    fps_count = 0
                    fps_start_time = current_time
                
                # 在每行末尾显示FPS
                print(f"FPS: {last_fps:.1f}")
                
                # 控制输出频率（约30Hz）
                time.sleep(1.0)
                
        except KeyboardInterrupt:
            print("\n\n收到退出信号，正在断开连接...")
            
    except Exception as e:
        print(f"\n错误: {e}")
        import traceback
        traceback.print_exc()
        return
    
    finally:
        if bi_spacemouse is not None:
            try:
                bi_spacemouse.disconnect()
                print("✓ 已断开连接")
            except:
                pass
    
    print("\n测试完成!")


if __name__ == "__main__":
    main()
