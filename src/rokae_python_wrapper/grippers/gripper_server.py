class GripperServer:
    def __init__(self):
        self.gripper_pos = 0
        self.binary_gripper_pose = 1 # 1: open, 0: close
        # pass

    def open(self):
        self.binary_gripper_pose = 1

    def close(self):
        self.binary_gripper_pose = 0

    def move(self, position: int):
        pass

    def activate_gripper(self):
        pass

    def reset_gripper(self):
        pass

    def close_socket(self) -> None:
        """空实现，便于与 GripperProxy 统一调用。GripperServer 无套接字。"""
        pass
