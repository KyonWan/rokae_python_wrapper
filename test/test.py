import pyrealsense2 as rs

ctx = rs.context()
devices = ctx.query_devices()
print("device count:", len(devices))
for d in devices:
    print(d.get_info(rs.camera_info.serial_number))
