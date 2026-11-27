#!/usr/bin/env python3
"""Direct ZED SDK open test -- decides hardware vs software for the ZED Mini.

Nothing currently holds the ZED USB device, so if the SDK can open and grab a
frame here, the camera is fine and the robot's zed_node failure is a software /
contention problem. If open() fails the same way it does in the robot log, the
fault is below ROS.
"""
import sys

try:
    import pyzed.sl as sl
except Exception as exc:                                   # noqa: BLE001
    print('pyzed NOT available:', exc)
    sys.exit(2)

print('ZED SDK version:', sl.Camera.get_sdk_version())

dev_list = sl.Camera.get_device_list()
print('devices seen by SDK:', len(dev_list))
for d in dev_list:
    print(f'  model={d.camera_model} sn={d.serial_number} '
          f'state={d.camera_state} path={d.path}')

cam = sl.Camera()
init = sl.InitParameters()
init.camera_resolution = sl.RESOLUTION.VGA
init.camera_fps = 30
status = cam.open(init)
print('open() ->', status)

if status == sl.ERROR_CODE.SUCCESS:
    info = cam.get_camera_information()
    print('MODEL:', info.camera_model, ' SN:', info.serial_number)
    rt = sl.RuntimeParameters()
    ok = 0
    for _ in range(10):
        if cam.grab(rt) == sl.ERROR_CODE.SUCCESS:
            ok += 1
    print(f'grabbed {ok}/10 frames')
    cam.close()
    print('RESULT: ZED IS FUNCTIONAL (software/contention issue, not hardware)')
else:
    print('RESULT: ZED OPEN FAILED at SDK level')
