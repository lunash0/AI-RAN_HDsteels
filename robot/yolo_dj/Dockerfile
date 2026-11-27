# ai-worker-yolo:1.0
# Base = the robot's own image, so ROS 2 Jazzy / CUDA 12.8 / torch 2.7.0 match exactly.
FROM robotis/ai-worker:1.1.20

# `ultralytics` ONLY.  `ultralytics[export]` is FORBIDDEN: it drags in
# TensorFlow / CoreML / OpenVINO and overwrites torch 2.7.0.
# The python guard below makes the build FAIL LOUDLY if torch/torchvision
# were touched, so a silent downgrade can never reach the robot.
RUN python3 -c "import torch,torchvision,json;open('/tmp/vers.json','w').write(json.dumps([torch.__version__,torchvision.__version__]))" \
 && pip install --no-cache-dir --break-system-packages ultralytics \
 && python3 -c "import json,torch,torchvision;b=json.load(open('/tmp/vers.json'));\
assert torch.__version__==b[0]=='2.7.0', 'TORCH CHANGED: %s -> %s'%(b[0],torch.__version__);\
assert torchvision.__version__==b[1], 'TORCHVISION CHANGED: %s -> %s'%(b[1],torchvision.__version__);\
import cv2;print('GUARD OK torch',torch.__version__,'tv',torchvision.__version__,'cv2',cv2.__version__)" \
 && rm -f /tmp/vers.json

# s6-overlay drops container env by default -- this makes `docker run -e ...` work.
ENV S6_KEEP_ENV=1
ENV HOME=/root
# Keep ultralytics' config/weights on the mounted volume so it never needs the network.
ENV YOLO_CONFIG_DIR=/workspace/.ultralytics
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV ROS_DOMAIN_ID=30

# ByteTrack (ultralytics model.track) needs `lap` for its assignment step.
# Separate RUN layer so the ultralytics layer above stays cached, and the same
# torch guard is repeated: if this pull ever disturbs torch, fail the build.
RUN pip install --no-cache-dir --break-system-packages "lap>=0.5.12" \
 && python3 -c "import lap, torch, torchvision;\
assert torch.__version__=='2.7.0', 'TORCH CHANGED: %s'%torch.__version__;\
assert torchvision.__version__.startswith('0.22'), 'TV CHANGED: %s'%torchvision.__version__;\
print('GUARD OK lap', lap.__version__, 'torch', torch.__version__, 'tv', torchvision.__version__)"
