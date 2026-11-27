# ai-worker-yolo:1124 -- DJ 2026-11-27, 로봇 1124 전용 (판교 1091 ai-worker-yolo:1.0 / 1116 ai-worker-yolo:1116 와 같은 역할).
#
# 베이스 = 1124 자체 이미지 robotis/ai-worker:2.0.2 (ROBOTIS 이미지·컨테이너는 바꾸지 않는다. 이 이미지는 새 태그).
#   2.0.2 /opt/venv 에 이미 있음: python 3.12.3, torch 2.7.0 / torchvision 0.22.0 (CUDA 12.8, cuDNN 9.8, Orin GPU 확인),
#   numpy 1.26.4, pillow, pyyaml, requests, psutil, filelock  -> 그대로 쓴다 (아래 guard 가 바뀌면 빌드 실패).
#   추가하는 것: ultralytics 8.4.115 + lap 0.5.13 (1091·1116 로봇과 같은 버전) + 그 의존성 (smc3 VisionAI 서버와 같은 버전).
#   판교 1116 처럼 1091 이미지 층을 얹지 않는 이유: 그 층의 opencv 5.0 은 numpy 2 용인데 2.0.2 는 numpy 1.26.4.
#   opencv-python 4.11.0.86 = numpy 1.26 호환 (smc3 서버와 같은 4.11).
#
# 빌드 (로봇 1124, 인터넷 불필요 -- 휠은 노트북에서 받아 옴, 목록·해시 = requirements_1124.txt):
#   docker build --network none -f ~/yolo_dj/docker_1124/Dockerfile -t ai-worker-yolo:1124 /mnt/ssd/yolo_dj_xfer
#   (/mnt/ssd/yolo_dj_xfer/wheels/*.whl, /mnt/ssd/yolo_dj_xfer/requirements_1124.txt)
FROM robotis/ai-worker:2.0.2

COPY requirements_1124.txt /tmp/req/requirements_1124.txt
COPY wheels/ /tmp/req/wheels/

RUN /opt/venv/bin/python3 -c "import torch,torchvision,numpy,json;open('/tmp/vers.json','w').write(json.dumps([torch.__version__,torchvision.__version__,numpy.__version__]))" \
 && /opt/venv/bin/python3 -m pip install --no-index --no-deps --require-hashes --find-links /tmp/req/wheels -r /tmp/req/requirements_1124.txt \
 && /opt/venv/bin/python3 -c "import json,torch,torchvision,numpy;b=json.load(open('/tmp/vers.json'));\
assert torch.__version__==b[0]=='2.7.0', 'TORCH CHANGED: %s -> %s'%(b[0],torch.__version__);\
assert torchvision.__version__==b[1]=='0.22.0', 'TORCHVISION CHANGED: %s -> %s'%(b[1],torchvision.__version__);\
assert numpy.__version__==b[2]=='1.26.4', 'NUMPY CHANGED: %s -> %s'%(b[2],numpy.__version__);\
import cv2,lap,ultralytics,matplotlib,polars;\
assert ultralytics.__version__=='8.4.115', ultralytics.__version__;\
print('GUARD OK torch',torch.__version__,'tv',torchvision.__version__,'numpy',numpy.__version__,'cv2',cv2.__version__,'ultralytics',ultralytics.__version__,'lap',lap.__version__)" \
 && (/opt/venv/bin/python3 -m pip check || echo "pip check: 위 경고 확인 (베이스 2.0.2 원래 경고 포함, 빌드는 계속)") \
 && rm -rf /tmp/req /tmp/vers.json

# s6-overlay drops container env by default -- this makes `docker run -e ...` work (판교와 같음)
ENV S6_KEEP_ENV=1
ENV HOME=/root
# ultralytics config/weights on the mounted volume; never touch the network (로봇은 인터넷 없음)
ENV YOLO_CONFIG_DIR=/workspace/.ultralytics
ENV YOLO_OFFLINE=1
# 1124 = rmw_zenoh (도메인 30, 로봇 zenoh_daemon 127.0.0.1:7447). 판교 1091·1116 은 rmw_fastrtps_cpp.
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp
ENV ROS_DOMAIN_ID=30
