# ai-worker-yolo:1116 -- 1116용. 1091의 ai-worker-yolo:1.0 에서 YOLO 두 층(ultralytics, lap)만 떼어
# 1116 자체 베이스(robotis/ai-worker:1.3.0, python 3.12.3 / torch 2.7.0 / tv 0.22.0 동일) 위에 얹음.
FROM robotis/ai-worker:1.3.0
ADD e765a5e31c01cf3e4efd9bd770f8953ca3642df246f78cfa490079e37c954e30 /
ADD 27f4c604fae4bdeda6938efac32e4d2bd999106431c0ebac8597fbbb8465cebf /
ENV S6_KEEP_ENV=1
ENV HOME=/root
ENV YOLO_CONFIG_DIR=/workspace/.ultralytics
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV ROS_DOMAIN_ID=30
RUN python3 -c "import torch,torchvision,cv2,lap,numpy,ultralytics;assert torch.__version__=='2.7.0',torch.__version__;print('GUARD OK torch',torch.__version__,'tv',torchvision.__version__,'cv2',cv2.__version__,'numpy',numpy.__version__,'ultralytics',ultralytics.__version__)"
