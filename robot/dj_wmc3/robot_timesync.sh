#!/bin/bash
# WORKER(1091) 시계를 smc3(172.16.4.10) 에 맞추고, 부팅 때마다 자동으로 맞게 한다.  (root 로 실행)
#
# 왜: RTC 가 초기화돼(1970) 부팅마다 시계가 틀리고 NTP 가 없다. smc3 의 Nav2 가 로봇 TF 를
#     "Transform data too old" 로 버려 주행이 안 됐다 (2026-09-30, 오차 182.8 일).
# 무엇을:
#   1) systemd-timesyncd 가 smc3 SNTP(컨테이너 wmc_ntp, udp/123) 를 쓰게 한다
#   2) 지금 시계를 한 번 맞춘다 (timesyncd 재시작 → 즉시 step)
#   3) 부팅 때 docker(=ROS 스택)가 시각 동기 뒤에 뜨게 한다. 5G 가 안 되면 최대 90 s 기다리고 그냥 뜬다
# 되돌리기:  rm -r /etc/systemd/timesyncd.conf.d/wmc-smc3.conf /etc/systemd/system/docker.service.d/wmc-time-sync.conf
#            systemctl disable systemd-time-wait-sync; systemctl daemon-reload; systemctl restart systemd-timesyncd
set -euo pipefail
SMC3=172.16.4.10

mkdir -p /etc/systemd/timesyncd.conf.d
cat > /etc/systemd/timesyncd.conf.d/wmc-smc3.conf <<EOF
# WMC: 로봇에는 인터넷/NTP 가 없다 → smc3 의 SNTP 로 맞춘다 (robot_timesync.sh, 2026-09-30)
[Time]
NTP=$SMC3
FallbackNTP=
RootDistanceMaxSec=5
PollIntervalMinSec=32
PollIntervalMaxSec=256
EOF

mkdir -p /etc/systemd/system/systemd-time-wait-sync.service.d /etc/systemd/system/docker.service.d
cat > /etc/systemd/system/systemd-time-wait-sync.service.d/wmc-timeout.conf <<'EOF'
# 5G 가 안 되면 로봇 스택이 영영 안 뜨지 않도록 90 s 만 기다린다
[Service]
TimeoutStartSec=90
EOF
cat > /etc/systemd/system/docker.service.d/wmc-time-sync.conf <<'EOF'
# ROS 스택(docker) 을 시각 동기 뒤에 띄운다 — 틀린 시계로 뜬 스택은 smc3 Nav2 와 TF 가 안 맞는다
[Unit]
Wants=time-sync.target systemd-time-wait-sync.service
After=time-sync.target systemd-time-wait-sync.service
EOF
systemctl daemon-reload
systemctl enable systemd-time-wait-sync.service >/dev/null 2>&1 || true

echo "before: $(date -u '+%F %T') UTC"
timedatectl set-ntp true
systemctl restart systemd-timesyncd
for i in $(seq 1 30); do
  if timedatectl show -p NTPSynchronized --value | grep -q yes; then break; fi
  sleep 1
done
echo "after:  $(date -u '+%F %T') UTC  synced=$(timedatectl show -p NTPSynchronized --value)"
timedatectl timesync-status 2>/dev/null | grep -E "Server|Offset|Delay|Poll" || true
hwclock -w 2>/dev/null || true   # RTC 배터리가 없으면 다음 전원 차단 때 또 초기화된다
