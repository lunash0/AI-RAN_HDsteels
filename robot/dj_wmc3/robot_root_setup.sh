#!/bin/bash
# 로봇을 smc3(5G 엣지) WMC 에 붙이기 전 root 작업 한 번에.  (sudo 로 실행 — 사용자가 직접)
#   1) 5G 경로 MSS 1300: 5G path MTU 1400 에서 큰 하향 패킷이 조용히 버려지는 것 방지 (smc3 로 가는 연결만)
#   2) 시계를 smc3 SNTP(wmc_ntp) 에 맞추고, 부팅 때 docker(ROS 스택)를 시각 동기 뒤에 띄운다 → robot_timesync.sh
# WORKER(1091) 에서 따로 하던 두 작업을 WORKER2(1116) 용으로 묶었다 (2026-09-30).
# 되돌리기: rm /etc/systemd/network/10-netplan-eth0.network.d/groot-smc3-mss.conf 후 robot_timesync.sh 의 되돌리기
set -euo pipefail
SMC3=172.16.4.10
HERE=$(cd "$(dirname "$0")" && pwd)

mkdir -p /etc/systemd/network/10-netplan-eth0.network.d
cat > /etc/systemd/network/10-netplan-eth0.network.d/groot-smc3-mss.conf <<EOF
# GR00T/WMC: the 5G path robot<->smc3gh200 has path MTU 1400 and drops larger downlink packets.
# Advertise MSS 1300 on connections to smc3 only. Added by robot_root_setup.sh. Remove this file to undo.
[Route]
Destination=$SMC3/32
Gateway=192.168.6.1
TCPAdvertisedMaximumSegmentSize=1300
EOF
# 지금 바로 적용 (networkctl reconfigure 는 링크를 흔들어 ssh 가 끊길 수 있어 route 만 교체)
ip route replace $SMC3/32 via 192.168.6.1 dev eth0 advmss 1300
ip route get $SMC3 | head -2

bash "$HERE/robot_timesync.sh"
