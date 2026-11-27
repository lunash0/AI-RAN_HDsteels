#!/usr/bin/env bash
# 시나리오 3 (두 로봇 담당 영역 인계) -- smc3 판정 프로그램 s3_coord(:8190) 하나만 띄우고 내린다.
#
#   bash /home/s3/run_s3.sh up        s3_coord(:8190) 시작 (정지 상태로 뜬다: 흐름/스킬이 시작시킨다)
#   bash /home/s3/run_s3.sh down      정지·삭제
#   bash /home/s3/run_s3.sh status    상태
#   bash /home/s3/run_s3.sh restart-coord   (= up, 코드 고친 뒤)
#
# 2026-10-16 통합: 시나리오 3 은 선배 WMC(:8080 = 1091, :8081 = 1116)와 같은 Nav2 스택을 쓴다.
#   시작·정지 : 그 WMC 흐름의 VLA 블록 → 스킬 'S3 두 로봇 영역 인계'(command, hold_base 끔) → POST /s3/control
#   영역      : 그 WMC 구역 탭의 감속 구역(100%) 'S3 1091 영역…' / 'S3 1116 영역…'
#   Nav2 목표 : 판정 프로그램이 도메인 31/32 의 navigate_to_pose 로 직접 (선배 WMC 는 미션 중 /api/nav/goal 거부)
#   선배 WMC 에는 읽기와 기존 API 호출만 한다. 시나리오 3 전용 WMC(:8180/:8181, wmc_s3_*)는 없앴다.
set -uo pipefail
IMAGE=${S3_IMAGE:-robotis/ai-worker:1.1.20}
BASE=/home/s3
# 11-09: CPU 는 선배 WMC 와 같은 /home/wmc/bin/AI_CPUS (지금 40-49) — 파일이 없을 때만 1-3,70-71
CPUS=${AI_CPUS:-$(cat /home/wmc/bin/AI_CPUS 2>/dev/null || echo 1-3,70-71)}

coord_up() {
  docker rm -f s3_coord >/dev/null 2>&1 || true
  mkdir -p $BASE/runs          # 11-10: 회차 기록 폴더 (run_recorder.py) + 사람 YOLO 접속 로그 읽기 전용
  docker run -d --name s3_coord --restart unless-stopped \
    --network=host --cpuset-cpus "$CPUS" --memory 1g \
    -v $BASE/coord:/coord -v $BASE/keys:/keys:ro -v $BASE/runs:/runs -v /home/groot/logs:/groot_logs:ro -w /coord \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/coord/fastdds_smc3.xml -e HOME=/root \
    --entrypoint bash "$IMAGE" -lc "
      source /opt/ros/jazzy/setup.bash
      exec /usr/bin/python3 -u /coord/s3_coord.py --config /coord/s3_coord.json
    " >/dev/null && echo "  started s3_coord (:8190)"
}

case "${1:-status}" in
  up|restart-coord) coord_up ;;
  down)
    docker stop -t 20 s3_coord >/dev/null 2>&1
    docker rm s3_coord >/dev/null 2>&1
    echo "  stopped" ;;
  status)
    docker ps -a --filter name=s3_coord --format '  {{.Names}}  {{.Status}}'
    curl -s -m3 http://127.0.0.1:8190/s3/state | python3 -c "import json,sys
s=json.load(sys.stdin); print('  coord running=', s['running'], 'nav=', s['nav'], 'owner=', s['owner'], {k: (v['mode'], v.get('why')) for k, v in s['robots'].items()})" 2>/dev/null || echo "  :8190 no answer" ;;
  *) echo "usage: $0 up|down|status|restart-coord" >&2; exit 2 ;;
esac
