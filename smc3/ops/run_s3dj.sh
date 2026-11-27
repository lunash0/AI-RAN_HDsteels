#!/usr/bin/env bash
# DJ 2026-11-27 당진(현대제철) 시나리오 3 (층간 문 인계) -- smc3 판정 프로그램 s3dj_coord(:8191) 하나만 띄우고 내린다.
# 판교 /home/s3/run_s3.sh 복사본. 판교 s3_coord(:8190)·/home/s3 는 건드리지 않는다.
#   판교와 다른 점: 폴더 /home/s3dj, 컨테이너 s3dj_coord, 포트 :8191 (s3_coord.json), 키 /home/s3dj/keys (판교 키 사본)
#   같은 점: 이미지 robotis/ai-worker:1.1.20, CPU = /home/wmc/bin/AI_CPUS(40-49), 메모리 1g, Fast DDS 루프백 프로파일,
#            VisionAI 접속 로그 읽기 전용(/home/groot/logs)
#   1124 = 그 WMC(:8082) /api/nav/goal (rmw_zenoh), 1116 = DDS 도메인 32 직접 (판교 방식)
#
#   bash /home/s3dj/run_s3dj.sh up        s3dj_coord(:8191) 시작 (정지·Nav2 OFF 로 뜬다: 판정 화면에서 ②·④)
#   bash /home/s3dj/run_s3dj.sh down      정지·삭제
#   bash /home/s3dj/run_s3dj.sh status    상태
#   bash /home/s3dj/run_s3dj.sh restart-coord   (= up, 코드 고친 뒤)
set -uo pipefail
IMAGE=${S3_IMAGE:-robotis/ai-worker:1.1.20}
BASE=/home/s3dj
NAME=s3dj_coord
PORT=8191
CPUS=${AI_CPUS:-$(cat /home/wmc/bin/AI_CPUS 2>/dev/null || echo 1-3,70-71)}

coord_up() {
  if ss -ntl | grep -qE "[:.]$PORT " && ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
    echo "  tcp $PORT 를 다른 프로세스가 쓰고 있다 — 중단" >&2; return 1
  fi
  docker rm -f $NAME >/dev/null 2>&1 || true
  mkdir -p $BASE/runs $BASE/coord/logs
  docker run -d --name $NAME --restart unless-stopped \
    --network=host --cpuset-cpus "$CPUS" --memory 1g \
    -v $BASE/coord:/coord -v $BASE/keys:/keys:ro -v $BASE/runs:/runs -v /home/groot/logs:/groot_logs:ro -w /coord \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/coord/fastdds_smc3.xml -e HOME=/root -e PYTHONDONTWRITEBYTECODE=1 \
    --entrypoint bash "$IMAGE" -lc "
      source /opt/ros/jazzy/setup.bash
      exec /usr/bin/python3 -u /coord/s3_coord.py --config /coord/s3_coord.json
    " >/dev/null && echo "  started $NAME (:$PORT)"
}

case "${1:-status}" in
  up|restart-coord) coord_up ;;
  down)
    docker stop -t 20 $NAME >/dev/null 2>&1
    docker rm $NAME >/dev/null 2>&1
    echo "  stopped" ;;
  status)
    docker ps -a --filter "name=^${NAME}\$" --format '  {{.Names}}  {{.Status}}'
    curl -s -m3 http://127.0.0.1:$PORT/s3/state | python3 -c "import json,sys
s=json.load(sys.stdin); print('  coord running=', s['running'], 'nav=', s['nav'], 'owner=', s['owner'], {k: (v['mode'], v.get('why')) for k, v in s['robots'].items()})" 2>/dev/null || echo "  :$PORT no answer" ;;
  *) echo "usage: $0 up|down|status|restart-coord" >&2; exit 2 ;;
esac
