# /home/wmc/w3 — 로봇 1124 전용 WMC (DJ-WMC3, 2026-11-26 추가)

UI: http://172.16.4.10:8082  (w1=1091 :8080, w2=1116 :8081 은 그대로 — 이 폴더의 어떤 것도 w1/w2 를 바꾸지 않는다)

## 구성
1124 = ROBOTIS ai-worker 2.0.2, 로봇 안 미들웨어가 rmw_zenoh(도메인 30) → w1/w2 의 zenoh-bridge-ros2dds(DDS) 방식이 안 맞아 zenoh 라우터끼리 잇는다.
```
1124 zenoh_daemon(7447, ROBOTIS 그대로) ─ zenoh_relay_1124(로봇 /mnt/ssd/dj_wmc3) ─5G─▶ zenoh_w3(smc3 :7449) ─ wmc_w3(:8082)
```
| 파일 | 내용 |
|---|---|
| run_zenoh_w3.sh / zenoh_w3_router.json5 | smc3 쪽 1124 전용 라우터 (rmw_zenoh 기본 라우터 설정에서 listen 7447→7449 만) |
| run_wmc_smc3_w3.sh | wmc_w3 컨테이너. 선배 run_wmc_smc3.sh 복사본을 1124 용으로 (rmw_zenoh, 앱 /home/wmc/app 은 읽기 전용 마운트) |
| zenoh_w3_session.json5 | wmc_w3 안 노드들의 zenoh 세션 → 127.0.0.1:7449 만 (7447/7448 은 w1/w2 브리지라 금지) |
| wmc.smc3.w3.yaml | 선배 wmc.smc3.w1.yaml 기반. 카메라 = ZED/RealSense 원본 압축(로봇 중계기 없음), coop.peers 비움, idle_nod 끔 |
| 데이터 | /home/wmc/data_w3 |

로봇 1124 쪽: /mnt/ssd/dj_wmc3 — zenoh_relay_1124 (5G 로 나가는 영상 주기 제한: 헤드 10 Hz·손목 3 Hz·joint_states 10 Hz, tx 큐 16),
선배 robot_root_setup.sh 그대로 실행함(시계를 smc3 wmc_ntp 에 맞춤 + MSS 1300).

## 켜기 / 끄기
```
bash /home/wmc/w3/run_zenoh_w3.sh && bash /home/wmc/w3/run_wmc_smc3_w3.sh     # smc3 (재부팅 뒤 자동: --restart unless-stopped)
docker stop -t 30 wmc_w3; docker stop -t 10 zenoh_w3                          # 끄기 — w1/w2 영향 없음
```
로봇: `bash /mnt/ssd/dj_wmc3/run_zenoh_relay_1124.sh` / 끄기 `docker rm -f zenoh_relay_1124`

## 11-26 확인값
- wmc_w3 수신: scan 29.8 Hz, odom 99.8 Hz, tf 177 Hz, 헤드 8.8 Hz, camera_info 8.8 Hz, 손목 2.8 Hz, 상향 약 1.3 Mbps
- 같은 시각 1091(w1): scan 29.4 Hz, odom 100 Hz, 상향 439 kbps (연결 전과 같음). w1/w2 컨테이너·설정 지문 변화 없음
- preflight(/usr/bin/python3): PASS 38 · WARN 1(마커 없음) · FAIL 3(GR00T 기본 스킬 경로 — 1124 미사용)
