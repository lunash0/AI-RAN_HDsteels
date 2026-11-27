# AI-RAN_HDsteels — 당진(현대제철) 시나리오 3 (두 로봇 층간 인계)

당진 실증단지 TC-FVT-PAS-03 "AI-RAN 기반 협동 수행(자율 장애)" — 로봇 **1124(2층)** + **1116(3층)** + 엣지 서버 smc3.

## 원칙
- **판교 코드는 건드리지 않는다.** 판교 시나리오 3(레포 `lunash0/AI-RAN_humanoid`, smc3 `/home/s3/coord` :8190, 로봇 `~/yolo`)은
  나중에 판교에서 그대로 다시 쓴다. 이 레포는 그 코드를 **복사해서** 당진용으로만 고친다.
- 시나리오 1·2(선배 WMC·GR00T) 관련은 이 레포에 넣지도, 현장에서 바꾸지도 않는다.
- 첫 커밋 = 판교 원본 그대로(`AI-RAN_humanoid` 7b1d8d1, 2026-11-15). 그 뒤 변경은 커밋 단위로 쌓는다 →
  `git diff <첫 커밋> -- <파일>` 로 판교 대비 바뀐 것을 언제든 본다.

## 폴더 (판교 원본 위치)
| 이 레포 | 판교 레포 | 당진 현장 위치 |
|---|---|---|
| `smc3/coord/` | `s3/smc3_coord/` | smc3 `/home/s3dj/coord` — 판정 서버 `s3dj_coord` **:8191** |
| `smc3/ops/` | `s3/smc3_ops/` | smc3 `/home/s3dj/` 실행 스크립트 |
| `robot/yolo_dj/` | `s3/robot_yolo/` (1091 `~/yolo`) | 로봇 1124·1116 `~/yolo_dj` (1116 의 판교용 `~/yolo` 는 그대로 둔다) |
| `robot/yolo_1116_only/` | `s3/robot_yolo_1116_only/` | 1116 에만 있던 파일 |
| `robot/ROBOT_YOLO_DIFF.md` | `s3/ROBOT_YOLO_DIFF.md` | 1091·1116 `~/yolo` 차이 (판교 11-10 기준) |
| `tools/` | `tools/s3_handoff_report.py`, `tools/s3_sync_runs.sh` | 노트북 |
| `docs/`, `tests/` | — | 당진 작업 기록·시험 결과 |

## 당진 구성 요약
| | 2층 | 3층 |
|---|---|---|
| 로봇 | 1124 (ROBOTIS ai-worker 2.0.2, rmw_zenoh) | 1116 (1.3.0, DDS) |
| WMC | smc3 `:8082` (`wmc_w3`, DJ-WMC3 에서 추가) | smc3 `:8081` (선배 `wmc_w2`) |
| 이름 규칙 (WMC) | `S3 1124 영역` / `S3 1124 문` (구역, 감속 100%) / `S3 1124 문앞` (스테이션) | `S3 1116 영역` / `S3 1116 문` / `S3 1116 문앞` |

인계 규칙·결정 사항은 `docs/` 참고.

## 테스트 (노트북)
Python **3.12** (smc3 판정 서버·로봇 이미지와 같은 3.12.x) + pytest. 노트북 설치: `winget install Python.Python.3.12 --scope user`, `python -m pip install --user pytest`.
```
cd smc3/coord && python -m pytest -q
```
판교 테스트 중 당진에서 일부러 바꾼 규칙(인계)을 검사하는 11개는 `conftest.py` 가 이유를 달고 건너뛴다. 당진 규칙은 `test_dj_door.py`.
