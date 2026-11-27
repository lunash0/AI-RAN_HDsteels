#!/usr/bin/env python3
"""당진(현대제철) 시나리오 3 판정 프로그램 (s3dj_coord, :8191) -- 두 로봇 층간 문 인계.

DJ 2026-11-27: 판교 s3_coord(AI-RAN_humanoid 7b1d8d1)를 복사해 당진용으로 바꾼 것. 판교 원본은 그대로 둔다.
  층 / 지도 : 로봇마다 자기 WMC·자기 지도 (2층 1124 = :8082, 3층 1116 = :8081). 위치 비교는 각 로봇 지도 안에서만.
  WMC 이름  : 구역 'S3 <n> 영역'(순찰) · 'S3 <n> 문'(문틀 -> 문 밖, 감속 100 %) · 스테이션 'S3 <n> 문앞'(대기 자리·방향)
  인계      : 추적 중 사람이 자기 층 문 구역 안 door_hold_s, 또는 문 근처에서 보이다 door_lost_s 안 보임
              -> 넘긴 로봇 patrol, 받은 로봇 go_door(자기 층 문앞, Nav2) -> wait_door(도착 후 door_wait_s)
              -> 사람을 보면 track (= 성공). 넘긴 로봇이 자기 영역에서 다시 보면 되찾음 (= 실패)
  문앞 정지 : 추적 중 로봇이 문앞 door_stop_m 안이거나, 문앞보다 문에 가까운 곳에서 문 쪽으로 가려 하면
              답장 no_forward=true (로봇은 전진만 멈추고 회전으로 계속 바라봄)
  Nav2      : 1116 = 판교처럼 DDS 도메인 직접(nav_direct), 1124 = domain 을 비워 그 WMC 의 /api/nav/goal (rmw_zenoh)
아래는 판교 원본 설명 (acquire = 당진에서는 go_door/wait_door 로 바뀜).

시나리오 3 판정 프로그램 (s3_coord) -- 두 로봇 담당 영역 인계.

  WMC       : 2026-10-16 부터 선배 WMC(:8080 = 1091, :8081 = 1116)와 같은 Nav2 스택을 쓴다. 시나리오 3 은 그 WMC 의
              흐름/미션에서 스킬 'S3 두 로봇 영역 인계'(command, hold_base 끔)로 시작·정지한다(POST /s3/control).
              WMC 에는 읽기(/api/state, /api/db)와 기존 API 호출(/api/nav/initialpose, /api/nav/auto_localize)만 한다.
  담당 영역 : 그 WMC '구역' 탭에 그린 '감속 구역' 다각형(이름 'S3 1091 영역' / 'S3 1116 영역', 속도 100% = Nav2 영향 없음).
              2초마다 다시 읽으므로 UI 에서 옮기면 바로 반영된다.
  Nav2 목표 : 로봇 ROS 도메인(31/32)의 navigate_to_pose 에 직접 보낸다(nav_direct.py) — 선배 WMC 는 자기 미션
              (= 이 스킬) 실행 중에 /api/nav/goal 을 거부하기 때문. 자기가 보낸 목표만 취소한다.
  위치 튐   : AMCL 위치가 한 번에 jump_m/jump_rad 넘게 바뀌고 일치도가 loc_min 아래면 직전의 좋은 위치로
              초기위치를 다시 넣고, WMC 자동맞춤 결과는 작은 보정(reloc_max_move_m, reloc_max_turn_deg)일 때만 쓴다.
  로봇 위치 : 같은 WMC 의 AMCL 위치(/api/state robot.pose, map 좌표).
  사람 위치 : 로봇 base_scanner 가 0.2 s 마다 POST /s3/report 로 보내는 사람 (x, y)(base_link)
              -> 로봇 위치로 map 좌표 변환.
  결정      : 로봇마다 모드 하나  idle | patrol | acquire | track | hold
              hold    = 그 로봇을 믿을 수 없음(위치추정 나쁨·odom 튐 복구 중·Nav2 미준비·보고 끊김) -> 제자리 정지.
                        조건이 hold_recover_s 동안 계속 좋아야 순찰로 돌아간다 (2026-10-16: 추적/순찰 번갈아 지시 방지).
                        단, 추적 중인 로봇이 사람을 계속 잠그고 있으면 위치추정이 나빠도 추적은 계속한다
                        (추적은 카메라·LiDAR 만 쓴다). 그동안 그 로봇의 지도 위치로는 인계를 판단하지 않는다.
              patrol  = Nav2 로 자기 영역 안 지점을 계속 돈다 (base_scanner 는 바퀴 명령 안 냄)
              acquire = 넘겨받은 사람 쪽으로 Nav2 이동하며 찾는다 (base_scanner 는 바퀴 명령 안 냄)
                        10-20: 인계받으면 사람이 보여도 항상 acquire 로 인계 지점까지 간다. 도착(사람 위치에서
                        acquire_arrive_m 안) + 사람이 보임 -> track. acquire_timeout_s 안에 못 하면 순찰.
              track   = Nav2 취소 후 base_scanner 가 추종(근접 정지·장애물 회피 포함)
              사람이 담당 로봇의 영역을 벗어나 다른 영역 안으로 handoff_margin_m 이상, handoff_hold_s 이상
              들어가면 인계: 넘긴 로봇 -> patrol, 받은 로봇 -> acquire(못 보고 있으면) 또는 track(보고 있으면).
  안전      : /cmd_vel 은 한 로봇에 한 곳에서만 -- track 으로 바꿀 때 Nav2 를 먼저 취소하고 멈춘 걸 본 뒤
              base_scanner 에 track 을 준다. patrol/acquire 의 Nav2 목표는 base_scanner 가 'passive' 를 확인한 뒤에만 보낸다.
              running=false(기본) 면 전부 idle. nav=false 면 Nav2 목표를 실제로 보내지 않는다(리허설).

HTTP (:8190)  GET /            상태 화면 (지도·영역·로봇·사람·이벤트, 시작/정지 버튼)
              GET /s3/state    전체 상태 JSON
              POST /s3/report  로봇 base_scanner 보고 -> 응답 = 그 로봇에 대한 명령 {mode, hint}
              POST /s3/control {running?: bool, nav?: bool}
              POST /s3/posture  (11-08) 두 로봇 리프트·고개를 params posture_* 로 (WMC /api/body). 정지 중에만
                                (11-10) + 팔 차렷(두 팔 7관절 0)·집게 폄. 집게 없는 팔(1091 오른손 HX5)은 ROS 로 팔만
                                + 바퀴(스워브 조향) 0 정렬: 답장 steer_home=<id> -> 로봇 s3_link 가 ~/yolo/tools/s3_steer_home.sh 1회
              GET /s3/map.png  지도 이미지 (1091 WMC 에서 대신 가져옴)
              POST /s3/precheck (11-09) ⓪ 점검: 로봇 ssh·호스트 이름·추적 프로그램 상태, VisionAI 서버, WMC·Nav2·일치도·영역
              POST /s3/scanner  (11-09) {action: start|stop, robot?} ① 로봇 run_scan.sh --s3 --execute 켜기/끄기
                                (robot_remote.py, 역터널 ssh). 끄기는 시나리오 정지 중에만
              (11-10 회차 기록, run_recorder.py) 시작~정지 1회마다 /home/s3/runs/YYYYMMDD/run_NN_HHMMSS/ 에 로그 모음
                                (정지 누르면 자동 저장. 화면에는 내려받기 기능 없음 -- 폴더에서 직접 본다)
              GET /s3/run/log?run=<id>&since=N  판정 화면 실시간 로그 창: 그 회차 judge_events 줄 N 번째부터
표준 라이브러리만 쓴다 (robotis/ai-worker 이미지의 /usr/bin/python3).
"""
import argparse
import collections
import math as _m
import queue
import json
import math
import os
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DEFAULT_PARAMS = {
    # 11-08 '자세준비' (시나리오 3 전용): 판정 화면 버튼 -> 각 로봇 WMC 기존 API POST /api/body
    'posture_lift_m': -0.05,      # 리프트(허리) 최상단에서 5 cm 아래. 11-08 -0.30 에서 손끝이 바닥에 닿음
    'posture_head1_rad': 0.0,     # 고개 상하 (0 = 수평, + = 숙임)
    'posture_head2_rad': 0.0,     # 고개 좌우
    'posture_arms': True,         # 11-10: ③ 에 팔 차렷(브링업 초기 자세, 두 팔 7관절 0)·집게 폄 포함
    'report_fresh_s': 0.8,        # 이보다 오래된 로봇 보고는 무시
    'handoff_margin_m': 0.30,     # 다른 영역 안으로 이만큼 들어가야 인계 (경계 떨림 방지)
    'handoff_hold_s': 1.0,        # ... 이 시간 이상 계속 (10-19: 0.6 -> 1.0, 회전 중 튄 위치로 인계 방지)
    'track_grace_s': 8.0,         # track 시작 후 잠금까지 기다리는 시간 (확정 3프레임 + 정지 확인)
    'track_lost_s': 4.0,          # 잠금이 이만큼 끊기면 놓친 것으로 본다
    'acquire_timeout_s': 30.0,    # 넘겨받은 사람을 이 시간 안에 못 찾으면 순찰로
    'acquire_match_m': 1.5,       # 넘겨받은 위치에서 이 거리 안의 사람을 같은 사람으로 본다
    'acquire_arrive_m': 2.2,      # 10-20: 인계받은 로봇이 사람 위치에서 이 거리 안에 들어와야 '도착' (목표 1.5 m 앞 + 여유)
    'est_update_m': 2.0,          # 추정 위치 갱신에 쓸 다른 로봇 관측의 최대 거리
    'approach_m': 1.5,            # acquire: 사람에서 이만큼 떨어진 지점으로 이동
    'acquire_regoal_m': 0.7,      # 사람이 이만큼 움직이면 acquire 목표를 다시 보낸다
    'patrol_shrink': 0.55,        # 순찰 지점 = 중심 + shrink*(꼭짓점-중심)
    'patrol_goal_timeout_s': 90.0,
    # 10-19 부드러운 순찰: 꼭짓점 4개를 찍으면 Nav2(ROBOTIS RPP: use_rotate_to_heading, 1.5 rad/s, 도착 방향 ±3°)가
    # 꼭짓점마다 제자리 회전을 두 번 한다 -> 스워브 바퀴 방향 전환 -> odom 틀어짐 -> AMCL 위치 튐.
    # 영역 안쪽에 모서리를 둥글린 고리를 만들고, 로봇보다 patrol_carrot_m 앞의 점을 계속 목표로 준다
    # (도착 회전 없음, 경로 방향 변화 45° 미만 = RPP 가 제자리 회전 대신 곡선으로 돈다).
    'patrol_smooth_iter': 4,      # 모서리 둥글리기(Chaikin) 반복 횟수
    'patrol_step_m': 0.25,        # 고리 점 간격
    'patrol_carrot_m': 1.0,       # 로봇보다 이만큼 앞의 고리 점을 목표로 (가까울수록 경로 시작 방향이 진행 방향과 비슷)
    'patrol_regoal_m': 0.5,       # 목표가 이만큼 앞으로 가면 새 목표를 보낸다
    'patrol_regoal_min_s': 1.0,   # 새 목표 사이 최소 간격
    'patrol_stall_s': 2.0,        # 이 시간 동안 ...
    'patrol_stall_m': 0.15,       # ... 이만큼도 못 움직이면 막힌 것: 목표를 patrol_skip_m 앞으로 건너뛴다
    'patrol_skip_m': 1.0,
    # 10-19 회전 중 관측 제외: 바퀴 방향 전환 직후나 빠르게 도는 동안의 로봇 지도 위치는 틀어져 있다(단일 추적은
    # 이 구간 odom 을 스스로 버린다). 그동안 그 로봇의 사람 관측은 영역 판단·인계에 쓰지 않는다(추적은 계속).
    'pose_settle_s': 0.0,         # 바퀴 방향 전환 뒤 이만큼 기다림. 10-19 실주행: 스워브는 곡선 주행 중에도 바퀴 방향을
                                  # 계속 바꿔 거의 항상 '전환 중' -> 사람 위치가 24~30 s 멈춤. 0 = 이 기준은 끔
    'pose_max_wz': 0.5,           # rad/s, 이보다 빨리 돌고 있을 때만 위치를 믿지 않는다 (10-19: 0.25 -> 0.5)
    'poll_s': 0.2,                # WMC 위치 읽기 간격 (10-19: 0.5 -> 0.2)
    'nav_cancel_settle_s': 0.8,   # Nav2 취소 후 track 을 주기 전 대기
    'loc_min': 0.30,              # AMCL 일치도가 이보다 낮으면 그 로봇 위치를 믿지 않는다 (11-08: 0.45 -> 0.30, 지도에 없는 파티션·사람 때문에 위치가 맞아도 0.3~0.44)
    'hold_recover_s': 3.0,        # hold 에서 순찰로 돌아가기 전, 조건이 계속 좋아야 하는 시간
    'jump_m': 1.0,                # 0.5 s 폴링 사이 이만큼 넘게 위치가 바뀌고(로봇 최대 0.5 m/s) ...
    'jump_rad': 1.0,              # ... 또는 이만큼 돌고, 일치도가 loc_min 아래면 '위치 튐'
    'reloc_max_move_m': 0.6,      # 튐 복구 뒤 자동맞춤 결과를 받아들이는 최대 보정 (그 이상이면 버린다)
    'reloc_max_turn_deg': 30.0,
    # DJ 2026-11-27 당진 층간 문 인계 (docs/DJ-S3_결정사항.md)
    'door_hold_s': 1.0,           # 사람 추정 위치가 문 구역 안에 이만큼 있으면 인계
    'door_near_m': 1.5,           # 문 구역에서 이 거리 안이면 '문 근처'
    'door_lost_s': 2.0,           # 문 근처에서 마지막으로 보이고 이만큼 안 보이면 인계
    'door_go_timeout_s': 90.0,    # 받은 로봇이 문앞까지 가는 상한 (넘으면 실패)
    'door_wait_s': 20.0,          # 받은 로봇이 문앞 도착 후 기다리는 시간 (넘으면 실패)
    'door_arrive_m': 0.5,         # 문앞 스테이션에서 이 거리 안 = 도착
    'door_stop_m': 0.5,           # 추적 중 문앞 스테이션 이 거리 안이면 전진 금지
    'door_step_m': 0.2,           # 전진 금지 판단: 이만큼 앞으로 가면 문에 더 가까워지는지
    'door_regoal_s': 3.0,         # go_door 목표가 끝났는데 도착 못 했으면 이 간격으로 다시 보냄
    'reclaim_margin_m': 0.2,      # 넘긴 로봇이 되찾으려면 사람이 자기 영역 안으로 이만큼 들어와야 함
    # DJ 2026-11-27 3층 1116: 기록한 선로 위에서만 (robots.<n>.rail). 선로가 있는 로봇은 '영역' 대신 '문 구역 밖 = 자기 층'
    'rail_step_m': 0.25,          # 선로 점 간격
    'rail_keep_m': 1.0,           # 문 구역에서 이 거리 안쪽 선로는 순찰·추적 전진에 안 씀
    'rail_carrot_m': 1.0,         # 순찰 목표 = 로봇보다 이만큼 앞의 선로 점 (최대)
    'rail_chord_tol_m': 0.08,     # ... 로봇->목표 직선이 선로에서 이만큼 넘게 벗어나면 목표를 더 가깝게 (꺾이는 곳)
    'rail_end_m': 0.3,            # 선로 끝에서 이만큼 안이면 돌아선다 (왕복)
    'rail_view_deg': 40.0,        # 추적: 사람이 선로 방향에서 이 각도 안이면 선로 방향을 보고 선로 따라 전진
    'rail_face_deg': 15.0,        # 추적: 선로 방향과 이 각도 안일 때만 전진 (그 밖은 제자리 회전)
    'rail_off_m': 0.3,            # 추적: 로봇이 선로에서 이만큼 넘게 벗어나 있으면 전진 금지
}
DONE_NAV = ('idle', 'succeeded', 'canceled', 'failed')


# ----------------------------------------------------------------- geometry
def point_in_poly(x, y, poly):
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xi = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xi:
                inside = not inside
    return inside


def dist_to_edges(x, y, poly):
    best = math.inf
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / L2))
        best = min(best, math.hypot(x - (x1 + t * dx), y - (y1 + t * dy)))
    return best


def depth_inside(x, y, poly):
    """>0 inside (distance to the boundary), <0 outside."""
    d = dist_to_edges(x, y, poly)
    return d if point_in_poly(x, y, poly) else -d


def centroid(poly):
    return (sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly))


def patrol_points(poly, shrink):
    cx, cy = centroid(poly)
    pts = [(cx + shrink * (x - cx), cy + shrink * (y - cy)) for x, y in poly]
    pts = [p for p in pts if point_in_poly(p[0], p[1], poly)]
    return pts or [(cx, cy)]


def _chaikin_closed(pts, iters):
    for _ in range(iters):
        out = []
        n = len(pts)
        for i in range(n):
            (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % n]
            out.append((0.75 * x1 + 0.25 * x2, 0.75 * y1 + 0.25 * y2))
            out.append((0.25 * x1 + 0.75 * x2, 0.25 * y1 + 0.75 * y2))
        pts = out
    return pts


def _resample_closed(pts, step):
    n = len(pts)
    out, carry = [], 0.0
    for i in range(n):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % n]
        L = math.hypot(x2 - x1, y2 - y1)
        d = carry
        while d < L:
            f = d / L
            out.append((x1 + f * (x2 - x1), y1 + f * (y2 - y1)))
            d += step
        carry = d - L
    return out


def _smooth_loop(inset, iters, step, smooth_m):
    pts = _resample_closed(_chaikin_closed(inset, iters), 0.1)
    # wider rounding than Chaikin alone: a closed moving average (stays inside the convex inset)
    w = max(1, int(round(smooth_m / 0.1 / 2)))
    for _ in range(3):
        n = len(pts)
        pts = [(sum(pts[(i + k) % n][0] for k in range(-w, w + 1)) / (2 * w + 1),
                sum(pts[(i + k) % n][1] for k in range(-w, w + 1)) / (2 * w + 1)) for i in range(n)]
    return _resample_closed(pts, step)


def _offset_convex(poly, d):
    """Convex polygon moved inward by d (counter-clockwise result), or None if it collapses."""
    pts = [tuple(p) for p in poly]
    a2 = sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1]
             for i in range(len(pts)))
    if a2 < 0:
        pts = pts[::-1]
    n, lines = len(pts), []
    for i in range(n):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % n]
        L = math.hypot(x2 - x1, y2 - y1)
        if L < 1e-6:
            continue
        nx, ny = -(y2 - y1) / L, (x2 - x1) / L          # left normal = inward for CCW
        lines.append(((x1 + nx * d, y1 + ny * d), (x2 - x1, y2 - y1)))
    out = []
    for i in range(len(lines)):
        (p1, d1), (p2, d2) = lines[i - 1], lines[i]
        den = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(den) < 1e-9:
            return None
        t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
        out.append((p1[0] + t * d1[0], p1[1] + t * d1[1]))
    if len(out) < 3 or not all(point_in_poly(x, y, poly) for x, y in out):
        return None
    b2 = sum(out[i][0] * out[(i + 1) % len(out)][1] - out[(i + 1) % len(out)][0] * out[i][1]
             for i in range(len(out)))
    return out if b2 > 0 else None


def _smooth_loop(inset, iters, step, smooth_m):
    pts = _resample_closed(_chaikin_closed(inset, iters), 0.1)
    # wider rounding than Chaikin alone: a closed moving average (stays inside the convex inset)
    w = max(1, int(round(smooth_m / 0.1 / 2)))
    for _ in range(3):
        n = len(pts)
        pts = [(sum(pts[(i + k) % n][0] for k in range(-w, w + 1)) / (2 * w + 1),
                sum(pts[(i + k) % n][1] for k in range(-w, w + 1)) / (2 * w + 1)) for i in range(n)]
    return _resample_closed(pts, step)


def patrol_route(poly, shrink, iters=4, step=0.25, edge_m=0.6):
    """10-19: closed, rounded patrol loop inside the area (dense points, counter-clockwise).

    The area's edges moved inward by `edge_m` (keeps the loop that far from the area boundary;
    falls back to scaling by `shrink` toward the centroid for non-convex areas), corners rounded
    (Chaikin + moving average over ~1/8 of the loop), resampled every `step` m. A long, round loop
    turns slowly, so Nav2 (RPP, rotate-in-place above 45 deg) curves instead of spinning on the spot.
    """
    cx, cy = centroid(poly)
    inset = _offset_convex(poly, edge_m)
    if inset is None:
        inset = [(cx + shrink * (x - cx), cy + shrink * (y - cy)) for x, y in poly]
        a2 = sum(inset[i][0] * inset[(i + 1) % len(inset)][1] - inset[(i + 1) % len(inset)][0] * inset[i][1]
                 for i in range(len(inset)))
        if a2 < 0:
            inset = inset[::-1]
    per = sum(math.dist(inset[i], inset[(i + 1) % len(inset)]) for i in range(len(inset)))
    pts = [q for q in _smooth_loop(inset, iters, step, per / 8.0) if point_in_poly(q[0], q[1], poly)]
    return pts or [(cx, cy)]


def route_tangent(route, i, direction=1):
    """Heading of travel at route point i, going round in `direction` (+1 = list order)."""
    n = len(route)
    a, b = route[i % n], route[(i + direction) % n]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def route_nearest(route, x, y, centre=None, half=None):
    """Index of the route point nearest (x, y); with centre/half only centre-half .. centre+half (wrapping)."""
    n = len(route)
    if centre is None or half is None or 2 * half + 1 >= n:
        idx = range(n)
    else:
        idx = [(centre + k) % n for k in range(-half, half + 1)]
    return min(idx, key=lambda i: (route[i][0] - x) ** 2 + (route[i][1] - y) ** 2)


def route_entry(route, pose):
    """Where to join the loop, and which way round: (index, direction +1/-1).

    The nearest point, travelled in the direction closer to the robot's heading, so joining needs
    no big in-place turn.
    """
    i = route_nearest(route, pose[0], pose[1])
    t = route_tangent(route, i, 1)
    d = abs(math.atan2(math.sin(t - pose[2]), math.cos(t - pose[2])))
    return i, (1 if d <= math.pi / 2 else -1)


def pick_area(zones, base):
    """The robot's area among the WMC zones (2026-10-16).

    A zone belongs to the robot when its name starts with `base` ('S3 1091 영역'), so
    several can be saved ('S3 1091 영역 - 넓게', 'S3 1091 영역 - 좁게') and one chosen
    with the [사용] checkbox. Returns (zone in use | None, switched-on matches, all matches).
    With several switched on, the first (WMC order) is used and the caller warns.
    """
    def norm(t):                       # 11-08: '구역' = '영역', 띄어쓰기 차이 무시 ('S3 1091 구역' 도 1091 영역)
        return ' '.join((t or '').replace('구역', '영역').split())
    saved = [z for z in zones if norm(z.get('name')).startswith(norm(base))
             and len(z.get('points') or []) >= 3]
    on = [z for z in saved if z.get('enabled', True)]
    return (on[0] if on else None), on, saved


def pick_station(stations, name):
    """DJ: the WMC station whose name is `name` (spaces ignored) -> (x, y, yaw) or None."""
    def norm(t):
        return ''.join((t or '').split())
    for s in stations or ():
        if norm(s.get('name')) == norm(name) and s.get('x') is not None and s.get('y') is not None:
            return (float(s['x']), float(s['y']), float(s.get('yaw') or 0.0))
    return None


def door_no_forward(pose, door, stop, p):
    """DJ: True = the tracking robot must not drive forward (door limit).
    Inside door_stop_m of the door station, or already closer to the door than the station is and a step
    forward would bring it closer still. Turning is always allowed, and driving away from the door is too."""
    if pose is None or not door:
        return False
    x, y, yaw = pose
    if stop is not None and math.hypot(x - stop[0], y - stop[1]) <= p['door_stop_m']:
        return True
    d_now = -depth_inside(x, y, door)                      # distance to the door polygon (<0 inside)
    limit = -depth_inside(stop[0], stop[1], door) if stop is not None else p['door_near_m']
    s = p['door_step_m']
    d_next = -depth_inside(x + s * math.cos(yaw), y + s * math.sin(yaw), door)
    return d_now <= limit and d_next < d_now


def base_to_map(pose, bx, by):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * bx - s * by, y + s * bx + c * by)


def map_to_base(pose, mx, my):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = mx - x, my - y
    return (c * dx + s * dy, -s * dx + c * dy)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Rail:
    """DJ 2026-11-27 (3층 1116): 사용자가 수동 주행으로 기록한 순찰 선로 (s3_coord.json robots.<n>.rail).

    기록 점(0.2 m 간격)을 이동 평균으로 다듬고 step 간격으로 다시 찍은 꺾은선. s = 선로 시작부터 거리.
    문 구역(doors)에서 keep_m 안쪽 구간은 쓰지 않는다 -> [smin, smax] 만 순찰·추적 전진에 쓴다.
    """

    def __init__(self, pts, doors=(), step=0.25, smooth=5, keep_m=1.0):
        pts = [(float(p[0]), float(p[1])) for p in pts]
        k = max(0, int(smooth) // 2)
        if len(pts) > 2 * k + 1 and k:
            sm = [pts[0]]
            for i in range(1, len(pts) - 1):
                lo, hi = max(0, i - k), min(len(pts), i + k + 1)
                w = pts[lo:hi]
                sm.append((sum(q[0] for q in w) / len(w), sum(q[1] for q in w) / len(w)))
            sm.append(pts[-1])
            pts = sm
        cum = [0.0]
        for i in range(len(pts) - 1):
            cum.append(cum[-1] + math.dist(pts[i], pts[i + 1]))
        L = cum[-1]
        self.p = []
        n = max(1, int(L / step))
        j = 0
        for m in range(n + 1):
            s = min(L, m * L / n)
            while j < len(pts) - 2 and cum[j + 1] < s:
                j += 1
            seg = max(1e-9, cum[j + 1] - cum[j]) if len(pts) > 1 else 1.0
            t = 0.0 if len(pts) < 2 else (s - cum[j]) / seg
            a, b = pts[j], pts[min(j + 1, len(pts) - 1)]
            self.p.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        self.step = L / n if n else step
        self.L = L
        self.set_doors(doors, keep_m)

    def set_doors(self, doors, keep_m):
        self.doors_key = json.dumps(doors)
        ok = [all(not point_in_poly(q[0], q[1], d) and dist_to_edges(q[0], q[1], d) >= keep_m for d in doors or ())
              for q in self.p]
        good = [i for i, v in enumerate(ok) if v]
        self.imin, self.imax = (good[0], good[-1]) if good else (0, len(self.p) - 1)
        self.smin, self.smax = self.imin * self.step, self.imax * self.step

    def at(self, s):
        s = max(0.0, min(self.L, s))
        i = min(len(self.p) - 2, int(s / self.step)) if len(self.p) > 1 else 0
        if len(self.p) < 2:
            return self.p[0]
        t = (s - i * self.step) / self.step
        a, b = self.p[i], self.p[i + 1]
        return (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))

    def tangent(self, s, direction=1, look=0.5):
        """Heading of travel at s going `direction` (+1 = growing s), over the next `look` m."""
        a = self.at(s)
        b = self.at(s + direction * look)
        if math.dist(a, b) < 1e-3:
            a, b = self.at(s - direction * look), a
        return math.atan2(b[1] - a[1], b[0] - a[0])

    def carrot(self, s, d, cmax, tol):
        """How far ahead (<= cmax) a goal can be so the straight line robot -> goal stays within tol of the rail
        (shorter around bends: Nav2 drives roughly straight to the goal and would cut the corner)."""
        a = self.at(s)
        c = cmax
        while c > self.step:
            b = self.at(s + d * c)
            L = math.dist(a, b) or 1e-9
            dev = max(abs((b[0] - a[0]) * (a[1] - q[1]) - (a[0] - q[0]) * (b[1] - a[1])) / L
                      for q in (self.at(s + d * c * k / 8.0) for k in range(1, 8)))
            if dev <= tol:
                return c
            c *= 0.75
        return self.step

    def project(self, x, y):
        """(s, distance from the rail) of the nearest rail point."""
        best = (0.0, float('inf'))
        for i in range(len(self.p) - 1):
            a, b = self.p[i], self.p[i + 1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            L2 = dx * dx + dy * dy or 1e-9
            t = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / L2))
            d = math.hypot(x - a[0] - t * dx, y - a[1] - t * dy)
            if d < best[1]:
                best = ((i + t) * self.step, d)
        return best

    def used(self):
        return [[round(q[0], 3), round(q[1], 3)] for q in self.p[self.imin:self.imax + 1]]


def rail_track(rail, pose, person, p):
    """DJ: tracking on the rail (3층 1116). -> (face, fwd, why)
    face = angle to turn to (base_link, + = left); fwd = forward allowed.
      person within rail_view_deg of the rail direction toward them -> face that rail direction, forward allowed
      (robot within rail_off_m of the rail, not past the usable end, facing within rail_face_deg);
      otherwise (beside / behind) -> face the person, turn only."""
    x, y, yaw = pose
    s, off = rail.project(x, y)
    if person is None:
        return None, False, 'no person estimate'
    sp, _ = rail.project(person[0], person[1])
    d = 1 if sp >= s else -1
    h = rail.tangent(s, d)
    bp = math.atan2(person[1] - y, person[0] - x)
    if abs(_wrap(bp - h)) <= math.radians(p['rail_view_deg']):
        face = _wrap(h - yaw)
        if off > p['rail_off_m']:
            return face, False, f'{off:.2f} m off the rail'
        if (d > 0 and s >= rail.smax) or (d < 0 and s <= rail.smin):
            return face, False, 'end of the rail (door)'
        if abs(face) > math.radians(p['rail_face_deg']):
            return face, False, 'turning to the rail direction'
        return face, True, ''
    return _wrap(bp - yaw), False, 'person beside / behind: turn only'


def inside_toward(pt, poly, target=None):
    """pt if it lies inside poly, else the first point on the way to target (default centroid) that does."""
    if point_in_poly(pt[0], pt[1], poly):
        return pt
    tx, ty = target or centroid(poly)
    for k in range(1, 21):
        f = k / 20.0
        q = (pt[0] + f * (tx - pt[0]), pt[1] + f * (ty - pt[1]))
        if point_in_poly(q[0], q[1], poly):
            return q
    return (tx, ty)


# ----------------------------------------------------------------- decision (pure, testable)
class Brain:
    """Who tracks the person (DJ 당진 2026-11-27: two floors, hand-over through each floor's door).

    Each robot has its OWN map (2층 1124, 3층 1116). Positions are only ever compared inside one robot's map:
      views[n]['area']      patrol area polygon      (WMC zone 'S3 <n> 영역')
      views[n]['door']      door polygon             (WMC zone 'S3 <n> 문' -- door frame -> corridor side)
      views[n]['door_stop'] (x, y, yaw) or None       (WMC station 'S3 <n> 문앞' -- inside the area, facing the door)
    Modes: idle | patrol | track | go_door | wait_door | hold
      track      the owner follows the person (base_scanner drives; forward is blocked near the door -- Coordinator)
      hand-over  the owner's person estimate is inside its door polygon for door_hold_s, OR it was last seen within
                 door_near_m of the door and has not been seen for door_lost_s -> the owner patrols, the other
                 robot becomes the owner in go_door
      go_door    Nav2 to its own door_stop (at most door_go_timeout_s); arrives -> wait_door (at most door_wait_s)
      go_door / wait_door + the robot itself sees a person in its area or near its door -> track (= hand-over success)
      the robot that handed over sees the person inside its own area again before the receiver tracks
                 -> it takes the person back (track), the receiver patrols, the hand-over counts as failed
    """

    MODES = ('idle', 'patrol', 'track', 'go_door', 'wait_door', 'hold')

    def __init__(self, names, params, log=None):
        self.names = list(names)
        self.p = dict(DEFAULT_PARAMS, **(params or {}))
        self.log = log or (lambda kind, detail: None)
        self.running = False
        self.owner = None
        self.est = None                 # person (x, y) in est_frame's map
        self.est_t = None
        self.est_frame = None           # robot name whose map est is in
        self.modes = {n: 'idle' for n in self.names}
        self.mode_since = {n: 0.0 for n in self.names}
        self.last_locked = {n: None for n in self.names}
        self.ok_since = {n: None for n in self.names}
        self.why = {n: '' for n in self.names}
        self.door_since = None          # owner's person estimate inside its door polygon since
        self.near_door_t = None         # last time the owner saw the person within door_near_m of its door
        self.handoffs = 0               # 인계 시도 (handoff 이벤트 수)
        self.handoffs_ok = 0            # 인계 성공: 받은 로봇이 제한 시간 안에 track
        # 결과 기다리는 인계 {'to', 'from', 'n', 't', 'arrived_t'}
        self.ho_pending = None
        self.tags = {n: [] for n in self.names}       # 다음 /s3/report 답장의 HTTP 상태 문구 (Wireshark)
        self.door_note = {n: '' for n in self.names}  # 화면: '문앞으로 이동 6.2 m' / '문앞 대기 12/20 s'
        self.blocked_t = None           # 마지막 'handoff_blocked' 기록 시각

    def reset_handoffs(self):
        old = (self.handoffs, self.handoffs_ok)
        self.handoffs, self.handoffs_ok, self.ho_pending = 0, 0, None
        return old

    def _set(self, n, mode, now, why=''):
        if self.modes[n] != mode:
            self.log('mode', f'{n}: {self.modes[n]} -> {mode}' + (f' ({why})' if why else ''))
            self.modes[n] = mode
            self.mode_since[n] = now
            if mode == 'track' and self.ho_pending and self.ho_pending['to'] == n:
                self.handoffs_ok += 1
                self.tags[n].append(f'S3-TRACK #{self.ho_pending["n"]}')
                self.log('handoff_ok', f'#{self.ho_pending["n"]} {n} found the handed-over person '
                                       f'{now - self.ho_pending["t"]:.1f} s after the handover')
                self.ho_pending = None
        if mode not in ('go_door', 'wait_door'):
            self.door_note[n] = ''

    def _ho_fail(self, why):
        if self.ho_pending:
            self.log('handoff_fail', f'#{self.ho_pending["n"]} {self.ho_pending["to"]}: {why}')
            self.tags[self.ho_pending['to']].append(f'S3-FAIL #{self.ho_pending["n"]}')
            self.ho_pending = None

    def _track(self, n, pt, now, why):
        """Robot n tracks the person it sees at pt (its own map). Everybody else patrols (unless holding)."""
        if self.ho_pending and self.ho_pending['to'] != n:
            self._ho_fail(f'{n} became the owner instead')
        self.owner = n
        self.est, self.est_t, self.est_frame = pt, now, n
        self.door_since = None
        self.near_door_t = None
        self._set(n, 'track', now, why)
        for o in self.names:
            if o != n and self.modes[o] != 'hold':
                self._set(o, 'patrol', now)

    def _release(self, now, why, to='patrol'):
        self.log('release', f'{self.owner}: {why}')
        o = self.owner
        # a release of the receiver (e.g. localisation dipped) does NOT end the hand-over by itself;
        # it still counts as a success if that robot tracks before the hand-over times out
        self.owner, self.est, self.est_t, self.est_frame = None, None, None, None
        self.door_since, self.near_door_t = None, None
        if o:
            self._set(o, to, now, why)

    @staticmethod
    def _inside(pt, poly, margin=0.0):
        return bool(poly) and depth_inside(pt[0], pt[1], poly) >= margin

    @staticmethod
    def _near(pt, poly, d):
        return bool(poly) and depth_inside(pt[0], pt[1], poly) >= -d

    @staticmethod
    def _doors(v):
        """DJ: the floor's door polygons (3층 1116 = 문 A, 문 B; 2층 1124 = one)."""
        return v.get('doors') or ([v['door']] if v.get('door') else [])

    def _mine(self, v, pt, margin=0.0):
        """DJ: the person is on this robot's floor. Rail robot (3층): anywhere outside its door areas.
        Area robot (2층): inside its patrol area (by margin)."""
        if v.get('rail'):
            return not any(self._inside(pt, d) for d in self._doors(v))
        return self._inside(pt, v.get('area'), margin)

    def _near_door(self, v, pt):
        return any(self._near(pt, d, self.p['door_near_m']) for d in self._doors(v))

    def _relevant(self, v, pt):
        """A sighting this robot may react to: on its floor (area / outside the doors), or near its door."""
        return self._mine(v, pt) or self._near_door(v, pt)

    def _receiver(self, o, views):
        """판교처럼 받는 로봇이 쓸 수 있을 때만 인계: 사용 가능(hold 아님) + 자기 층 문앞 스테이션 있음."""
        for n in self.names:
            if n != o and views[n].get('available') and views[n].get('door_stop') and self.modes[n] != 'hold':
                return n
        return None

    def _blocked(self, o, now, why):
        """사람은 문 밖으로 나갔는데 받을 로봇이 없음 -> 인계 시도로 세지 않고(판교와 같음) 기록만, 한 번씩."""
        if self.blocked_t is None or now - self.blocked_t > 5.0:
            self.log('handoff_blocked', f'{o}: {why} but no robot can take it '
                                        f'({", ".join(f"{n}: {self.why.get(n) or self.modes[n]}" for n in self.names if n != o)})')
        self.blocked_t = now

    def _handover(self, o, now, why, to):
        """Owner o's person left through o's door -> robot `to` goes to its own door."""
        self.handoffs += 1
        self.log('handoff', f'#{self.handoffs} {o} -> {to}: {why}')
        self._ho_fail('next handover before it tracked')
        self.owner, self.est, self.est_t, self.est_frame = None, None, None, None
        self.door_since, self.near_door_t = None, None
        self._set(o, 'patrol', now, f'handed over to {to} ({why})')
        if to is None:
            return
        self.ho_pending = {'to': to, 'from': o, 'n': self.handoffs, 't': now, 'arrived_t': None}
        self.tags[to].append(f'S3-ACQUIRE #{self.handoffs}')
        self.owner = to
        self._set(to, 'go_door', now, f'handover from {o}: go to the door')

    def step(self, now, views):
        """views[name] = {'available', 'why', 'locked', 'area', 'door', 'door_stop', 'pose',
                          'locked_map': (x,y)|None, 'seen_map': [(x,y),..]}   (all in that robot's own map)"""
        p = self.p
        if not self.running:
            self._ho_fail('scenario stopped')
            self.owner, self.est, self.est_t, self.est_frame = None, None, None, None
            self.door_since, self.near_door_t = None, None
            for n in self.names:
                self._set(n, 'idle', now)
                self.ok_since[n] = None
            return
        for n, v in views.items():
            if v.get('locked_map') is not None or v.get('locked'):
                self.last_locked[n] = now
        seen = {n: [] for n in self.names}                 # n -> [(pt, locked?)] in n's own map, locked first
        for n, v in views.items():
            if not v.get('available'):
                continue
            if v.get('locked_map') is not None:
                seen[n].append((tuple(v['locked_map']), True))
            for pt in v.get('seen_map') or ():
                seen[n].append((tuple(pt), False))

        # health (판교 그대로): an untrusted robot HOLDS still; an owner locked on the person keeps tracking
        for n in self.names:
            v = views[n]
            if v.get('available'):
                self.why[n] = ''
                if self.ok_since[n] is None:
                    self.ok_since[n] = now
                if self.modes[n] == 'idle':
                    self._set(n, 'patrol', now, 'scenario running')
                elif self.modes[n] == 'hold' and now - self.ok_since[n] >= p['hold_recover_s']:
                    self._set(n, 'patrol', now, f'healthy again for {p["hold_recover_s"]:.0f} s')
                continue
            self.ok_since[n] = None
            self.why[n] = v.get('why') or 'not available'
            if n == self.owner and self.modes[n] == 'track' and v.get('locked'):
                continue                       # still locked on the person: tracking needs no map
            if n == self.owner:
                self._release(now, f'owner not usable ({self.why[n]})', to='hold')
            elif self.modes[n] != 'hold':
                self._set(n, 'hold', now, self.why[n])

        # ---- pending hand-over: time limits (이동 상한 / 문앞 도착 후 대기)
        ho = self.ho_pending
        if ho:
            r = ho['to']
            if ho['arrived_t'] is None and now - ho['t'] > p['door_go_timeout_s']:
                self._ho_fail(f'did not reach the door in {p["door_go_timeout_s"]:.0f} s')
                if self.owner == r and self.modes[r] in ('go_door', 'wait_door'):
                    self._release(now, 'did not reach the door in time')
            elif ho['arrived_t'] is not None and now - ho['arrived_t'] > p['door_wait_s']:
                self._ho_fail(f'not found within {p["door_wait_s"]:.0f} s at the door')
                if self.owner == r and self.modes[r] in ('go_door', 'wait_door'):
                    self._release(now, f'nobody came through the door in {p["door_wait_s"]:.0f} s')

        # ---- the robot that handed over sees the person back on its own floor -> takes it back (실패 기록)
        ho = self.ho_pending
        if ho and self.modes.get(ho['from']) == 'patrol':
            f, vf = ho['from'], views[ho['from']]
            back = [pt for pt, _ in seen[f] if self._mine(vf, pt, p['reclaim_margin_m'])]
            if back:
                self._ho_fail(f'the person came back to {f}\'s floor')
                if self.owner == ho['to'] and self.modes[ho['to']] in ('go_door', 'wait_door'):
                    self._release(now, f'the person came back to {f}\'s floor')
                self._track(f, back[0], now, f'{f} sees the person back in its area')
                return

        o = self.owner
        if o is None:
            # first sighting: a robot that sees a person inside its OWN area tracks it
            for n in self.names:
                if self.modes[n] == 'hold':
                    continue
                own = [pt for pt, _ in seen[n] if self._mine(views[n], pt)]
                if own:
                    self._track(n, own[0], now, f'saw a person in its area at ({own[0][0]:.2f}, {own[0][1]:.2f})')
                    self.log('assign', f'owner {n} (tracking)')
                    return
            return

        mode = self.modes[o]
        v = views[o]

        # ---- receiver on its way / waiting: the first person it sees near its door or in its area -> track
        if mode in ('go_door', 'wait_door'):
            mine = [pt for pt, _ in seen[o] if self._relevant(v, pt)]
            if mine:
                self._track(o, mine[0], now, ('saw the person while going to the door' if mode == 'go_door'
                                              else 'saw the person at the door'))
                return
            ho = self.ho_pending
            ds, pose = v.get('door_stop'), v.get('pose')
            dist = None if ds is None or pose is None else math.hypot(pose[0] - ds[0], pose[1] - ds[1])
            if mode == 'go_door':
                if v.get('arrived') or (dist is not None and dist <= p['door_arrive_m']):
                    if ho and ho['to'] == o and ho['arrived_t'] is None:
                        ho['arrived_t'] = now
                    self._set(o, 'wait_door', now, 'arrived at the door' + (f' ({dist:.2f} m)' if dist is not None else ''))
                else:
                    self.door_note[o] = ('문앞 스테이션 없음' if ds is None else
                                         f'문앞으로 이동 {dist:.1f} m' if dist is not None else '문앞으로 이동')
            if self.modes[o] == 'wait_door':
                t0 = (ho or {}).get('arrived_t') or self.mode_since[o]
                self.door_note[o] = f'문앞 대기 {now - t0:.0f}/{p["door_wait_s"]:.0f} s'
            return

        if mode != 'track':
            return

        # ---- owner tracking: update the person estimate from its own sightings
        own = [pt for pt, lk in seen[o] if lk] or [pt for pt, _ in seen[o]
                                                     if self.est is None or math.hypot(pt[0] - self.est[0], pt[1] - self.est[1]) <= p['est_update_m']]
        if own:
            self.est, self.est_t, self.est_frame = own[0], now, o
            if self._near_door(v, self.est):
                self.near_door_t = now
        door = self._doors(v)
        fresh = self.est is not None and self.est_t is not None and now - self.est_t <= 0.5
        # ① 문 구역 안에 door_hold_s 이상 (DJ: 문이 여러 개면 어느 문이든 -- 3층 문 A·B)
        if door and fresh and any(self._inside(self.est, d) for d in door):
            if self.door_since is None:
                self.door_since = now
            if now - self.door_since >= p['door_hold_s']:
                why = f'person in the door area for {p["door_hold_s"]:.0f} s at ({self.est[0]:.2f}, {self.est[1]:.2f})'
                to = self._receiver(o, views)
                if to is None:
                    self._blocked(o, now, why)
                else:
                    return self._handover(o, now, why, to)
        elif fresh:
            self.door_since = None
        # ② 문 근처에서 마지막으로 보이고 door_lost_s 동안 안 보임
        if (door and self.near_door_t is not None and self.est_t is not None and self.est_t <= self.near_door_t
                and now - self.near_door_t >= p['door_lost_s']):
            why = f'lost the person {p["door_lost_s"]:.0f} s after seeing it near the door'
            to = self._receiver(o, views)
            if to is None:
                self._blocked(o, now, why)
            else:
                return self._handover(o, now, why, to)

        # ---- lost (판교 그대로)
        ll = self.last_locked.get(o)
        if (now - self.mode_since[o] > p['track_grace_s']
                and (ll is None or now - ll > p['track_lost_s'])):
            self._release(now, f'lost the person for {p["track_lost_s"]:.0f} s',
                          to='patrol' if views[o].get('available') else 'hold')

    def snapshot(self):
        ho = self.ho_pending
        return {'running': self.running, 'owner': self.owner, 'why': dict(self.why),
                'person': [round(self.est[0], 3), round(self.est[1], 3)] if self.est else None,
                'person_frame': self.est_frame,
                'person_age_s': None, 'modes': dict(self.modes), 'handoffs': self.handoffs,
                'handoffs_ok': self.handoffs_ok, 'handoff_pending': bool(ho),
                'handover': ({'from': ho['from'], 'to': ho['to'], 'n': ho['n'], 'since_s': None,
                              'arrived': ho['arrived_t'] is not None} if ho else None),
                'door_note': dict(self.door_note)}



# ----------------------------------------------------------------- I/O
def http_json(url, body=None, timeout=2.0):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method='GET' if body is None else 'POST',
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read() or b'{}')


class RobotLink:
    def __init__(self, name, cfg):
        self.name = name
        self.wmc = cfg['wmc'].rstrip('/')
        self.steer_req = None           # 11-08: '자세준비' wheel alignment request id (robot runs s3_steer_home.sh)
        self.posture_cfg = dict(cfg.get('posture') or {})   # 11-08: 로봇별 자세 (s3_coord.json robots.<n>.posture)
        self.zone_name = cfg['zone']
        # DJ: 층·문 구역·문앞 스테이션 (그 로봇 WMC 에서 이름으로 찾는다)
        self.floor = cfg.get('floor') or name
        self.label = cfg.get('label') or name          # DJ: 화면 표시 (1124 = Robot 1 = 판교 1091 자리)
        self.view_name = cfg.get('view_name') or name  # DJ: VisionAI :8011 /view/<이름> (1124 는 IP 로 잡힘)
        self.door_name = cfg.get('door_zone') or f'S3 {name} 문'
        self.stop_name = cfg.get('door_station') or f'S3 {name} 문앞'
        self.door = None            # [[x, y], ..] door polygon (the first one)
        self.doors = []             # DJ 11-27: every switched-on door zone 'S3 <n> 문…' (3층 = 문 A, 문 B)
        self.rail_file = cfg.get('rail')   # DJ 11-27: recorded patrol rail (json {'points': [[x, y, ..], ..]})
        self.rail = None            # Rail
        self.rail_err = ''
        self.rail_face = None       # last face angle sent to base_scanner (rad, base_link) while tracking on the rail
        self.rail_why = ''
        self.door_stop = None       # (x, y, yaw) door station
        self.door_meta = None
        self.no_forward = False     # last door-limit flag sent to base_scanner
        self.state = None           # last /api/state subset
        self.state_t = 0.0
        self.state_err = ''
        self.area = None
        self.area_meta = None
        self.area_warn = 0
        self.report = None
        self.report_t = 0.0
        self.nav_goal = None        # last goal we sent (x, y, yaw)
        self.nav_goal_t = 0.0
        self.nav_note = ''
        self.cancel_t = None
        self.patrol_i = -1
        self.patrol_key = None
        self.domain = cfg.get('domain')     # ROS domain for direct Nav2 goals (None = old /api/nav/goal path)
        self.good = collections.deque(maxlen=60)   # (t, pose) while localisation was good
        self.last_pt = None                 # (t, pose) of the previous poll
        self.reloc = False                  # pose-jump recovery running
        self.settled = True                 # 10-19: map pose usable for decisions (not mid pivot re-align)
        self.live = (0.0, [])               # 10-19: (t, [map xy]) what this robot sees right now (page only)
        self.route = None                   # 10-19: smooth patrol loop
        self.route_i = None                 # current carrot index on it
        self.route_dir = 1
        self.prog = None                    # (t, pose) of the last real progress (stall check)

    def pose(self):
        s = self.state or {}
        return tuple(s['pose']) if s.get('pose') else None

    def loc_ok(self, loc_min):
        s = self.state or {}
        return s.get('loc') is not None and s['loc'] >= loc_min


class Coordinator:
    def __init__(self, cfg, log_dir):
        self.cfg = cfg
        self.robots = {n: RobotLink(n, c) for n, c in cfg['robots'].items()}
        self.events = collections.deque(maxlen=200)
        self.log_dir = log_dir
        self.lock = threading.RLock()
        self.brain = Brain(self.robots.keys(), cfg.get('params'), self._event)
        self.nav_enabled = False
        # 11-09: 판정 화면 ⓪ 점검 / ① 추적 켜기 -- 로봇 역터널 ssh (robot_remote.py)
        from robot_remote import RobotRemote
        self.remotes = {n: RobotRemote(n, c.get('ssh_port'), event=self._event)
                        for n, c in cfg['robots'].items() if c.get('ssh_port')}
        self.precheck_res = None
        self.precheck_busy = False
        # 11-10: 회차 기록 (시작~정지 1회마다 로그 폴더). 판정과 무관 -- 오류는 이벤트로만 남김
        from run_recorder import RunRecorder
        self.recorder = RunRecorder(
            [{'name': n, 'ssh_port': c.get('ssh_port'), 'domain': c.get('domain'), 'ue_ip': c.get('ue_ip')}
             for n, c in cfg['robots'].items()],
            runs_dir=cfg.get('runs_dir', '/runs'), yolo_log=cfg.get('yolo_access_log', '/groot_logs/visionai_person_access.jsonl'),
            record_topics=cfg.get('record_topics', True), log=self._event)
        os.makedirs(log_dir, exist_ok=True)
        # Nav2 HTTP calls run on their own thread: never block reports while holding the lock
        self._navq = queue.Queue()
        threading.Thread(target=self._nav_worker, daemon=True).start()
        for r in self.robots.values():                     # DJ 11-27: recorded patrol rail
            if r.rail_file:
                path = r.rail_file if os.path.isabs(r.rail_file) else os.path.join(cfg.get('_dir', '.'), r.rail_file)
                try:
                    pts = json.load(open(path, encoding='utf-8'))['points']
                    r.rail = Rail(pts, (), self.brain.p['rail_step_m'], keep_m=self.brain.p['rail_keep_m'])
                    self._event('rail', f'{r.name}: rail {os.path.basename(path)} {len(pts)} points, {r.rail.L:.1f} m')
                except (OSError, ValueError, KeyError, TypeError, IndexError) as e:
                    r.rail_err = f'rail {path}: {e}'[:160]
                    self._event('rail', f'{r.name}: {r.rail_err}')
        self.navs = {}
        for n, r in self.robots.items():
            if r.domain is None:
                continue
            try:
                from nav_direct import DirectNav
                self.navs[n] = DirectNav(r.domain)
            except Exception as e:                    # noqa: BLE001
                self._event('nav_error', f'{n}: direct Nav2 client for domain {r.domain} failed: {e}'[:200])

    def _nav_worker(self):
        while True:
            r, path, body = self._navq.get()
            try:
                http_json(r.wmc + path, body, timeout=3.0)
            except urllib.error.HTTPError as e:
                try:
                    msg = json.loads(e.read() or b'{}').get('error') or str(e)
                except ValueError:
                    msg = str(e)
                with self.lock:
                    r.nav_note = f'{path}: {msg}'[:160]
                self._event('nav_error', f'{r.name} {path}: {msg}'[:200])
            except (urllib.error.URLError, OSError, ValueError) as e:
                with self.lock:
                    r.nav_note = f'{path}: {e}'[:160]
                self._event('nav_error', f'{r.name} {path}: {e}'[:200])

    # ---- log
    def _event(self, kind, detail):
        e = {'t': time.time(), 'event': kind, 'detail': detail}
        self.events.append(e)
        rec = getattr(self, 'recorder', None)               # 11-10: 기록 중인 회차에도 같은 줄
        if rec is not None:
            try:
                rec.on_event(e)
            except Exception:                                # noqa: BLE001
                pass
        print(f"[s3] {time.strftime('%H:%M:%S')} {kind} {detail}", flush=True)
        try:
            with open(os.path.join(self.log_dir, time.strftime('s3_coord_%Y%m%d.jsonl')), 'a') as f:
                f.write(json.dumps(e, ensure_ascii=False) + '\n')
        except OSError:
            pass

    # ---- polling WMC
    def poll_loop(self):
        n_db = 0
        while True:
            for r in self.robots.values():
                try:
                    s = http_json(r.wmc + '/api/state', timeout=2.0)
                    st = s.get('stack') or {}
                    rb = s.get('robot') or {}
                    with self.lock:
                        r.state = {'pose': rb.get('pose'), 'loc': rb.get('loc_score'),
                                   'stack': st.get('mode'), 'map': st.get('map'),
                                   'nav': (s.get('nav') or {}).get('state'),
                                   'nav_ready': (s.get('nav') or {}).get('ready'),
                                   'nav_error': (s.get('nav') or {}).get('error'),
                                   'mission': (s.get('mission') or {}).get('state'),
                                   'map_meta': s.get('map'),
                                   'odom_guard': rb.get('odom_guard'),
                                   'body': (s.get('body') or {}).get('joints')}
                        r.state_t, r.state_err = time.time(), ''
                    self._jump_check(r, time.time())
                except (urllib.error.URLError, OSError, ValueError) as e:
                    with self.lock:
                        r.state_err = str(e)[:120]
                if n_db % max(1, int(round(2.0 / self.brain.p['poll_s']))) == 0:
                    try:
                        db = http_json(r.wmc + '/api/db', timeout=2.0)
                        z, on, saved = pick_area(db.get('zones', []), r.zone_name)
                        if r.rail_file:                    # DJ 11-27: rail robot -- patrol on the rail, no area
                            z, on = None, []
                        area = [[float(x), float(y)] for x, y in z['points']] if z else None
                        with self.lock:
                            used = z.get('name').strip() if z else None
                            if area != r.area or used != (r.area_meta or {}).get('name'):
                                self._event('area', f"{r.name}: " + (f"using '{used}' ({len(area)} points)" if z
                                                                     else 'rail robot -- no area (floor = outside its doors)'
                                                                     if r.rail_file
                                                                     else f"none ('{r.zone_name}…' with [사용] on)"))
                                r.patrol_key = None
                            if len(on) > 1 and r.area_warn != len(on):
                                self._event('area_warning', f"{r.name}: {len(on)} areas named '{r.zone_name}…' are "
                                                            f"switched on -- using the first ('{used}'). Keep only one on.")
                            r.area_warn = len(on) if len(on) > 1 else 0
                            r.area = area
                            r.area_meta = ({'name': used, 'type': z.get('type'), 'speed_percent': z.get('speed_percent'),
                                            'on': [x.get('name').strip() for x in on],
                                            'saved': [x.get('name').strip() for x in saved]}
                                           if z else {'name': None, 'on': [],
                                                      'saved': [x.get('name').strip() for x in saved]})
                        # DJ: 문 구역 (구역) + 문앞 (스테이션)
                        dz, don, _ = pick_area(db.get('zones', []), r.door_name)
                        door = [[float(x), float(y)] for x, y in dz['points']] if dz else None
                        doors = [[[float(x), float(y)] for x, y in z['points']] for z in don]
                        stop = pick_station(db.get('stations', []), r.stop_name)
                        with self.lock:
                            if doors != r.doors or stop != r.door_stop:
                                self._event('door', f"{r.name}: door " + (', '.join(f"'{z.get('name').strip()}'" for z in don)
                                                                           if don else f"none ('{r.door_name}')")
                                            + ", stop " + (f"({stop[0]:.2f}, {stop[1]:.2f}, {math.degrees(stop[2]):.0f} deg)"
                                                           if stop else f"none ('{r.stop_name}')"))
                            r.door, r.doors, r.door_stop = door, doors, stop
                            if r.rail is not None and json.dumps(doors) != r.rail.doors_key:
                                r.rail.set_doors(doors, self.brain.p['rail_keep_m'])
                                r.route = None
                                self._event('rail', f'{r.name}: usable rail s = {r.rail.smin:.1f} .. {r.rail.smax:.1f} m '
                                                    f'of {r.rail.L:.1f} m ({self.brain.p["rail_keep_m"]:.1f} m off the doors)')
                            r.door_meta = {'door': dz.get('name').strip() if dz else None, 'door_on': len(don),
                                           'doors': [z.get('name').strip() for z in don],
                                           'stop': r.stop_name if stop else None}
                    except (urllib.error.URLError, OSError, ValueError, KeyError, TypeError):
                        pass
            n_db += 1
            time.sleep(self.brain.p['poll_s'])

    # ---- pose-jump guard (2026-10-16; replaces the scenario-3 WMC's odom_guard)
    def _jump_check(self, r, now):
        st = r.state or {}
        pose, loc = st.get('pose'), st.get('loc')
        if not pose:
            return
        pose = tuple(pose)
        p = self.brain.p
        with self.lock:
            prev, r.last_pt = r.last_pt, (now, pose)
            if loc is not None and loc >= p['loc_min'] and not r.reloc:
                r.good.append((now, pose))
            if not self.brain.running or r.reloc or prev is None or now - prev[0] > 1.5:
                return
            d = _m.hypot(pose[0] - prev[1][0], pose[1] - prev[1][1])
            da = abs(_m.atan2(_m.sin(pose[2] - prev[1][2]), _m.cos(pose[2] - prev[1][2])))
            if not ((d > p['jump_m'] or da > p['jump_rad']) and (loc is None or loc < p['loc_min'])):
                return
            good = [q for t, q in r.good if t <= now - 1.0]
            if not good:
                self._event('reloc', f'{r.name}: pose jumped {d:.2f} m / {_m.degrees(da):.0f} deg, no good pose '
                                     f'to go back to -- needs [초기위치]')
                return
            r.reloc = True
        threading.Thread(target=self._relocalise, args=(r, good[-1], d, da), daemon=True).start()

    def _relocalise(self, r, gp, d, da):
        p = self.brain.p
        try:
            self._event('reloc', f'{r.name}: pose jumped {d:.2f} m / {_m.degrees(da):.0f} deg with localisation lost '
                                 f'-> back to ({gp[0]:.2f}, {gp[1]:.2f}, {_m.degrees(gp[2]):.0f} deg)')
            with self.lock:
                if r.name in self.navs:
                    self.navs[r.name].cancel()
                r.nav_goal = None
            time.sleep(1.5)
            http_json(r.wmc + '/api/nav/initialpose', {'x': gp[0], 'y': gp[1], 'yaw': gp[2]}, timeout=5.0)
            time.sleep(3.0)
            res = http_json(r.wmc + '/api/nav/auto_localize', {'apply': False}, timeout=30.0)
            mv, tn = float(res.get('moved') or 0.0), abs(float(res.get('turned_deg') or 0.0))
            if res.get('confident') and res.get('pose') and mv <= p['reloc_max_move_m'] and tn <= p['reloc_max_turn_deg']:
                x, y, t = res['pose']
                http_json(r.wmc + '/api/nav/initialpose', {'x': x, 'y': y, 'yaw': t}, timeout=5.0)
                self._event('reloc', f'{r.name}: auto-localise {mv:.2f} m / {tn:.0f} deg applied (score {res.get("score")})')
            else:
                self._event('reloc', f'{r.name}: auto-localise result not used ({mv:.2f} m / {tn:.0f} deg, '
                                     f'confident={res.get("confident")}) -- kept the re-seeded pose')
            time.sleep(2.0)
        except (urllib.error.URLError, OSError, ValueError, KeyError, TypeError) as e:
            self._event('reloc', f'{r.name}: relocalise failed: {e}'[:200])
        finally:
            with self.lock:
                r.reloc = False
                r.last_pt = None

    # ---- views for the brain
    def _health(self, r, now):
        """'' if this robot can be trusted with a map position and Nav2, else the reason (shown on the page)."""
        p = self.brain.p
        st = r.state or {}
        if r.report is None or now - r.report_t > p['report_fresh_s']:
            return 'no report from base_scanner'
        if (r.report or {}).get('stopped'):
            return 'base_scanner stopped'
        if r.rail_file and r.rail is None:
            return r.rail_err or 'no rail'
        if r.area is None and r.rail is None:
            return 'no area'
        if r.pose() is None:
            return 'no pose'
        if (st.get('odom_guard') or {}).get('recovering') or r.reloc:
            return 'pose jump -- relocalising'
        if r.name in self.navs and self.nav_enabled and not self.navs[r.name].ready():
            return f'Nav2 navigate_to_pose not reachable on domain {r.domain}'
        if not r.loc_ok(p['loc_min']):
            return f"localisation {st.get('loc')} < {p['loc_min']}"
        if self.nav_enabled and (st.get('stack') != 'nav' or not st.get('nav_ready')):
            return f"Nav2 not ready (stack={st.get('stack')})"
        return ''

    def _pose_settled(self, r):
        """10-19: False right after the swerve pivots re-aligned or while turning fast (map pose is off then)."""
        p, rep = self.brain.p, (r.report or {})
        q = rep.get('pivot_quiet_s')
        if q is not None and p['pose_settle_s'] > 0 and q < p['pose_settle_s']:
            return False
        return abs(rep.get('wz') or 0.0) <= p['pose_max_wz']

    def _views(self, now):
        p = self.brain.p
        views = {}
        for n, r in self.robots.items():
            pose = r.pose()
            fresh = r.report is not None and now - r.report_t <= p['report_fresh_s']
            why = self._health(r, now)
            ok = not why
            locked = bool(fresh and not (r.report or {}).get('stopped') and (r.report or {}).get('locked'))
            v = {'available': ok, 'why': why, 'locked': locked, 'area': r.area, 'locked_map': None, 'seen_map': [],
                 'pose': pose, 'door': r.door, 'doors': r.doors, 'door_stop': r.door_stop,
                 'rail': r.rail is not None,
                 # DJ: Nav2 reached the door station goal we sent
                 'arrived': bool(r.door_stop and r.nav_goal and tuple(r.nav_goal) == tuple(r.door_stop)
                                 and self._nav_state(r) == 'succeeded')}
            r.settled = self._pose_settled(r)
            if ok and r.settled:
                rep = r.report
                if rep.get('locked') and rep.get('target_xy'):
                    v['locked_map'] = base_to_map(pose, *rep['target_xy'])
                v['seen_map'] = [base_to_map(pose, q[0], q[1]) for q in rep.get('persons') or []]
            if fresh and pose is not None:          # 10-19: live sightings for the page (even when not used)
                rep = r.report or {}
                r.live = (now, [base_to_map(pose, q[0], q[1]) for q in rep.get('persons') or []])
            views[n] = v
        return views

    def decide_loop(self):
        while True:
            now = time.time()
            with self.lock:
                self.brain.step(now, self._views(now))
                for r in self.robots.values():
                    self._nav_manage(r, now)
            time.sleep(0.2)

    # ---- Nav2 through the robot's scenario-3 WMC
    def _nav_post(self, r, path, body):
        """Queue a Nav2 call to the robot's scenario-3 WMC (sent by _nav_worker). Rehearsal: not sent."""
        if not self.nav_enabled:
            return {'dry': True}
        self._navq.put((r, path, body))
        return {'queued': True}

    def _goal(self, r, x, y, yaw, why, now):
        r.nav_goal, r.nav_goal_t = (x, y, yaw), now
        nav = self.navs.get(r.name)
        if nav is not None:
            res = {'dry': True} if not self.nav_enabled else {'direct': nav.goal(x, y, yaw)}
        else:
            res = self._nav_post(r, '/api/nav/goal', {'x': x, 'y': y, 'yaw': yaw})
        r.nav_note = (f'{"(rehearsal, not sent) " if not self.nav_enabled else ""}{why} '
                      f'-> ({x:.2f}, {y:.2f})') if res is not None else r.nav_note
        if self.nav_enabled or not why.startswith('patrol'):
            self._event('nav', f'{r.name}: {r.nav_note}')

    def _cancel(self, r, now, why):
        nav = self.navs.get(r.name)
        if nav is not None:
            nav.cancel()                          # only our own goal -- never the senior's
        else:
            self._nav_post(r, '/api/nav/cancel', {})
        r.nav_goal, r.cancel_t = None, now
        self._event('nav', f'{r.name}: cancel ({why})')

    def _nav_busy(self, r):
        nav = self.navs.get(r.name)
        if nav is not None:
            return nav.busy()
        return (r.state or {}).get('nav') not in DONE_NAV

    def _nav_state(self, r):
        """DJ: 'idle' | 'sending' | 'active' | 'succeeded' | 'failed' | 'canceled' (direct client or the WMC's)."""
        nav = self.navs.get(r.name)
        return nav.state if nav is not None else (r.state or {}).get('nav')

    def _wheels_free(self, r, now):
        """True once Nav2 is certainly not driving this robot (safe to give base_scanner the wheels)."""
        if not self.nav_enabled:
            return True
        if r.cancel_t is None or now - r.cancel_t < self.brain.p['nav_cancel_settle_s']:
            return False
        return not self._nav_busy(r) or now - r.cancel_t >= 2.0

    def _nav_manage(self, r, now):
        mode = self.brain.modes[r.name]
        pose = r.pose()
        if mode != 'patrol':
            r.route_i = None                  # 10-19: rejoin the loop later from wherever the robot is then
        if mode in ('idle', 'track', 'hold'):
            if r.cancel_t is None:                # entering idle/track/hold: stop Nav2 once
                if r.nav_goal is not None or (self.nav_enabled and self._nav_busy(r)):
                    self._cancel(r, now, mode)
                else:
                    r.cancel_t = now - 60.0       # nothing was driving
            return
        r.cancel_t = None
        ack = (r.report or {}).get('mode_ack')
        if ack == 'track':                    # base_scanner still driving -> do not start Nav2 yet
            r.nav_note = 'waiting for base_scanner to stop driving'
            return
        if pose is None or (r.area is None and r.rail is None):
            r.nav_note = 'no pose or no area'
            return
        st = r.state or {}
        if self.nav_enabled and (st.get('stack') != 'nav' or not st.get('nav_ready')):
            r.nav_note = f"Nav2 not ready (stack={st.get('stack')}, ready={st.get('nav_ready')})"
            return
        if mode == 'patrol':
            if r.rail is not None:
                self._patrol_rail(r, pose, now)
            else:
                self._patrol(r, pose, now)
        elif mode == 'go_door':
            # DJ: 판교 acquire(사람 위치 1.5 m 앞) 대신 자기 층 문앞 스테이션으로 (위치·방향 그대로)
            ds = r.door_stop
            if ds is None:
                r.nav_note = f"no door station '{r.stop_name}'"
                return
            if r.nav_goal is None or tuple(r.nav_goal) != tuple(ds):
                self._goal(r, ds[0], ds[1], ds[2], 'handover: go to the door', now)
            elif (not self._nav_busy(r) and self._nav_state(r) != 'succeeded'
                  and now - r.nav_goal_t >= self.brain.p['door_regoal_s']):
                self._goal(r, ds[0], ds[1], ds[2], f'handover: go to the door again (Nav2 {self._nav_state(r)})', now)
        # wait_door: no new goal -- the robot stands at the door station facing the door (base_scanner passive)

    def _patrol(self, r, pose, now):
        """10-19 smooth patrol: keep a goal patrol_carrot_m ahead of the robot on the rounded loop."""
        p = self.brain.p
        key = json.dumps(r.area)
        if key != r.patrol_key or r.route is None:
            r.patrol_key = key
            r.route = patrol_route(r.area, p['patrol_shrink'], p['patrol_smooth_iter'], p['patrol_step_m'])
            r.route_i, r.nav_goal, r.prog = None, None, None
        route, n = r.route, len(r.route)
        k = max(1, int(round(p['patrol_carrot_m'] / p['patrol_step_m'])))
        if r.route_i is None:                                  # join the loop
            j, r.route_dir = route_entry(route, pose)
            r.route_i, r.prog = (j + r.route_dir * k) % n, (now, pose)
            return self._patrol_goal(r, now, 'patrol: join loop')
        if r.prog is None or math.hypot(pose[0] - r.prog[1][0], pose[1] - r.prog[1][1]) >= p['patrol_stall_m']:
            r.prog = (now, pose)
        if not self.nav_enabled:                               # rehearsal: walk the carrot on by itself
            if now - r.nav_goal_t >= 2.0:
                r.route_i = (r.route_i + r.route_dir * 2) % n
                self._patrol_goal(r, now, 'patrol')
            return
        if now - r.prog[0] > p['patrol_stall_s']:              # blocked: skip ahead
            r.route_i = (r.route_i + r.route_dir * int(round(p['patrol_skip_m'] / p['patrol_step_m']))) % n
            r.prog = (now, pose)
            self._event('patrol', f'{r.name}: no progress for {p["patrol_stall_s"]:.0f} s -- skip '
                                  f'{p["patrol_skip_m"]:.1f} m ahead on the loop')
            return self._patrol_goal(r, now, 'patrol: skip ahead')
        # where the robot is on the loop: search near the current carrot only, so it never jumps across
        j = route_nearest(route, pose[0], pose[1], r.route_i, 2 * k + 4)
        want = (j + r.route_dir * k) % n
        ahead = ((want - r.route_i) * r.route_dir) % n           # carrot steps forward (0 if behind)
        moved = ahead * p['patrol_step_m'] if ahead < n // 2 else 0.0
        idle = not self._nav_busy(r) and now - r.nav_goal_t > 2.0
        if moved >= p['patrol_regoal_m'] and now - r.nav_goal_t >= p['patrol_regoal_min_s']:
            r.route_i = want
            self._patrol_goal(r, now, 'patrol')
        elif idle or now - r.nav_goal_t > p['patrol_goal_timeout_s']:
            r.route_i = (r.route_i + r.route_dir * k) % n     # goal reached/failed: push the carrot on
            self._patrol_goal(r, now, 'patrol')

    def _patrol_rail(self, r, pose, now):
        """DJ 11-27 (3층 1116): back and forth on the recorded rail. Goal = rail point rail_carrot_m ahead of the
        robot (r.route_i holds the goal's s); within rail_end_m of a usable end (rail_keep_m off the doors) it turns
        back. Nav2 (RPP: straight + turn, no sideways, rotate in place above ~30 deg) does the driving."""
        p, rail = self.brain.p, r.rail
        s, _ = rail.project(pose[0], pose[1])
        lo, hi, end = rail.smin, rail.smax, p['rail_end_m']
        if r.route_i is None:                                  # join: inward at an end, else the way it faces
            if s <= lo + end:
                r.route_dir = 1
            elif s >= hi - end:
                r.route_dir = -1
            else:
                r.route_dir = 1 if abs(_wrap(rail.tangent(s, 1) - pose[2])) <= math.pi / 2 else -1
            r.prog = (now, pose)
            return self._rail_goal(r, s + r.route_dir * self._rail_carrot(r, s, r.route_dir), now, 'patrol: join the rail')
        d = r.route_dir
        if not self.nav_enabled:                               # rehearsal: walk the goal on by itself
            if now - r.nav_goal_t >= 2.0:
                nxt = r.route_i + d * 0.5
                if (d > 0 and nxt > hi) or (d < 0 and nxt < lo):
                    r.route_dir = d = -d
                    nxt = r.route_i + d * 0.5
                self._rail_goal(r, nxt, now, 'patrol')
            return
        moved = math.hypot(pose[0] - r.prog[1][0], pose[1] - r.prog[1][1]) if r.prog else 1e9
        turned = abs(_wrap(pose[2] - r.prog[1][2])) if r.prog else 1e9
        if r.prog is None or moved >= p['patrol_stall_m'] or turned >= 0.2:   # turning in place is progress too
            r.prog = (now, pose)
        at_end = (d > 0 and (s >= hi - end or r.route_i >= hi and not self._nav_busy(r) and now - r.nav_goal_t > 2.0)) \
            or (d < 0 and (s <= lo + end or r.route_i <= lo and not self._nav_busy(r) and now - r.nav_goal_t > 2.0))
        if at_end:
            r.route_dir = -d
            r.prog = (now, pose)
            self._event('patrol', f'{r.name}: end of the rail (s={s:.1f} m) -- back the other way')
            return self._rail_goal(r, s - d * self._rail_carrot(r, s, -d), now, 'patrol: turn back')
        if now - r.prog[0] > p['patrol_stall_s']:              # blocked: skip ahead on the rail
            r.prog = (now, pose)
            self._event('patrol', f'{r.name}: no progress for {p["patrol_stall_s"]:.0f} s -- skip '
                                  f'{p["patrol_skip_m"]:.1f} m ahead on the rail')
            return self._rail_goal(r, r.route_i + d * p['patrol_skip_m'], now, 'patrol: skip ahead')
        c = self._rail_carrot(r, s, d)
        want = s + d * c
        ahead = (min(hi, max(lo, want)) - r.route_i) * d
        idle = not self._nav_busy(r) and now - r.nav_goal_t > 2.0
        if ahead >= min(p['patrol_regoal_m'], c / 2) and now - r.nav_goal_t >= p['patrol_regoal_min_s']:
            self._rail_goal(r, want, now, 'patrol')
        elif idle or now - r.nav_goal_t > p['patrol_goal_timeout_s']:
            self._rail_goal(r, max(want, r.route_i + d * c) if d > 0 else min(want, r.route_i + d * c), now, 'patrol')

    def _rail_carrot(self, r, s, d):
        p = self.brain.p
        return r.rail.carrot(s, d, p['rail_carrot_m'], p['rail_chord_tol_m'])

    def _rail_goal(self, r, s, now, why):
        rail = r.rail
        s = min(rail.smax, max(rail.smin, s))
        r.route_i = s
        x, y = rail.at(s)
        yaw = rail.tangent(s, r.route_dir)
        self._goal(r, x, y, yaw, f'{why} s={s:.1f}/{rail.smax:.1f} m', now)

    def _patrol_goal(self, r, now, why):
        x, y = r.route[r.route_i]
        yaw = route_tangent(r.route, r.route_i, r.route_dir)
        self._goal(r, x, y, yaw, f'{why} {r.route_i}/{len(r.route)}', now)

    # ---- robot reports
    def on_report(self, body):
        now = time.time()
        n = str(body.get('robot') or '')
        with self.lock:
            r = self.robots.get(n)
            if r is None:
                return {'error': f'unknown robot {n}', 'mode': 'idle'}
            r.report, r.report_t = body, now
            mode = self.brain.modes[n]
            out = 'passive'
            if mode == 'track':
                # never hand the wheels over while Nav2 may still be driving
                out = 'track' if self._wheels_free(r, now) else 'passive'
            hint = None
            pose = r.pose()
            # DJ: hint only in this robot's own map (the other floor's estimate means nothing here)
            if (mode == 'track' and self.brain.est is not None and self.brain.est_frame == n
                    and pose is not None):
                hint = [round(v, 3) for v in map_to_base(pose, *self.brain.est)]
            face = None
            if r.rail is not None:
                # DJ 11-27 (3층): on the rail only -- face the rail direction toward the person and drive along it,
                # or (person beside / behind) turn in place to look at the person. Never off the rail.
                why = ''
                if out == 'track' and pose is not None:
                    person = self.brain.est if self.brain.est_frame == n else None
                    face, fwd, why = rail_track(r.rail, pose, person, self.brain.p)
                    nf = not fwd
                else:
                    nf = out == 'track'
                if why != r.rail_why:
                    self._event('rail_track', f'{n}: ' + (why or 'forward along the rail allowed'))
                    r.rail_why = why
                r.rail_face = face
            else:
                # DJ: door limit -- the tracking robot follows only up to its door station
                nf = bool(out == 'track' and door_no_forward(pose, r.door, r.door_stop, self.brain.p))
            if nf != r.no_forward:
                if r.rail is None:
                    self._event('door_limit', f"{n}: forward {'BLOCKED at the door' if nf else 'allowed again'}")
                r.no_forward = nf
            tags = self.brain.tags.get(n)
            return {'mode': out, 'coord_mode': mode, 'hint': hint, 'running': self.brain.running,
                    'owner': self.brain.owner, 'no_forward': nf, '_phrase': tags.pop(0) if tags else None,
                    'rail_face': None if face is None else round(face, 4),
                    'steer_home': None if self.brain.running else r.steer_req}

    POSTURE_LIFT_MIN = -0.05          # 안전 하한: 이보다 더 내리지 않음 (11-08 -0.25 에서 손끝이 바닥에 눌림)

    def posture_target(self, r):
        """params posture_* 가 공통값, s3_coord.json robots.<n>.posture 가 있으면 그 로봇만 덮어씀."""
        p, o = self.brain.p, r.posture_cfg
        lift = float(o.get('lift_joint', p['posture_lift_m']))
        return {'lift_joint': max(self.POSTURE_LIFT_MIN, min(0.0, lift)),
                'head_joint1': float(o.get('head_joint1', p['posture_head1_rad'])),
                'head_joint2': float(o.get('head_joint2', p['posture_head2_rad']))}

    def steer_state(self, r):
        rep = (r.report or {}).get('steer_home') or {}
        if r.steer_req is None:
            return 'not requested'
        if rep.get('id') != r.steer_req:
            return 'waiting for the robot'
        return rep.get('status') or '?'

    # 11-10: ③ 자세준비에 팔 차렷 = ROBOTIS 브링업 초기 자세(ffw_sg2_follower_initial_positions.yaml: 두 팔 7관절 0)
    #        + 집게 펴기(0). 집게 관절이 있는 쪽(1116 두 팔, 1091 왼팔이 있으면)은 선배 WMC /api/body 로 팔+집게,
    #        집게 관절이 없는 쪽(1091 오른손 = 10-22 HX5 5지 손)은 판정 서버가 그 도메인으로 팔 7관절만 직접 보낸다.
    #        1091 손가락은 명령 토픽이 smc3<->로봇 브리지 허용 목록에 없어 건드리지 않는다 (사용자 결정 11-10).
    ARM_TOPIC = {'l': '/leader/joint_trajectory_command_broadcaster_left/joint_trajectory',     # = WMC body.groups
                 'r': '/leader/joint_trajectory_command_broadcaster_right/joint_trajectory'}
    ARM_SPEED_RAD_S, ARM_MIN_S = 0.4, 2.0      # 선배 WMC 와 같은 속도 제한
    ARM_TOL_RAD, GRIP_TOL = 0.05, 0.06

    def arm_plan(self, r):
        """{'wmc': {관절: 목표}, 'ros': {'l'|'r': {관절: 목표}}} -- params posture_arms 가 False 면 빈 계획."""
        if not self.brain.p.get('posture_arms', True):
            return {'wmc': {}, 'ros': {}}
        b = (r.state or {}).get('body') or {}
        plan = {'wmc': {}, 'ros': {}}
        for s in ('l', 'r'):
            arm = {f'arm_{s}_joint{i}': 0.0 for i in range(1, 8)}
            g = f'gripper_{s}_joint1'
            if g in b:
                plan['wmc'].update(arm)
                plan['wmc'][g] = 0.0
            else:
                plan['ros'][s] = arm
        return plan

    def arm_targets(self, r):
        p = self.arm_plan(r)
        t = dict(p['wmc'])
        for arm in p['ros'].values():
            t.update(arm)
        return t

    def arms_ok(self, r):
        b = (r.state or {}).get('body') or {}
        try:
            return all(abs(float(b[j]) - v) <= (self.GRIP_TOL if j.startswith('gripper') else self.ARM_TOL_RAD)
                       for j, v in self.arm_targets(r).items())
        except (KeyError, TypeError, ValueError):
            return False

    def _arm_ros(self, r, side, arm):
        """WMC rosif.move_body 와 같은 방식: 지금 값에서 목표까지 속도 제한으로 시간 정해 JointTrajectory 1개."""
        nav = self.navs.get(r.name)
        if nav is None:
            raise RuntimeError(f'domain {r.domain} ROS 연결 없음')
        b = (r.state or {}).get('body') or {}
        names = list(arm)
        try:
            cur = [float(b[j]) for j in names]
        except (KeyError, TypeError, ValueError):
            raise RuntimeError(f'arm_{side} 관절 상태 없음')
        dt = max(self.ARM_MIN_S, max(abs(c - arm[j]) for c, j in zip(cur, names)) / self.ARM_SPEED_RAD_S)
        nav.publish_trajectory(self.ARM_TOPIC[side], names, [arm[j] for j in names], dt)
        return round(dt, 1)

    def posture_ok(self, r):
        if self.steer_state(r) not in ('ok', 'already'):        # 11-08: wheels aligned for this request
            return False
        b = (r.state or {}).get('body') or {}
        tgt = self.posture_target(r)
        try:
            if not all(abs(float(b[j]) - v) <= (0.01 if j == 'lift_joint' else 0.03) for j, v in tgt.items()):
                return False
        except (KeyError, TypeError, ValueError):
            return False
        return self.arms_ok(r)                                   # 11-10: 팔 차렷·집게 폄까지

    def posture(self):
        """'자세준비': 두 로봇의 리프트·고개(+11-10 팔 차렷·집게 폄)를 시나리오 3 자세로. 실행 중에는 거부."""
        if self.brain.running:
            return {'ok': False, 'error': '시나리오 실행 중에는 자세를 바꾸지 않습니다. 먼저 정지하세요'}
        out = {}
        sid = int(time.time() * 1000)
        for r in self.robots.values():
            r.steer_req = sid                                   # robot aligns the wheels on its next reply
            plan = self.arm_plan(r)
            tgt = {**self.posture_target(r), **plan['wmc']}
            try:
                out[r.name] = {'ok': True, 'target': tgt, 'sent': http_json(r.wmc + '/api/body', tgt, timeout=3.0)}
            except (urllib.error.URLError, OSError, ValueError) as e:
                out[r.name] = {'ok': False, 'error': str(e)[:160]}
            arms = []
            if plan['wmc']:
                arms.append('WMC ' + '+'.join(s for s in 'lr' if f'arm_{s}_joint1' in plan['wmc']))
            for side, arm in plan['ros'].items():
                try:
                    arms.append(f'ROS {side} {self._arm_ros(r, side, arm)} s')
                except Exception as e:                           # noqa: BLE001
                    out[r.name]['ok'] = False
                    out[r.name]['error'] = (out[r.name].get('error', '') + f' arm_{side}: {e}').strip()[:200]
            out[r.name]['arms'] = arms
        self._event('posture', ', '.join(
            f"{n}: lift {self.posture_target(self.robots[n])['lift_joint']:.3f} m head "
            f"{self.posture_target(self.robots[n])['head_joint1']:.3f} rad arms 0 ({'; '.join(v.get('arms') or []) or '-'}) "
            f"{'sent' if v['ok'] else 'FAILED ' + v['error']}"
            for n, v in out.items()))
        return {'ok': all(v['ok'] for v in out.values()), 'robots': out}

    # ------------------------------------------------------------ 11-09 카메라 패널 침입자(빨간 박스)
    INTRUDER_GATE_M = 0.7         # 침입자 추정 위치(지도 빨간 점)에서 이 안의 사람만 침입자로 표시
    INTRUDER_FRESH_S = 2.0

    def intruder_id(self, n, now):
        """판정 화면 전용: 로봇 n 카메라에서 침입자의 ByteTrack id (판정에는 쓰지 않음).
        잠근(추적 중) 로봇 = 그 잠금 id. 다른 로봇 = 보고한 사람 중 침입자 추정 위치에서 가장 가까운 사람(0.7 m 안)."""
        r = self.robots[n]
        rep = r.report or {}
        if not r.report_t or now - r.report_t > 1.0:
            return None
        if rep.get('locked') and rep.get('lock_id') is not None:
            return rep['lock_id']
        b = self.brain
        pose = r.pose()
        if (b.est is None or b.est_t is None or now - b.est_t > self.INTRUDER_FRESH_S or pose is None
                or b.est_frame != n):                     # DJ: estimate is in another floor's map
            return None
        best = None
        for q in rep.get('persons') or []:
            if len(q) < 4 or q[3] is None:
                continue
            mx, my = base_to_map(pose, q[0], q[1])
            d = math.hypot(mx - b.est[0], my - b.est[1])
            if d <= self.INTRUDER_GATE_M and (best is None or d < best[0]):
                best = (d, q[3])
        return best[1] if best else None

    # ------------------------------------------------------------ 11-09 준비 버튼 (⓪ 점검, ① 추적 켜기)
    SCANNER_FRESH_S = 2.0

    def scanner_connected(self, n):
        r = self.robots[n]
        return bool(r.report_t) and time.time() - r.report_t < self.SCANNER_FRESH_S

    def scanner_on(self, n):
        """① ✔ : 보고가 들어오고 EXECUTE 모드 (DRY-RUN 이면 시작해도 바퀴를 못 씀)."""
        return self.scanner_connected(n) and not (self.robots[n].report or {}).get('dry_run')

    def precheck_items(self, yolo_url='http://127.0.0.1:8011/health'):
        """remotes 점검이 끝난 뒤 호출. level: fail = 다음 단계 잠금, warn = 알림만."""
        items = []
        for n, r in self.robots.items():
            rm = self.remotes.get(n)
            if rm is None:
                items.append({'robot': n, 'name': 'ssh', 'level': 'fail', 'ok': False,
                              'msg': 's3_coord.json 에 ssh_port 없음'})
            else:
                s = rm.snapshot()
                items.append({'robot': n, 'name': 'ssh·로봇 확인', 'level': 'fail', 'ok': s['status'] == 'ok',
                              'msg': s['msg']})
            st = r.state or {}
            fresh = r.state_t and time.time() - r.state_t < 3
            items.append({'robot': n, 'name': 'WMC', 'level': 'fail', 'ok': bool(fresh),
                          'msg': f'{r.wmc} 응답' if fresh else f'{r.wmc} 응답 없음 {r.state_err}'})
            nav_ok = (self.navs[n].ready() if n in self.navs else st.get('nav_ready'))
            items.append({'robot': n, 'name': 'Nav2', 'level': 'warn', 'ok': bool(nav_ok),
                          'msg': '준비됨' if nav_ok else '준비 안 됨 (WMC 에서 Nav2 스택 확인)'})
            loc = st.get('loc')
            items.append({'robot': n, 'name': '위치 일치도', 'level': 'warn',
                          'ok': loc is not None and loc >= self.brain.p['loc_min'],
                          'msg': f"{loc if loc is None else round(loc, 2)} (기준 {self.brain.p['loc_min']}) — 낮으면 WMC [초기위치]"})
            if r.rail_file:                                   # DJ 11-27: 3층 = 기록한 순찰 선로
                items.append({'robot': n, 'name': '순찰 선로', 'level': 'warn', 'ok': r.rail is not None,
                              'msg': (f'{os.path.basename(r.rail_file)} {r.rail.L:.1f} m (쓰는 구간 {r.rail.smin:.1f}~'
                                      f'{r.rail.smax:.1f} m)' if r.rail is not None else r.rail_err or '선로 없음')})
            else:
                items.append({'robot': n, 'name': '영역', 'level': 'warn', 'ok': bool(r.area),
                              'msg': (r.area_meta or {}).get('name') or f"'{r.zone_name}' 구역 없음"})
            # DJ: 문 구역·문앞 스테이션 (없으면 그 층으로는 인계를 주지도 받지도 못함)
            items.append({'robot': n, 'name': '문 구역', 'level': 'warn', 'ok': bool(r.door),
                          'msg': ', '.join((r.door_meta or {}).get('doors') or []) or f"'{r.door_name}' 구역 없음 — 이 층에서 인계를 줄 수 없음"})
            items.append({'robot': n, 'name': '문앞 스테이션', 'level': 'warn', 'ok': bool(r.door_stop),
                          'msg': (f"{r.stop_name} ({r.door_stop[0]:.2f}, {r.door_stop[1]:.2f})" if r.door_stop
                                  else f"'{r.stop_name}' 스테이션 없음 — 이 층으로 인계를 받을 수 없음")})
        try:
            h = http_json(yolo_url, timeout=2.0)
            items.append({'robot': 'smc3', 'name': '사람 VisionAI :8011', 'level': 'warn', 'ok': h.get('status') == 'ok',
                          'msg': f"{h.get('model')} 응답"})
        except (urllib.error.URLError, OSError, ValueError) as e:
            items.append({'robot': 'smc3', 'name': '사람 VisionAI :8011', 'level': 'warn', 'ok': False,
                          'msg': f'응답 없음 — 로봇이 로컬 VisionAI 로 대신함, 카메라 패널 안 보임 ({str(e)[:60]})'})
        return items

    def precheck(self):
        if self.precheck_busy:
            return {'ok': True, 'busy': True}
        self.precheck_busy = True
        def job():
            try:
                ths = [threading.Thread(target=rm.check_sync, daemon=True) for rm in self.remotes.values()]
                for t in ths:
                    t.start()
                for t in ths:
                    t.join(20)
                items = self.precheck_items()
                ok = all(i['ok'] for i in items if i['level'] == 'fail')
                self.precheck_res = {'t': time.time(), 'ok': ok, 'items': items}
                bad = [f"{i['robot']} {i['name']}" for i in items if not i['ok']]
                self._event('precheck', ('OK' if ok else 'FAIL') + (' — ' + ', '.join(bad) if bad else ''))
            finally:
                self.precheck_busy = False
        threading.Thread(target=job, daemon=True).start()
        return {'ok': True, 'busy': True}

    def scanner(self, body):
        action = body.get('action')
        names = [body['robot']] if body.get('robot') else list(self.remotes)
        if action not in ('start', 'stop') or any(n not in self.remotes for n in names):
            return {'ok': False, 'error': f"action start|stop, robot {'|'.join(self.remotes)}"}
        if action == 'stop' and self.brain.running:
            return {'ok': False, 'error': '시나리오 실행 중에는 추적 프로그램을 끄지 않습니다. 먼저 ④ 정지'}
        out = {}
        for n in names:
            rm = self.remotes[n]
            out[n] = rm.start(lambda n=n: self.scanner_connected(n)) if action == 'start' else rm.stop()
        return {'ok': True, 'accepted': out}

    def _run_record(self, what):
        """11-10 회차 기록 시작/정지. 실패해도 시나리오 시작·정지는 그대로 진행."""
        try:
            rid = self.recorder.start() if what == 'start' else self.recorder.stop()
            if what == 'start':
                self._event('run', f"회차 기록 시작 {self.cfg.get('runs_host_dir', '/home/s3dj/runs')}/{rid}")
        except Exception as e:                               # noqa: BLE001
            self._event('run', f'회차 기록 {what} 실패: {e}'[:200])

    def handoffs_reset(self):
        """11-15: POST /s3/handoffs/reset -- 정지 중에만 (실행 중엔 결과 기다리는 인계가 있어 성공 수가 시도보다 많아질 수 있음)"""
        with self.lock:
            if self.brain.running:
                return {'ok': False, 'error': '시나리오 실행 중에는 초기화하지 않습니다. 먼저 ④ 정지'}
            t, k = self.brain.reset_handoffs()
            self._event('control', f'인계 횟수 초기화 (이전: 시도 {t}회 · 성공 {k}회)')
            return {'ok': True, 'before': {'attempts': t, 'ok': k}}

    def control(self, body):
        with self.lock:
            if 'running' in body:
                on = bool(body['running'])
                if on != self.brain.running:
                    if on:
                        self._run_record('start')                  # 11-10: STARTED 이벤트부터 회차에 들어가게 먼저
                    self.brain.running = on
                    self._event('control', f"scenario {'STARTED' if on else 'STOPPED'}")
                    if not on:
                        self._run_record('stop')                   # STOPPED 이벤트까지 넣고 닫음
            if 'nav' in body:
                on = bool(body['nav'])
                if on != self.nav_enabled:
                    if not on:
                        for r in self.robots.values():
                            if r.name in self.navs:
                                self.navs[r.name].cancel()
                            else:
                                self._nav_post(r, '/api/nav/cancel', {})
                            r.nav_goal = None
                    self.nav_enabled = on
                    self._event('control', f"Nav2 goals {'ON (robots will drive)' if on else 'OFF (rehearsal)'}")
            return self.snapshot()

    def snapshot(self):
        now = time.time()
        with self.lock:
            b = self.brain.snapshot()
            b['person_age_s'] = round(now - self.brain.est_t, 1) if self.brain.est_t else None
            ho = self.brain.ho_pending
            if b.get('handover') and ho:                       # DJ: 인계 진행 (화면)
                b['handover']['since_s'] = round(now - ho['t'], 1)
                b['handover']['wait_s'] = round(now - ho['arrived_t'], 1) if ho['arrived_t'] else None
            robots = {}
            for n, r in self.robots.items():
                rep = r.report or {}
                robots[n] = {
                    'mode': self.brain.modes[n], 'why': self.brain.why.get(n, ''),
                    'acquire': self.brain.door_note.get(n, ''),     # DJ: 문앞 이동/대기 상태 (화면 호환 키)
                    'door_note': self.brain.door_note.get(n, ''),
                    'floor': r.floor, 'label': r.label, 'view_name': r.view_name, 'door': r.door, 'door_stop': r.door_stop, 'door_meta': r.door_meta,
                    'door_zone': r.door_name, 'door_station': r.stop_name, 'no_forward': r.no_forward,
                    'map_meta': (r.state or {}).get('map_meta'),
                    'odom_guard': (r.state or {}).get('odom_guard'),
                    'wmc': r.wmc, 'zone': r.zone_name, 'area': r.area,
                    'area_meta': r.area_meta,
                    'pose': r.pose(), 'loc': (r.state or {}).get('loc'),
                    'stack': (r.state or {}).get('stack'),
                    'nav': (self.navs[n].state if n in self.navs else (r.state or {}).get('nav')),
                    'nav_direct': ({'domain': r.domain, 'ready': self.navs[n].ready(), 'error': self.navs[n].error}
                                   if n in self.navs else None),
                    'reloc': r.reloc,
                    'nav_ready': (r.state or {}).get('nav_ready'), 'nav_note': r.nav_note,
                    'wmc_age_s': round(now - r.state_t, 1) if r.state_t else None, 'wmc_err': r.state_err,
                    'report_age_s': round(now - r.report_t, 1) if r.report_t else None,
                    'scanner': {k: rep.get(k) for k in ('state', 'mode_ack', 'locked', 'target_xy', 'persons',
                                                        'prox_hold', 'escape', 'dry_run', 'stopped', 'fps')},
                    'patrol_points': (None if r.rail is not None else
                                      r.route if r.route else (patrol_points(r.area, self.brain.p['patrol_shrink'])
                                                               if r.area else None)),
                    'rail': r.rail.used() if r.rail is not None else None,          # DJ 11-27 (usable part)
                    'rail_info': ({'file': r.rail_file, 'len_m': round(r.rail.L, 1), 'smin': round(r.rail.smin, 1),
                                   'smax': round(r.rail.smax, 1), 'dir': r.route_dir,
                                   'goal_s': round(r.route_i, 1) if isinstance(r.route_i, float) else None,
                                   'face_deg': None if r.rail_face is None else round(math.degrees(r.rail_face)),
                                   'why': r.rail_why}
                                  if r.rail is not None else ({'error': r.rail_err} if r.rail_file else None)),
                    'doors': r.doors,
                    'pose_settled': r.settled,
                    'seen_live': ([[round(a, 2), round(b, 2)] for a, b in r.live[1]] if now - r.live[0] <= 1.0 else []),
                    'pivot_quiet_s': rep.get('pivot_quiet_s'), 'wz': rep.get('wz'),
                    'goal': r.nav_goal,
                    'body': (r.state or {}).get('body'), 'posture_ok': self.posture_ok(r),
                    'arms_ok': self.arms_ok(r),                     # 11-10 팔 차렷·집게 폄
                    'steer': self.steer_state(r),
                    'scanner_on': self.scanner_on(n),
                    'intruder_id': self.intruder_id(n, now),
                    'remote': self.remotes[n].snapshot() if n in self.remotes else None,
                }
            meta = None
            for r in self.robots.values():
                if (r.state or {}).get('map_meta'):
                    meta = r.state['map_meta']
                    break
            pc = dict(self.precheck_res) if self.precheck_res else None
            if pc:
                pc['age_s'] = round(now - pc['t'], 1)
            # DJ: 'order' = 설정 순서 (브라우저는 '1124','1116' 같은 숫자 키를 작은 수부터 정렬해 버린다)
            return {'t': now, **b, 'nav': self.nav_enabled, 'robots': robots, 'order': list(self.robots), 'map_meta': meta,
                    'precheck': pc, 'precheck_busy': self.precheck_busy, 'runs': self.recorder.snapshot(),
                    'params': self.brain.p, 'events': list(self.events)[-40:]}

    def map_png(self, robot=None):
        """DJ: each floor has its own map -> GET /s3/map.png?robot=<n> (without it: the first robot's, as 판교)."""
        rs = [self.robots[robot]] if robot in self.robots else list(self.robots.values())
        for r in rs:
            try:
                with urllib.request.urlopen(r.wmc + '/api/map.png', timeout=3) as f:
                    return f.read()
            except (urllib.error.URLError, OSError):
                continue
        return None


# ----------------------------------------------------------------- HTTP
PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 's3_page.html')


def make_handler(coord):
    class H(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'          # keep-alive: no new TCP handshake over 5G per report

        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype='application/json', phrase=None):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code, phrase) if phrase else self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            p = self.path.split('?')[0]
            if p in ('/', '/index.html'):
                try:
                    return self._send(200, open(PAGE, 'rb').read(), 'text/html; charset=utf-8')
                except OSError:
                    return self._send(404, b'no page', 'text/plain')
            if p == '/s3/state':
                return self._send(200, coord.snapshot())
            if p == '/s3/map.png':
                from urllib.parse import parse_qs, urlsplit
                png = coord.map_png((parse_qs(urlsplit(self.path).query).get('robot') or [None])[0])
                return self._send(200 if png else 404, png or b'', 'image/png')
            if p == '/s3/health':
                return self._send(200, {'ok': True})
            if p == '/s3/run/log':                             # 11-10: 판정 화면 실시간 로그 창 (그 회차 judge_events)
                from urllib.parse import parse_qs, urlsplit
                q = parse_qs(urlsplit(self.path).query)
                return self._send(200, coord.recorder.log_since((q.get('run') or [None])[0],
                                                                (q.get('since') or ['0'])[0]))
            return self._send(404, {'error': 'not found'})

        def do_POST(self):
            n = int(self.headers.get('Content-Length') or 0)
            try:
                body = json.loads(self.rfile.read(n) or b'{}')
            except ValueError:
                return self._send(400, {'error': 'bad json'})
            p = self.path.split('?')[0]
            if p == '/s3/report':
                out = coord.on_report(body)
                phrase = out.pop('_phrase', None)           # 11-08: 'S3-ACQUIRE #N' etc. in the status line
                return self._send(200, out, phrase=phrase)
            if p == '/s3/control':
                return self._send(200, coord.control(body))
            if p == '/s3/handoffs/reset':                  # 11-15: [인계 횟수 초기화]
                return self._send(200, coord.handoffs_reset())
            if p == '/s3/posture':
                return self._send(200, coord.posture())
            if p == '/s3/precheck':
                return self._send(200, coord.precheck())
            if p == '/s3/scanner':
                return self._send(200, coord.scanner(body))
            return self._send(404, {'error': 'not found'})
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default='/coord/s3_coord.json')
    a = ap.parse_args()
    cfg = json.load(open(a.config, encoding='utf-8'))
    cfg['_dir'] = os.path.dirname(os.path.abspath(a.config))     # DJ 11-27: rail files relative to the config
    coord = Coordinator(cfg, cfg.get('log_dir', '/coord/logs'))
    coord._event('start', f"robots {list(coord.robots)}; scenario STOPPED, Nav2 goals OFF until turned on")
    try:
        coord.recorder.recover()                              # 11-10: 기록 도중 꺼졌던 회차 닫고 수집
    except Exception as e:                                     # noqa: BLE001
        coord._event('run', f'회차 복구 실패: {e}'[:200])
    threading.Thread(target=coord.poll_loop, daemon=True).start()
    threading.Thread(target=coord.decide_loop, daemon=True).start()
    srv = ThreadingHTTPServer(('0.0.0.0', int(cfg.get('port', 8190))), make_handler(coord))
    srv.serve_forever()


if __name__ == '__main__':
    main()
