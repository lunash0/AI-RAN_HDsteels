"""DJ 2026-11-27: 판교 테스트 중 '당진에서 일부러 바꾼 규칙'을 검사하는 것은 건너뛴다 (파일은 판교 원본 그대로 둔다).

당진은 층마다 지도가 따로라 판교의 '상대 영역 진입 인계 + acquire(사람 1.5 m 앞, 30 s)'가 없고,
'자기 층 문 구역 인계 + go_door/wait_door(문앞, 도착 후 20 s)'로 바뀌었다 -> test_dj_door.py 가 대신 검사한다.
여기 없는 판교 테스트(순찰·hold·위치 튐·회차 기록·자세준비·원격 등)는 당진 코드에서도 그대로 통과해야 한다.

    cd smc3/coord && python -m pytest -q        (노트북: Python 3.12 = smc3 판정 서버와 같은 버전)
"""
import pytest

PANGYO_HANDOVER_RULE = '판교 인계 규칙(상대 영역 진입·acquire) — 당진은 문 인계로 바뀜, test_dj_door.py 참고'
OTHER_FLOOR = '판교: 다른 로봇 지도의 침입자 위치 사용 — 당진은 층이 달라 쓰지 않음'

REPLACED = {
    'test_s3_coord.py::test_person_seen_by_other_robot_goes_to_owner_as_acquire': PANGYO_HANDOVER_RULE,
    'test_s3_coord.py::test_handoff_ping_pong': PANGYO_HANDOVER_RULE,
    'test_s3_coord.py::test_acquire_timeout': PANGYO_HANDOVER_RULE,
    'test_s3_coord.py::test_area_change_applies_immediately': PANGYO_HANDOVER_RULE,
    'test_s3_coord.py::test_handover_acquires_even_when_already_seen': PANGYO_HANDOVER_RULE,
    'test_s3_coord.py::test_handover_arrived_but_unseen_waits_then_patrols_after_30s': PANGYO_HANDOVER_RULE,
    'test_s3_coord.py::test_handover_without_pose_never_tracks': PANGYO_HANDOVER_RULE,
    'test_s3_coord.py::test_handover_back_while_acquiring': PANGYO_HANDOVER_RULE,
    'test_s3_coord.py::test_handover_success_survives_short_release': PANGYO_HANDOVER_RULE,
    'test_s3_coord.py::test_handover_fails_when_other_robot_takes_it': PANGYO_HANDOVER_RULE,
    'test_intruder.py::test_other_robot_picks_person_nearest_to_estimate': OTHER_FLOOR,
}


def pytest_collection_modifyitems(config, items):
    for item in items:
        key = f'{item.path.name}::{item.name}'
        if key in REPLACED:
            item.add_marker(pytest.mark.skip(reason=REPLACED[key]))
