"""Scenario 3 re-lock after a tracker id switch (2026-10-16)."""
from yolo_detector import lidar_follow as LF


def test_iou():
    assert abs(LF.box_iou([0, 0, 10, 10], [0, 0, 10, 10]) - 1.0) < 1e-9
    assert LF.box_iou([0, 0, 10, 10], [20, 20, 30, 30]) == 0.0


def test_same_place_new_id_relocks():
    last = [206, 0, 399, 341]
    persons = [(0.92, [210, 2, 402, 338], 19)]
    assert LF.relock_candidate(persons, last, 672, 0.3, 0.12) == 0


def test_moved_a_bit_still_relocks_by_centre():
    last = [200, 0, 300, 300]
    persons = [(0.9, [260, 0, 360, 290], 7)]          # centre moved 60 px (< 0.12 * 672), IoU < 0.3
    assert LF.relock_candidate(persons, last, 672, 0.3, 0.12) == 0


def test_other_person_elsewhere_not_taken():
    last = [200, 0, 300, 300]
    persons = [(0.9, [500, 0, 600, 300], 8)]
    assert LF.relock_candidate(persons, last, 672, 0.3, 0.12) is None


def test_ambiguous_two_candidates_not_taken():
    last = [200, 0, 300, 300]
    persons = [(0.9, [205, 0, 305, 300], 8), (0.8, [215, 5, 300, 290], 9)]
    assert LF.relock_candidate(persons, last, 672, 0.3, 0.12) is None


def test_no_last_box():
    assert LF.relock_candidate([(0.9, [0, 0, 1, 1], 1)], None, 672, 0.3, 0.12) is None
