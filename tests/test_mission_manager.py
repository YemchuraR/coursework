"""Тести керування місією: перемикання точок і похибка досягнення (формула 8)."""
import pytest

from fpv_coursework.mission.mission_manager import MissionManager

WAYPOINTS = [(1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (0.0, 1.0)]


def test_sequence_and_finish():
    m = MissionManager(WAYPOINTS)
    labels = []
    for i, wp in enumerate(WAYPOINTS):
        assert m.current_goal == wp and not m.finished
        labels.append(m.label)
        m.start_segment(float(i))
        m.record_reached(wp, float(i) + 0.5)
    assert labels == ['P1', 'P2', 'P3', 'P4']
    assert m.finished and m.current_goal is None


def test_error_is_euclidean_distance():
    m = MissionManager(WAYPOINTS)
    result = m.record_reached((1.12, -0.16), now=3.0)
    assert result.error == pytest.approx(0.2)
    assert result.index == 0 and result.target == (1.0, 0.0)


def test_segment_time():
    m = MissionManager(WAYPOINTS)
    m.start_segment(10.0)
    m.start_segment(12.0)  # повторний виклик не скидає початок
    assert m.record_reached((1.0, 0.0), 15.5).segment_time == pytest.approx(5.5)


def test_record_after_finish_raises():
    m = MissionManager([(0.0, 0.0)])
    m.record_reached((0.0, 0.0), 1.0)
    with pytest.raises(RuntimeError):
        m.record_reached((0.0, 0.0), 2.0)


def test_empty_mission_raises():
    with pytest.raises(ValueError):
        MissionManager([])


def test_summary():
    m = MissionManager(WAYPOINTS)
    assert m.summary() == 'no waypoints reached'
    m.record_reached((1.1, 0.0), 1.0)
    m.record_reached((2.0, 0.05), 2.0)
    assert m.summary() == '2/4 waypoints, max error 0.100 m, mean 0.075 m'
