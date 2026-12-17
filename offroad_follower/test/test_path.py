"""The leader's path as breadcrumbs."""

import numpy as np
import pytest

from offroad_follower.path import KEEP_BEHIND, SPACING, Breadcrumbs


def walk(path, xs, y=0.0):
    return [path.add(x, y) for x in xs]


def test_starts_straight_from_the_robot_to_the_leader():
    path = Breadcrumbs((0.0, 0.0), (15.0, 0.0))
    assert (path.start, path.end) == pytest.approx((0.0, 15.0))
    assert path.project(7.0, 1.0) == pytest.approx((7.0, 1.0))
    assert path.project(7.0, -1.0) == pytest.approx((7.0, -1.0))


def test_grows_where_the_leader_walks_and_measures_along_it():
    # A U-shaped bend: 15 m east, 6 m north, 15 m back west.
    path = Breadcrumbs((0.0, 0.0), (15.0, 0.0))
    for y in np.arange(0.2, 6.01, 0.2):
        path.add(15.0, y)
    s = walk(path, np.arange(14.8, -0.01, -0.2), y=6.0)[-1]
    # Breadcrumbs SPACING apart cut the corners a little.
    assert s == pytest.approx(36.0, abs=0.4)
    # 6 m apart in a straight line, 36 m along the path.
    assert path.project(0.0, 6.0)[0] - path.project(0.0, 0.0)[0] == pytest.approx(36.0, abs=0.4)
    assert np.degrees(path.heading(s)) == pytest.approx(180.0)


def test_a_leader_walking_back_beside_the_path_does_not_extend_it():
    path = Breadcrumbs((0.0, 0.0), (15.0, 0.0))
    walk(path, np.arange(15.2, 30.01, 0.2))
    end = path.end
    back = walk(path, np.arange(29.8, 18.0, -0.2), y=-1.5)  # 1.5 m to the side
    assert path.end == end
    assert back[-1] == pytest.approx(18.2, abs=0.05)
    # Walking on again picks up where the path ended.
    on = walk(path, np.arange(18.2, 33.01, 0.2), y=0.0)
    assert on[-1] == pytest.approx(33.0, abs=0.05) and path.end > end


def test_far_from_the_path_it_is_new_ground():
    path = Breadcrumbs((0.0, 0.0), (15.0, 0.0))
    path.add(10.0, 3.0)
    assert path.end > 15.0


def test_is_cut_behind_the_robot_and_keeps_its_distances():
    path = Breadcrumbs((0.0, 0.0), (15.0, 0.0))
    walk(path, np.arange(15.2, 40.01, 0.2))
    path.cut(20.0)
    assert 20.0 - KEEP_BEHIND - SPACING - 0.01 <= path.start <= 20.0 - KEEP_BEHIND
    assert path.project(30.0, 0.5) == pytest.approx((30.0, 0.5))
    path.cut(1000.0)
    assert len(path.s) == 2


def test_past_the_far_end_s_goes_on_along_the_last_segment():
    path = Breadcrumbs((0.0, 0.0), (10.0, 0.0))
    assert path.project(10.15, 0.3) == pytest.approx((10.15, 0.3))
    assert path.point(10.15) == pytest.approx([10.0, 0.0])  # point still stops at the end


def test_a_leader_stepping_aside_and_turning_back_does_not_fold_it():
    # The team script's back-walk (S3): a step aside, then back, three turns of about
    # 60 degrees from one breadcrumb to the next (phase 2.d).
    path = Breadcrumbs((0.0, 0.0), (15.0, 0.0))
    end = path.end
    for x, y in [(15.6, -0.84), (15.1, -1.76), (14.1, -1.84), (13.0, -1.9), (12.0, -1.95),
                 (11.0, -2.0), (8.0, -2.0)]:
        path.add(x, y)
    assert path.end == end
    assert path.project(8.0, -1.0)[0] == pytest.approx(8.0)


def test_a_leader_drifting_sideways_while_walking_extends_it():
    # 0.4 m/s sideways at 0.6 m/s on: 34 degrees off the path, within AHEAD.
    path = Breadcrumbs((0.0, 0.0), (15.0, 0.0))
    walk_to = [(15.0 + 0.12 * k, 0.08 * k) for k in range(1, 16)]
    s = [path.add(x, y) for x, y in walk_to][-1]
    assert path.end > 16.5
    assert s == pytest.approx(path.end, abs=0.6)


def test_from_points_keeps_them_as_they_are():
    xy = np.array([[0.0, 0.0], [1.0, 0.0], [2.5, 0.0], [2.5, 1.0]])
    path = Breadcrumbs.from_points(xy)
    assert path.xy == pytest.approx(xy) and path.s == pytest.approx([0.0, 1.0, 2.5, 3.5])
    assert path.project(2.0, 0.3) == pytest.approx(Breadcrumbs(*xy).project(2.0, 0.3))
