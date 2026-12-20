import pytest
from eltronico_sim.marcha_pie import StandingWalk


def test_walk_limits_and_alternating_swing():
    walk = StandingWalk(dict.fromkeys(range(5), 0.), 0)
    previous = walk.previous.copy()
    peaks = {2: 0, 3: 0}
    for i in range(700):
        goal = walk.update(i*.02, 0, 0, 0, 0)
        assert max(abs(goal[c]-previous[c]) for c in goal) <= .600001
        assert goal[4] == 0
        if i > 200:
            assert min(goal[2], goal[3]) == pytest.approx(0, abs=.01)
            for c in peaks:
                peaks[c] = max(peaks[c], goal[c])
        previous = goal
    assert min(peaks.values()) > 9


def test_walk_refuses_folded_start_and_tilt():
    walk = StandingWalk({0:0,1:0,2:0,3:0,4:90}, 0)
    with pytest.raises(ValueError):
        walk.update(1,0,0,0,0)
    walk = StandingWalk(dict.fromkeys(range(5),0),0)
    with pytest.raises(ValueError):
        walk.update(1,0,0,13,0)
