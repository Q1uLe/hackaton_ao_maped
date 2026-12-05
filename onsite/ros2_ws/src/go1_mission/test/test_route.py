import math

import pytest

from go1_mission.route import RouteError, load_route, parse_route


def test_empty():
    assert parse_route(None) == []
    assert parse_route({'route': None}) == []
    assert load_route('') == []


def test_goto_defaults_and_degrees():
    items = parse_route({'defaults': {'timeout_s': 50, 'retries': 3},
                         'route': [{'type': 'goto', 'x': 1, 'y': 2, 'yaw_deg': 90},
                                   {'type': 'goto', 'x': 0, 'y': 0, 'timeout_s': 5, 'retries': 0}]})
    assert items[0].timeout_s == 50 and items[0].retries == 3
    assert math.isclose(items[0].yaw, math.pi / 2)
    assert items[1].timeout_s == 5 and items[1].retries == 0


def test_spin_expansion():
    items = parse_route([{'type': 'spin', 'angle': 6.283, 'step': 1.571, 'pause_s': 1.0, 'name': 's'}])
    spins = [i for i in items if i.type == 'spin']
    waits = [i for i in items if i.type == 'wait']
    assert len(spins) == 4 and len(waits) == 4
    assert math.isclose(sum(i.angle for i in spins), 6.283, abs_tol=1e-6)
    assert len({i.group for i in items}) == 1
    assert [i.type for i in items[:2]] == ['spin', 'wait']


def test_spin_negative_single():
    items = parse_route([{'type': 'spin', 'angle': -3.0}])
    assert len(items) == 1 and items[0].angle == -3.0


@pytest.mark.parametrize('bad', [
    [{'type': 'goto', 'x': 1}],
    [{'type': 'fly'}],
    [{'x': 1}],
    [{'type': 'spin', 'angle': 0}],
    [{'type': 'goto', 'x': 'a', 'y': 1}],
    [{'type': 'goto', 'x': 1, 'y': 1, 'timeout_s': 0}],
    [{'type': 'goto', 'x': float('nan'), 'y': 1}],
    'string',
])
def test_errors(bad):
    with pytest.raises(RouteError):
        parse_route(bad)


def test_example_file_loads():
    import os
    p = os.path.join(os.path.dirname(__file__), '..', 'config', 'route_example.yaml')
    items = load_route(p)
    assert items[0].type == 'goto' and any(i.type == 'spin' for i in items)
