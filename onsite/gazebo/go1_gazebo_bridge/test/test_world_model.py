import os

from go1_gazebo_bridge.world_model import clearance, contacts, load_world

WORLD = os.path.join(os.path.dirname(__file__), '..', '..', 'sim_overrides', 'course_w10.world')
FP = (-0.25, 0.30, -0.15, 0.15)


def test_world_content():
    w = load_world(WORLD)
    assert sorted(w['markers']) == list(range(19))
    assert len(w['cylinders']) == 5 and len(w['boxes']) == 23  # 20 walls + 3 baffles


def test_contacts():
    w = load_world(WORLD)
    assert contacts(w, 0.0, 0.0, 0.0, FP) == []                       # spawn pose, corridor 1 m
    assert contacts(w, 6.1, 0.0, 0.0, FP) == ['course_cylinder_2']    # on top of the room cylinder
    assert contacts(w, 0.0, 0.42, 0.0, FP) != []                      # side wall of the start corridor
    assert contacts(w, 0.0, 0.0, 1.5708, FP) == []                    # turned in place: length 0.55 < 1 m
    assert 0.3 >= clearance(w, 0.0, 0.0, 0.0, FP) > 0.25


def test_clearance_in_baffle_gap():
    w = load_world(WORLD)
    assert clearance(w, 16.3, -0.175, 0.0, FP) > 0.1
