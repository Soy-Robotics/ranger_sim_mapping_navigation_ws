"""Regression checks for the isolated tour's settled pose measurement."""
import math
import pytest
from geometry_msgs.msg import Transform
from ranger_gazebo.tour import errors, within_limits


def test_goal_wrap_and_distance():
    tf = Transform()
    tf.translation.x = 25.13
    tf.translation.y = 19.56
    a = math.radians(-179.3)/2
    tf.rotation.w, tf.rotation.z = math.cos(a), math.sin(a)
    assert errors(tf, 25.1, 19.6, 180.) == pytest.approx((.05, .7))


def test_tour_limits():
    assert within_limits(.0499, .9999)
    assert not within_limits(.05, .1)
    assert not within_limits(.01, 1.)
    assert not within_limits(float('nan'), .1)


def test_invalid_tf():
    tf = Transform()
    tf.rotation.w = 0.
    with pytest.raises(ValueError):
        errors(tf, 0., 0., 0.)
    tf.rotation.w = 1.
    tf.translation.x = float('nan')
    with pytest.raises(ValueError):
        errors(tf, 0., 0., 0.)
