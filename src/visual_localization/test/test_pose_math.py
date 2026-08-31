from math import pi

from visual_localization.pose_math import angular_error_rad, compose, inverse, position_error


def test_transform_inverse_round_trip():
    transform = ((2.0, -1.0, 3.0), (0.0, 0.0, 0.7071067811865475, 0.7071067811865476))
    identity = compose(transform, inverse(transform))
    assert position_error(identity[0], (0.0, 0.0, 0.0)) < 1e-10
    assert angular_error_rad(identity[1], (0.0, 0.0, 0.0, 1.0)) < 1e-10


def test_angular_error_is_sign_invariant():
    assert abs(angular_error_rad((0., 0., 0., 1.), (0., 0., 1., 0.)) - pi) < 1e-10
    assert angular_error_rad((0., 0., 0., 1.), (0., 0., 0., -1.)) < 1e-10
