import cv2
import numpy as np

from landing_detection.perception import PadKalmanFilter, corners_to_state, wrap_angle


def test_corners_to_state():
    for angle in (-40, 0, 30):
        corners = cv2.boxPoints(((100, 50), (40, 20), angle))
        for shift in range(4):  # The result must not depend on the first corner or the winding
            for order in (1, -1):
                state = corners_to_state(np.roll(corners, shift, axis=0)[::order])
                np.testing.assert_allclose(state, [100, 50, 40, 20, angle], atol=1e-3)


def test_filter_tracks_and_coasts():
    kalman = PadKalmanFilter()
    rng = np.random.RandomState(0)
    velocity = np.array([30.0, -20.0, 0.0, 0.0, 10.0])
    start = np.array([100.0, 200.0, 50.0, 50.0, 40.0])  # The angle crosses the wrap at 45 degrees
    for i in range(100):
        if i:
            kalman.predict(0.05)
        z = start + velocity * i * 0.05 + rng.normal(0, 1, 5)
        z[4] = wrap_angle(z[4])
        kalman.update(z)
    for _ in range(10):
        kalman.predict(0.05)
    error = kalman.state - (start + velocity * 109 * 0.05)
    error[4] = wrap_angle(error[4])
    assert np.abs(error).max() < 10
